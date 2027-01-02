// The receiver's network side on netstack's UDP app interface (fm/README.md "Protocol"; the layout is
// the ADS-B receiver's, adsb/rtl/ab_udp.sv).
//
// Samples: datagrams to port 29200, 1032 bytes: 'F' 'M' 0 0 seq (32 bits, big-endian), then 512 I/Q
// pairs (8-bit unsigned, I first: the rtl_sdr format). Another length or magic is dropped (bad). A
// datagram is taken only when the sample FIFO (1024) has room for all of it, else held at its first
// byte (the stack keeps it; n_wait counts the clocks). A gap in the numbers of 1..64 datagrams puts
// that many x 512 samples of (128, 128) in first (lost); any other jump restarts the count (resync).
// Audio back: to whoever sent the last samples, from port 29200, 1056 bytes: 'F' 'M' 'A' ng seq(16)
// 0 0, two group slots of 12 bytes (A B C D big-endian, the statuses (A in bits 7:6), C' flag, 0 0;
// the first ng are real), then 256 stereo frames (L, R: 16-bit big-endian) at the stream's 32 kHz.
// A frame FIFO (512) and a group FIFO (4) feed it; full ones drop (counted): the receiver never waits.
// Control: port 29201. 'Q': answered 'F' 'M' 'S' + 24 32-bit counters (fm_model.STATS). 'C' + 12
// bytes: a new configuration (fm_model.cfg_bytes), answered the same way.
// A reply waits until no received frame waits in the stack and the last frame has gone out.
module fm_udp #(
    parameter logic [15:0] PORT  = 16'd29200,
    parameter logic [15:0] CPORT = 16'd29201,
    parameter int          NST   = 24
)(
    input  logic                  clk,
    input  logic                  rst_n,
    input  logic                  m_tvalid,
    output logic                  m_tready,
    input  logic [7:0]            m_tdata,
    input  logic                  m_tlast,
    input  net_pkg::udp_rx_meta_t m_tuser,
    input  logic                  rx_pend,
    output logic                  s_tvalid,
    input  logic                  s_tready,
    output logic [7:0]            s_tdata,
    output logic                  s_tlast,
    output net_pkg::udp_tx_meta_t s_tuser,
    // samples to fm_core
    output logic                  smp_valid,
    input  logic                  smp_ready,
    output logic [7:0]            smp_i,
    output logic [7:0]            smp_q,
    // a configuration from the PC
    output logic                  cfg_v,
    output logic [7:0]            cfg_b [12],
    // audio and groups from fm_core
    input  logic                  av,
    input  logic signed [15:0]    al,
    input  logic signed [15:0]    ar,
    input  logic                  gv,
    input  logic [63:0]           gd,
    input  logic [7:0]            gs,
    input  logic                  gcp,
    // counters
    input  logic [31:0]           stv [NST],
    output logic [31:0]           n_dgram,
    output logic [31:0]           n_bad,
    output logic [31:0]           n_lost,
    output logic [31:0]           n_resync,
    output logic [31:0]           n_wait,
    output logic [31:0]           n_asent,
    output logic [31:0]           n_adrop,
    output logic [31:0]           n_gdrop
);
    localparam logic [10:0] DLEN = 11'd1032;

    // ---- the sample FIFO: {fill, data}: data = {I, Q}, or a fill's sample count ------------------
    logic [16:0] sf [1024];
    logic [10:0] sf_w, sf_r;
    logic        sf_push;
    logic [16:0] sf_din;
    logic [16:0] sf_head;
    wire  [10:0] sf_used = sf_w - sf_r;
    wire         sf_room = sf_used + 11'(sf_push) <= 11'd1024 - 11'd513;
    always_ff @(posedge clk) if (sf_push) sf[sf_w[9:0]] <= sf_din;
    assign sf_head = sf[sf_r[9:0]];
    logic [15:0] fill_n;
    assign smp_valid = sf_used != 11'd0;
    assign smp_i     = sf_head[16] ? 8'd128 : sf_head[15:8];
    assign smp_q     = sf_head[16] ? 8'd128 : sf_head[7:0];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin sf_r <= '0; fill_n <= '0; end
        else if (smp_valid && smp_ready) begin
            if (!sf_head[16] || fill_n == sf_head[15:0] - 16'd1) begin sf_r <= sf_r + 1'b1; fill_n <= '0; end
            else fill_n <= fill_n + 1'b1;
        end
    end

    // ---- receiving ----------------------------------------------------------------------------------
    typedef enum logic [1:0] {R_FIRST, R_HDR, R_DATA, R_SKIP} rst_t;
    rst_t        rs;
    logic        kcfg;
    logic [2:0]  hi;
    logic [7:0]  hb [8];
    logic        have_i, have_exp;
    logic [7:0]  ib;
    logic [31:0] exp_seq;
    logic [3:0]  ci;
    logic [31:0] cip, rip;
    logic [15:0] cport, rport;
    logic        q_req, tx_take_q, have_r;
    assign m_tready = rs != R_FIRST || m_tuser.dport != PORT || sf_room;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_FIRST; kcfg <= 1'b0; hi <= '0; have_i <= 1'b0; have_exp <= 1'b0; ib <= '0; exp_seq <= '0;
            for (int k = 0; k < 8; k++) hb[k] <= '0;
            for (int k = 0; k < 12; k++) cfg_b[k] <= '0;
            ci <= '0; cfg_v <= 1'b0; cip <= '0; cport <= '0; rip <= '0; rport <= '0; q_req <= 1'b0; have_r <= 1'b0;
            sf_w <= '0; sf_push <= 1'b0; sf_din <= '0;
            n_dgram <= '0; n_bad <= '0; n_lost <= '0; n_resync <= '0; n_wait <= '0;
        end else begin
            sf_push <= 1'b0; cfg_v <= 1'b0;
            if (sf_push) sf_w <= sf_w + 1'b1;
            if (tx_take_q) q_req <= 1'b0;
            if (m_tvalid && !m_tready) n_wait <= n_wait + 1'b1;
            if (m_tvalid && m_tready) begin
                case (rs)
                    R_FIRST: begin
                        kcfg <= 1'b0; ci <= '0;
                        if (m_tuser.dport == PORT) begin
                            hb[0] <= m_tdata; hi <= 3'd1;
                            if (m_tuser.len == DLEN) rs <= R_HDR;
                            else begin rs <= R_SKIP; n_bad <= n_bad + 1'b1; end
                        end else begin
                            if (m_tuser.dport == CPORT && m_tdata == "Q") begin
                                q_req <= 1'b1; cip <= m_tuser.sip; cport <= m_tuser.sport;
                            end
                            if (m_tuser.dport == CPORT && m_tdata == "C" && m_tuser.len >= 11'd13) begin
                                kcfg <= 1'b1; cip <= m_tuser.sip; cport <= m_tuser.sport;
                            end
                            rs <= R_SKIP;
                        end
                    end
                    R_HDR: begin
                        hb[hi] <= m_tdata;
                        hi <= hi + 1'b1;
                        if (hi == 3'd7) begin
                            if (hb[0] != "F" || hb[1] != "M") begin rs <= R_SKIP; n_bad <= n_bad + 1'b1; end
                            else begin
                                automatic logic [31:0] seq = {hb[4], hb[5], hb[6], m_tdata};
                                automatic logic [31:0] d = seq - exp_seq;
                                rs <= R_DATA; have_i <= 1'b0; n_dgram <= n_dgram + 1'b1;
                                rip <= m_tuser.sip; rport <= m_tuser.sport; have_r <= 1'b1;
                                if (have_exp && d != 32'd0) begin
                                    if (d <= 32'd64) begin
                                        sf_push <= 1'b1; sf_din <= {1'b1, d[6:0], 9'd0};
                                        n_lost <= n_lost + d;
                                    end else n_resync <= n_resync + 1'b1;
                                end
                                exp_seq <= seq + 1'b1; have_exp <= 1'b1;
                            end
                        end
                    end
                    R_DATA: begin
                        if (!have_i) begin ib <= m_tdata; have_i <= 1'b1; end
                        else begin sf_push <= 1'b1; sf_din <= {1'b0, ib, m_tdata}; have_i <= 1'b0; end
                    end
                    default: if (kcfg && ci != 4'd12) begin cfg_b[ci] <= m_tdata; ci <= ci + 1'b1; end
                endcase
                if (m_tlast) begin
                    rs <= R_FIRST;
                    if (kcfg && rs == R_SKIP) begin cfg_v <= 1'b1; q_req <= 1'b1; end
                end
            end
        end
    end

    // ---- audio frame FIFO (512 x {L, R}) and group FIFO (4) ---------------------------------------------
    logic [31:0] af [512];
    logic [9:0]  af_w, af_r;
    wire  [9:0]  af_used = af_w - af_r;
    logic [31:0] af_head;
    always_ff @(posedge clk) if (av && af_used != 10'd512) af[af_w[8:0]] <= {al, ar};
    always_ff @(posedge clk) af_head <= af[af_r[8:0]];
    logic [72:0] gf [4];
    logic [2:0]  gf_w, gf_r;
    wire  [2:0]  gf_used = gf_w - gf_r;
    always_ff @(posedge clk) if (gv && gf_used != 3'd4) gf[gf_w[1:0]] <= {gd, gs, gcp};
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin af_w <= '0; gf_w <= '0; n_adrop <= '0; n_gdrop <= '0; end
        else begin
            if (av) begin
                if (af_used != 10'd512) af_w <= af_w + 1'b1;
                else n_adrop <= n_adrop + 1'b1;
            end
            if (gv) begin
                if (gf_used != 3'd4) gf_w <= gf_w + 1'b1;
                else n_gdrop <= n_gdrop + 1'b1;
            end
        end
    end

    // ---- sending ---------------------------------------------------------------------------------------
    typedef enum logic [2:0] {T_IDLE, T_STAT, T_AHDR, T_AGRP, T_AFR} tst_t;
    tst_t        tx_st;
    logic [10:0] bi;
    logic [1:0]  ng;
    logic [15:0] aseq;
    logic [72:0] g0, g1;
    logic [31:0] fr;
    logic [12:0] hold;
    logic        fire, may_go;
    logic [31:0] stw;
    logic [9:0]  af_r_q;                         // af_r a clock late: af_head follows it
    logic        fr_wait;
    wire  [6:0]  sto = 7'(bi - 11'd3);
    assign fire   = s_tvalid && s_tready;
    assign may_go = !rx_pend && hold == '0;
    localparam int NB_S = 3 + NST * 4;

    function automatic logic [7:0] gbyte(input logic [72:0] g, input logic [3:0] b);
        case (b)
            4'd0: return g[72:65]; 4'd1: return g[64:57]; 4'd2: return g[56:49]; 4'd3: return g[48:41];
            4'd4: return g[40:33]; 4'd5: return g[32:25]; 4'd6: return g[24:17]; 4'd7: return g[16:9];
            4'd8: return g[8:1];   4'd9: return {7'd0, g[0]};
            default: return 8'd0;
        endcase
    endfunction

    always_comb begin
        s_tdata = 8'd0;
        s_tlast = 1'b0;
        case (tx_st)
            T_STAT: begin
                case (bi[6:0])
                    7'd0:    s_tdata = "F";
                    7'd1:    s_tdata = "M";
                    7'd2:    s_tdata = "S";
                    default: s_tdata = stw[8 * (3 - int'(sto[1:0])) +: 8];
                endcase
                s_tlast = bi == 11'(NB_S - 1);
            end
            T_AHDR: begin
                case (bi[2:0])
                    3'd0: s_tdata = "F";
                    3'd1: s_tdata = "M";
                    3'd2: s_tdata = "A";
                    3'd3: s_tdata = {6'd0, ng};
                    3'd4: s_tdata = aseq[15:8];
                    3'd5: s_tdata = aseq[7:0];
                    default: s_tdata = 8'd0;
                endcase
            end
            T_AGRP: s_tdata = (bi < 11'd12) ? gbyte(g0, bi[3:0]) : gbyte(g1, 4'(bi - 11'd12));
            T_AFR: begin
                s_tdata = fr[8 * (3 - int'(bi[1:0])) +: 8];
                s_tlast = bi == 11'd1023;
            end
            default: ;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_st <= T_IDLE; s_tvalid <= 1'b0; s_tuser <= '0; bi <= '0; ng <= '0; aseq <= '0; g0 <= '0; g1 <= '0;
            fr <= '0; hold <= '0; stw <= '0; tx_take_q <= 1'b0; af_r <= '0; gf_r <= '0; n_asent <= '0;
        end else begin
            tx_take_q <= 1'b0;
            case (tx_st)
                T_IDLE: if (may_go) begin
                    if (q_req && !tx_take_q) begin
                        tx_take_q <= 1'b1; tx_st <= T_STAT; s_tvalid <= 1'b1; bi <= '0; s_tuser <= '{cip, cport, CPORT};
                        stw <= stv[0];
                    end else if (af_used >= 10'd256 && have_r) begin
                        ng <= (gf_used >= 3'd2) ? 2'd2 : 2'(gf_used);
                        g0 <= gf[gf_r[1:0]];
                        g1 <= gf[2'(gf_r[1:0] + 2'd1)];
                        gf_r <= gf_r + ((gf_used >= 3'd2) ? 3'd2 : gf_used);
                        tx_st <= T_AHDR; s_tvalid <= 1'b1; bi <= '0; s_tuser <= '{rip, rport, PORT};
                    end
                end
                T_STAT: if (fire) begin
                    bi <= bi + 1'b1;
                    if (bi >= 11'd3 && sto[1:0] == 2'd3 && 32'(sto[6:2]) != NST - 1) stw <= stv[5'(sto[6:2]) + 5'd1];
                    if (s_tlast) begin s_tvalid <= 1'b0; tx_st <= T_IDLE; end
                end
                T_AHDR: if (fire) begin
                    bi <= bi + 1'b1;
                    if (bi[2:0] == 3'd7) begin bi <= '0; tx_st <= T_AGRP; end
                end
                T_AGRP: if (fire) begin
                    bi <= bi + 1'b1;
                    if (bi == 11'd23) begin bi <= '0; s_tvalid <= 1'b0; tx_st <= T_AFR; end
                end
                default: begin                           // T_AFR: a frame every 4 bytes; af_head shows af_r a clock late
                    if (!s_tvalid) begin
                        if (!fr_wait) begin fr <= af_head; s_tvalid <= 1'b1; end
                    end else if (fire) begin
                        bi <= bi + 1'b1;
                        if (bi[1:0] == 2'd3) begin
                            af_r <= af_r + 1'b1; s_tvalid <= 1'b0;
                            if (s_tlast) begin tx_st <= T_IDLE; aseq <= aseq + 1'b1; n_asent <= n_asent + 1'b1; end
                        end
                    end
                end
            endcase
            if (fire && s_tlast)
                hold <= (tx_st == T_STAT) ? 13'((NB_S + 66) * 4) : 13'((1056 + 66) * 4);
            else if (hold != '0) hold <= hold - 1'b1;
        end
    end
    always_ff @(posedge clk) af_r_q <= af_r;
    assign fr_wait = af_r_q != af_r;
endmodule

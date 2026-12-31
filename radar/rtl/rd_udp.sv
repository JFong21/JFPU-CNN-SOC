// The radar's network side on netstack's UDP app interface (radar/README.md "Protocol").
//
// Chirps: datagrams to port 28800, 1032 bytes: 'R' 'D' flags chirp (0..127) frame (16 bits,
// big-endian) 0 0, then the chirp's 512 samples, int16 big-endian. Another length, magic or a chirp
// number over 127 is dropped (bad). The samples go to rd_range as they come; while it can't take a
// chirp (can_load low: the last one still in the FFT, or the frame's Doppler pass running), m_tready
// is held low at the start of a datagram, so the stack keeps it (and drops what comes when both
// its buffers are full); n_wait counts those clocks.
// Targets: after each frame, to whoever sent its last chirp (from port 28800): 'R' 'D' 'T' n
// frame(16) total(16) clocks(32), then n x (range bin, Doppler bin, L(16), SNR(16)).
// Control: port 28801. 'Q': answered with 'R' 'D' 'S' and 16 32-bit counters (rd_model.STATS).
// 'C' + 12 bytes: a new configuration (rd_model.cfg_bytes; the detector takes it at the next frame,
// the screen at once), answered the same way.
// A reply waits until no received frame waits in the stack and the last one has gone out (the
// stack takes nothing in while a reply is going out: ldpc/rtl/ld_udp.sv, wifi/'s gotcha).
// If a frame's targets haven't started out when the next frame's are ready, the older reply is
// dropped (counted).
module rd_udp import rd_pkg::*; #(
    parameter logic [15:0] PORT  = 16'd28800,
    parameter logic [15:0] CPORT = 16'd28801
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
    // to rd_range
    input  logic                  can_load,
    output logic                  vin_valid,
    output logic [7:0]            vin_data,
    output logic                  vin_sop,
    output logic [6:0]            vin_chirp,
    output logic [15:0]           vin_frame,
    // the configuration
    output cfg_t                  cfg,
    // a frame's targets
    input  logic                  rep_go,
    input  logic                  rep_bank,
    input  logic [7:0]            rep_n,
    input  logic [15:0]           rep_frame,
    input  logic [15:0]           rep_total,
    input  logic [31:0]           rep_cycles,
    output logic [7:0]            tl_addr,      // the target list's read port
    input  det_t                  tl_rd,        // a clock later
    // counters
    input  logic [31:0]           stv [16],
    output logic [31:0]           n_dgram,
    output logic [31:0]           n_bad,
    output logic [31:0]           n_wait,
    output logic [31:0]           n_rep,
    output logic [31:0]           n_skip
);
    localparam logic [10:0] DLEN = 11'd1032;
    typedef enum logic [1:0] {R_FIRST, R_HDR, R_DATA, R_SKIP} rst_t;
    rst_t        rs;
    logic [2:0]  hi;
    logic [7:0]  hb [7];
    logic        first_b;
    logic        rc;                     // the datagram is a 'C'
    logic        c_apply;
    logic [3:0]  ci;
    logic [7:0]  cb [12];
    logic [31:0] cip, tip;
    logic [15:0] cport, tport, nip_port;
    logic [31:0] nip;
    logic        q_req;
    logic        may_go;
    assign m_tready = rs != R_FIRST || can_load || m_tuser.dport != PORT;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_FIRST; hi <= '0; first_b <= 1'b0; rc <= 1'b0; ci <= '0; c_apply <= 1'b0;
            for (int k = 0; k < 7; k++) hb[k] <= '0;
            for (int k = 0; k < 12; k++) cb[k] <= '0;
            cip <= '0; cport <= '0; nip <= '0; nip_port <= '0; q_req <= 1'b0;
            n_dgram <= '0; n_bad <= '0; n_wait <= '0;
            vin_valid <= 1'b0; vin_data <= '0; vin_sop <= 1'b0; vin_chirp <= '0; vin_frame <= '0;
            cfg <= CFG_DEF;
        end else begin
            vin_valid <= 1'b0; vin_sop <= 1'b0; c_apply <= 1'b0;
            if (tx_take_q) q_req <= 1'b0;
            if (c_apply) begin
                cfg <= '{thr_d: {cb[0], cb[1]}, thr_r: {cb[2], cb[3]}, rmin: cb[4], notch: cb[5],
                         go: cb[6][0], dfloor: {cb[7], cb[8]}, dshift: cb[9][2:0]};
                q_req <= 1'b1;
            end
            if (m_tvalid && !m_tready) n_wait <= n_wait + 1'b1;
            if (m_tvalid && m_tready) begin
                case (rs)
                    R_FIRST: begin
                        rc <= 1'b0;
                        if (m_tuser.dport == PORT) begin
                            hb[0] <= m_tdata; hi <= 3'd1;
                            if (m_tuser.len == DLEN) rs <= R_HDR;
                            else begin rs <= R_SKIP; n_bad <= n_bad + 1'b1; end
                        end else begin
                            if (m_tuser.dport == CPORT && m_tdata == "Q") begin
                                q_req <= 1'b1; cip <= m_tuser.sip; cport <= m_tuser.sport;
                            end
                            if (m_tuser.dport == CPORT && m_tdata == "C" && m_tuser.len >= 11'd13) begin
                                rc <= 1'b1; ci <= '0; cip <= m_tuser.sip; cport <= m_tuser.sport;
                            end
                            rs <= R_SKIP;
                        end
                    end
                    R_HDR: begin
                        if (hi != 3'd7) hb[hi] <= m_tdata;
                        hi <= hi + 1'b1;
                        if (hi == 3'd7) begin
                            if (hb[0] != "R" || hb[1] != "D" || hb[3][7]) begin
                                rs <= R_SKIP; n_bad <= n_bad + 1'b1;
                            end else begin
                                rs <= R_DATA; first_b <= 1'b1; n_dgram <= n_dgram + 1'b1;
                                vin_chirp <= hb[3][6:0];
                                vin_frame <= {hb[4], hb[5]};
                                nip <= m_tuser.sip; nip_port <= m_tuser.sport;
                            end
                        end
                    end
                    R_DATA: begin
                        vin_valid <= 1'b1; vin_data <= m_tdata; vin_sop <= first_b; first_b <= 1'b0;
                    end
                    default: if (rc && ci != 4'd12) begin
                        cb[ci] <= m_tdata; ci <= ci + 1'b1;
                    end
                endcase
                if (m_tlast) begin
                    rs <= R_FIRST;
                    c_apply <= rc;               // (its 12 bytes are all in cb a clock later)
                end
            end
        end
    end

    // ---- replies ------------------------------------------------------------------------------------
    typedef enum logic [2:0] {T_IDLE, T_STAT, T_THDR, T_FETCH, T_LOAD, T_ENT} tst_t;
    tst_t        tx_st;
    logic        t_req, tx_take_q;
    logic        p_bank, a_bank;
    logic [7:0]  p_n, a_n, ent;
    logic [15:0] p_frame, a_frame, p_total, a_total;
    logic [31:0] p_cyc, a_cyc;
    logic [6:0]  bi;
    logic [2:0]  eb;
    det_t        ebuf;
    logic        fire;
    logic [12:0] hold;
    assign fire   = s_tvalid && s_tready;
    assign may_go = !rx_pend && hold == '0;
    assign tl_addr = {a_bank, ent[6:0]};
    localparam int NB = 3 + 16 * 4;          // 67 bytes
    always_comb begin
        automatic logic [6:0]  o = bi - 7'd3;
        automatic logic [31:0] v = stv[4'(o >> 2)];
        s_tdata = 8'd0;
        s_tlast = 1'b0;
        case (tx_st)
            T_STAT: begin
                case (bi)
                    7'd0:    s_tdata = "R";
                    7'd1:    s_tdata = "D";
                    7'd2:    s_tdata = "S";
                    default: s_tdata = v[8 * (3 - int'(o[1:0])) +: 8];
                endcase
                s_tlast = bi == 7'(NB - 1);
            end
            T_THDR: begin
                case (bi[3:0])
                    4'd0:  s_tdata = "R";
                    4'd1:  s_tdata = "D";
                    4'd2:  s_tdata = "T";
                    4'd3:  s_tdata = a_n;
                    4'd4:  s_tdata = a_frame[15:8];
                    4'd5:  s_tdata = a_frame[7:0];
                    4'd6:  s_tdata = a_total[15:8];
                    4'd7:  s_tdata = a_total[7:0];
                    4'd8:  s_tdata = a_cyc[31:24];
                    4'd9:  s_tdata = a_cyc[23:16];
                    4'd10: s_tdata = a_cyc[15:8];
                    default: s_tdata = a_cyc[7:0];
                endcase
                s_tlast = bi[3:0] == 4'd11 && a_n == 8'd0;
            end
            default: begin                   // T_ENT
                case (eb)
                    3'd0:    s_tdata = ebuf.r;
                    3'd1:    s_tdata = {1'b0, ebuf.d};
                    3'd2:    s_tdata = {2'b00, ebuf.l[13:8]};
                    3'd3:    s_tdata = ebuf.l[7:0];
                    3'd4:    s_tdata = {2'b00, ebuf.snr[13:8]};
                    default: s_tdata = ebuf.snr[7:0];
                endcase
                s_tlast = eb == 3'd5 && ent == a_n - 8'd1;
            end
        endcase
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_st <= T_IDLE; s_tvalid <= 1'b0; s_tuser <= '0; bi <= '0; eb <= '0; ent <= '0; hold <= '0;
            t_req <= 1'b0; tx_take_q <= 1'b0; p_bank <= 1'b0; a_bank <= 1'b0; p_n <= '0; a_n <= '0;
            p_frame <= '0; a_frame <= '0; p_total <= '0; a_total <= '0; p_cyc <= '0; a_cyc <= '0; ebuf <= '0;
            n_rep <= '0; n_skip <= '0; tip <= '0; tport <= '0;
        end else begin
            tx_take_q <= 1'b0;
            if (rep_go) begin
                if (t_req) n_skip <= n_skip + 1'b1;
                t_req <= 1'b1; p_bank <= rep_bank; p_n <= rep_n; p_frame <= rep_frame; p_total <= rep_total;
                p_cyc <= rep_cycles; tip <= nip; tport <= nip_port;
            end
            case (tx_st)
                T_IDLE: if (may_go) begin
                    if (t_req && !rep_go) begin
                        t_req <= 1'b0; n_rep <= n_rep + 1'b1;
                        a_bank <= p_bank; a_n <= p_n; a_frame <= p_frame; a_total <= p_total; a_cyc <= p_cyc;
                        tx_st <= T_THDR; s_tvalid <= 1'b1; bi <= '0; ent <= '0; s_tuser <= '{tip, tport, PORT};
                    end else if (q_req && !tx_take_q) begin
                        tx_take_q <= 1'b1;
                        tx_st <= T_STAT; s_tvalid <= 1'b1; bi <= '0; s_tuser <= '{cip, cport, CPORT};
                    end
                end
                T_STAT, T_THDR: if (fire) begin
                    bi <= bi + 1'b1;
                    if (s_tlast) begin s_tvalid <= 1'b0; tx_st <= T_IDLE; end
                    else if (tx_st == T_THDR && bi[3:0] == 4'd11) begin s_tvalid <= 1'b0; tx_st <= T_FETCH; end
                end
                T_FETCH: tx_st <= T_LOAD;
                T_LOAD: begin ebuf <= tl_rd; eb <= '0; s_tvalid <= 1'b1; tx_st <= T_ENT; end
                default: if (fire) begin            // T_ENT
                    eb <= eb + 1'b1;
                    if (eb == 3'd5) begin
                        s_tvalid <= 1'b0;
                        if (s_tlast) tx_st <= T_IDLE;
                        else begin ent <= ent + 1'b1; tx_st <= T_FETCH; end
                    end
                end
            endcase
            // wire time of the frame that just went: (payload + 66) bytes, 4 clocks a byte
            if (fire && s_tlast)
                hold <= (tx_st == T_STAT) ? 13'((NB + 66) * 4) : 13'((12 + 6 * int'(a_n) + 66) * 4);
            else if (hold != '0) hold <= hold - 1'b1;
        end
    end
endmodule

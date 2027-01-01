// The receiver's network side on netstack's UDP app interface (adsb/README.md "Protocol").
//
// Samples: datagrams to port 29100, 1032 bytes: 'A' 'B' 0 0 seq (32 bits, big-endian), then 512
// I/Q pairs (8-bit unsigned, I first: the rtl_sdr format). Another length or magic is dropped (bad).
// A datagram is taken only when the sample FIFO (1024) has room for all of it, else held at its
// first byte (the stack keeps it; n_wait counts the clocks), so nothing downstream ever waits on
// the network. A gap in the numbers of 1..64 datagrams puts that many x 512 silent samples (m = 0)
// in first (lost); any other jump just restarts the count (resync).
// Reports: the accepted messages, up to 48 records of 24 bytes a datagram, to whoever sent the last
// samples (from port 29100): 'A' 'B' 'R' n rseq(16) 0 0, then each record: tick (48 bits: 5 x sample
// + phase, the preamble's start), level (H, 16), corrected bits | long << 2, 0, the message (14
// bytes, a short one zero-padded). A datagram goes when 48 wait or the oldest has waited 2^16
// clocks. A full report FIFO (64) drops the record (repdrop): the engine never waits for the network.
// Control: port 29101. 'Q': answered 'A' 'B' 'S' + 20 32-bit counters (ab_model.STATS). 'C' + 19
// bytes: a new configuration (ab_model.cfg_bytes; the tracker then clears the trail and places
// every aircraft again), answered the same way. 'T' k: the table's slots 32k..32k+31: 'A' 'B' 'T'
// 32 k 0 0 0 + 32 x 36 bytes (ab_model.table_dump).
// A reply waits until no received frame waits in the stack and the last one has gone out (the
// stack takes nothing in while a reply is going out: ldpc/rtl/ld_udp.sv, wifi/'s gotcha).
module ab_udp import ab_pkg::*; #(
    parameter logic [15:0] PORT  = 16'd29100,
    parameter logic [15:0] CPORT = 16'd29101,
    parameter int          AGE_LOG2 = 16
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
    // samples to ab_mag
    output logic                  smp_valid,
    input  logic                  smp_ready,
    output logic [7:0]            smp_i,
    output logic [7:0]            smp_q,
    output logic                  smp_zero,
    // the configuration
    output cfg_t                  cfg,
    output logic                  cfg_upd,
    // accepted messages (the report FIFO)
    input  logic                  r_push,
    input  msg_t                  r_msg,
    // table reads (ab_trk)
    output logic                  d_req,
    output logic [5:0]            d_slot,
    input  logic                  d_ack,
    input  rec_t                  d_rec,
    input  logic                  d_live,
    // counters
    input  logic [31:0]           stv [20],
    output logic [31:0]           n_dgram,
    output logic [31:0]           n_bad,
    output logic [31:0]           n_lost,
    output logic [31:0]           n_resync,
    output logic [31:0]           n_wait,
    output logic [31:0]           n_rep,
    output logic [31:0]           n_repdrop
);
    localparam logic [10:0] DLEN = 11'd1032;

    // ---- the sample FIFO: {fill, data}: data = {I, Q}, or a fill's sample count ------------------
    logic [16:0] sf [1024];
    logic [10:0] sf_w, sf_r;                 // pointers, one bit more than the address
    logic        sf_push;
    logic [16:0] sf_din;
    logic [16:0] sf_head;
    wire  [10:0] sf_used = sf_w - sf_r;
    wire         sf_room = sf_used + 11'(sf_push) <= 11'd1024 - 11'd513;   // (a push may still be on its way)
    always_ff @(posedge clk) if (sf_push) sf[sf_w[9:0]] <= sf_din;
    assign sf_head = sf[sf_r[9:0]];
    // the output side: a fill gives its count of zero samples, then goes
    logic [15:0] fill_n;
    logic        head_v;
    assign head_v    = sf_used != 11'd0;
    assign smp_valid = head_v;
    assign smp_zero  = sf_head[16];
    assign smp_i     = sf_head[15:8];
    assign smp_q     = sf_head[7:0];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin sf_r <= '0; fill_n <= '0; end
        else if (head_v && smp_ready) begin
            if (!sf_head[16] || fill_n == sf_head[15:0] - 16'd1) begin sf_r <= sf_r + 1'b1; fill_n <= '0; end
            else fill_n <= fill_n + 1'b1;
        end
    end

    // ---- receiving ----------------------------------------------------------------------------------
    typedef enum logic [1:0] {R_FIRST, R_HDR, R_DATA, R_SKIP} rst_t;
    typedef enum logic [1:0] {K_NONE, K_CFG, K_TAB} kind_t;
    rst_t        rs;
    kind_t       kind;
    logic [2:0]  hi;
    logic [7:0]  hb [8];
    logic        have_i, have_exp;
    logic [7:0]  ib;
    logic [31:0] exp_seq;
    logic [4:0]  ci;
    logic [7:0]  cb [19];
    logic        c_apply;
    logic [31:0] cip, rip;
    logic [15:0] cport, rport;
    logic        q_req, t_req, tx_take_q, tx_take_t;
    logic        t_k;
    assign m_tready = rs != R_FIRST || m_tuser.dport != PORT || sf_room;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_FIRST; kind <= K_NONE; hi <= '0; have_i <= 1'b0; have_exp <= 1'b0; ib <= '0; exp_seq <= '0;
            for (int k = 0; k < 8; k++) hb[k] <= '0;
            for (int k = 0; k < 19; k++) cb[k] <= '0;
            ci <= '0; c_apply <= 1'b0; cip <= '0; cport <= '0; rip <= '0; rport <= '0; q_req <= 1'b0; t_req <= 1'b0; t_k <= 1'b0;
            sf_w <= '0; sf_push <= 1'b0; sf_din <= '0;
            n_dgram <= '0; n_bad <= '0; n_lost <= '0; n_resync <= '0; n_wait <= '0;
            cfg <= CFG_DEF; cfg_upd <= 1'b0;
        end else begin
            sf_push <= 1'b0; c_apply <= 1'b0; cfg_upd <= 1'b0;
            if (sf_push) sf_w <= sf_w + 1'b1;
            if (tx_take_q) q_req <= 1'b0;
            if (tx_take_t) t_req <= 1'b0;
            if (c_apply) begin
                cfg <= '{ratio: cb[0], hmin: {cb[1], cb[2]}, skip_sh: cb[3], chase: cb[4][0], chase_known: cb[4][1],
                         fix_weak: cb[4][2], lat0: {cb[5], cb[6], cb[7], cb[8]}, lon0: {cb[9], cb[10], cb[11], cb[12]},
                         kx: {cb[13], cb[14]}, ky: {cb[15], cb[16]}, range_nm: {cb[17], cb[18]}};
                cfg_upd <= 1'b1; q_req <= 1'b1;
            end
            if (m_tvalid && !m_tready) n_wait <= n_wait + 1'b1;
            if (m_tvalid && m_tready) begin
                case (rs)
                    R_FIRST: begin
                        kind <= K_NONE; ci <= '0;
                        if (m_tuser.dport == PORT) begin
                            hb[0] <= m_tdata; hi <= 3'd1;
                            if (m_tuser.len == DLEN) rs <= R_HDR;
                            else begin rs <= R_SKIP; n_bad <= n_bad + 1'b1; end
                        end else begin
                            if (m_tuser.dport == CPORT && m_tdata == "Q") begin
                                q_req <= 1'b1; cip <= m_tuser.sip; cport <= m_tuser.sport;
                            end
                            if (m_tuser.dport == CPORT && m_tdata == "C" && m_tuser.len >= 11'd20) begin
                                kind <= K_CFG; cip <= m_tuser.sip; cport <= m_tuser.sport;
                            end
                            if (m_tuser.dport == CPORT && m_tdata == "T" && m_tuser.len >= 11'd2) begin
                                kind <= K_TAB; cip <= m_tuser.sip; cport <= m_tuser.sport;
                            end
                            rs <= R_SKIP;
                        end
                    end
                    R_HDR: begin
                        hb[hi] <= m_tdata;
                        hi <= hi + 1'b1;
                        if (hi == 3'd7) begin
                            if (hb[0] != "A" || hb[1] != "B") begin rs <= R_SKIP; n_bad <= n_bad + 1'b1; end
                            else begin
                                automatic logic [31:0] seq = {hb[4], hb[5], hb[6], m_tdata};
                                automatic logic [31:0] d = seq - exp_seq;
                                rs <= R_DATA; have_i <= 1'b0; n_dgram <= n_dgram + 1'b1;
                                rip <= m_tuser.sip; rport <= m_tuser.sport;
                                if (have_exp && d != 32'd0) begin
                                    if (d <= 32'd64) begin
                                        sf_push <= 1'b1; sf_din <= {1'b1, d[6:0], 9'd0};      // d x 512 silent samples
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
                    default: begin
                        if (kind == K_CFG && ci != 5'd19) begin cb[ci] <= m_tdata; ci <= ci + 1'b1; end
                        if (kind == K_TAB && ci == 5'd0) begin t_k <= m_tdata[0]; ci <= 5'd1; end
                    end
                endcase
                if (m_tlast) begin
                    rs <= R_FIRST;
                    c_apply <= kind == K_CFG && rs == R_SKIP;
                    if (kind == K_TAB && rs == R_SKIP) t_req <= 1'b1;
                end
            end
        end
    end

    // ---- the report FIFO ----------------------------------------------------------------------------
    // a record: n (40), ph (3), h (14), corr (2), long (1), the message (112)
    localparam int RW = 40 + 3 + 14 + 2 + 1 + 112;
    logic [RW-1:0] rf [64];
    logic [6:0]    rf_w, rf_r;
    wire  [6:0]    rf_used = rf_w - rf_r;
    logic [RW-1:0] rf_head;
    logic          rf_pop;
    logic [AGE_LOG2:0] r_age;
    always_ff @(posedge clk) if (r_push && rf_used != 7'd64) rf[rf_w[5:0]] <= {r_msg.n, r_msg.ph, r_msg.h, r_msg.corr, r_msg.long_m, r_msg.bits};
    always_ff @(posedge clk) rf_head <= rf[rf_r[5:0]];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin rf_w <= '0; n_repdrop <= '0; r_age <= '0; end
        else begin
            if (r_push) begin
                if (rf_used != 7'd64) rf_w <= rf_w + 1'b1;
                else n_repdrop <= n_repdrop + 1'b1;
            end
            if (rf_used == 7'd0) r_age <= '0;
            else if (!r_age[AGE_LOG2]) r_age <= r_age + 1'b1;
        end
    end

    // ---- sending ---------------------------------------------------------------------------------------
    typedef enum logic [2:0] {T_IDLE, T_STAT, T_RHDR, T_RLOAD, T_RREC, T_THDR, T_TREQ, T_TENT} tst_t;
    tst_t        tx_st;
    logic [6:0]  bi;                          // the byte in a part
    logic [5:0]  rn, rk;                      // records in this datagram, sent
    logic [15:0] rseq;
    logic [RW-1:0] rrec;
    logic [5:0]  ek;                          // table entry
    logic        tk;
    rec_t        erec;
    logic        elive;
    logic [12:0] hold;
    logic        fire, may_go;
    logic [31:0] stw;                         // the counter being sent, taken as its first byte goes
    wire  [6:0]  sto = bi - 7'd3;
    assign fire   = s_tvalid && s_tready;
    assign may_go = !rx_pend && hold == '0;
    assign d_slot = {tk, ek[4:0]};
    localparam int NB_S = 3 + 20 * 4;          // 83 bytes

    // the table entry's bytes (ab_model.entry_bytes)
    function automatic logic [7:0] ent_byte(input logic [5:0] b, input rec_t a, input logic live, input logic [5:0] slot);
        automatic logic [7:0] fl = {a.vflag == 2'd2, a.onmap, a.has_pos, a.has_sq, a.has_vr, a.vflag != 2'd0, a.has_alt, a.has_call};
        automatic logic [287:0] v = {live, 1'b0, slot, a.icao, fl, a.cat, a.call, 5'd0, a.alt, 3'd0, a.gs, 7'd0, a.trk,
                                     a.vr, 4'd0, a.sq, a.lat, a.lon, a.msgs, 6'd0, a.sx, 6'd0, a.sy};
        if (b == 6'd0) return {live, 1'b0, slot};
        if (!live) return 8'd0;
        return v[287 - 8 * int'(b) -: 8];
    endfunction

    always_comb begin
        automatic logic [47:0] tick = 48'(rrec[RW-1 -: 40]) * 48'd5 + 48'(rrec[RW-41 -: 3]);
        s_tdata = 8'd0;
        s_tlast = 1'b0;
        case (tx_st)
            T_STAT: begin
                case (bi)
                    7'd0:    s_tdata = "A";
                    7'd1:    s_tdata = "B";
                    7'd2:    s_tdata = "S";
                    default: s_tdata = stw[8 * (3 - int'(sto[1:0])) +: 8];
                endcase
                s_tlast = bi == 7'(NB_S - 1);
            end
            T_RHDR: begin
                case (bi[2:0])
                    3'd0: s_tdata = "A";
                    3'd1: s_tdata = "B";
                    3'd2: s_tdata = "R";
                    3'd3: s_tdata = 8'(rn);
                    3'd4: s_tdata = rseq[15:8];
                    3'd5: s_tdata = rseq[7:0];
                    default: s_tdata = 8'd0;
                endcase
            end
            T_RREC: begin
                automatic logic [13:0] h = rrec[RW-44 -: 14];
                automatic logic [1:0]  corr = rrec[RW-58 -: 2];
                automatic logic        lng = rrec[112];
                case (bi[4:0])
                    5'd0: s_tdata = tick[47:40];
                    5'd1: s_tdata = tick[39:32];
                    5'd2: s_tdata = tick[31:24];
                    5'd3: s_tdata = tick[23:16];
                    5'd4: s_tdata = tick[15:8];
                    5'd5: s_tdata = tick[7:0];
                    5'd6: s_tdata = {2'b00, h[13:8]};
                    5'd7: s_tdata = h[7:0];
                    5'd8: s_tdata = {5'd0, lng, corr};
                    5'd9: s_tdata = 8'd0;
                    default: s_tdata = rrec[111 - 8 * (int'(bi[4:0]) - 10) -: 8];
                endcase
                s_tlast = bi[4:0] == 5'd23 && rk == rn - 6'd1;
            end
            T_THDR: begin
                case (bi[2:0])
                    3'd0: s_tdata = "A";
                    3'd1: s_tdata = "B";
                    3'd2: s_tdata = "T";
                    3'd3: s_tdata = 8'd32;
                    3'd4: s_tdata = {7'd0, tk};
                    default: s_tdata = 8'd0;
                endcase
            end
            T_TENT: begin
                s_tdata = ent_byte(bi[5:0], erec, elive, {tk, ek[4:0]});
                s_tlast = bi[5:0] == 6'd35 && ek == 6'd31;
            end
            default: ;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_st <= T_IDLE; s_tvalid <= 1'b0; s_tuser <= '0; bi <= '0; rn <= '0; rk <= '0; rseq <= '0; rrec <= '0;
            ek <= '0; tk <= 1'b0; erec <= '0; elive <= 1'b0; hold <= '0; stw <= '0; tx_take_q <= 1'b0; tx_take_t <= 1'b0;
            rf_r <= '0; d_req <= 1'b0; n_rep <= '0;
        end else begin
            tx_take_q <= 1'b0; tx_take_t <= 1'b0;
            case (tx_st)
                T_IDLE: if (may_go) begin
                    if (q_req && !tx_take_q) begin
                        tx_take_q <= 1'b1; tx_st <= T_STAT; s_tvalid <= 1'b1; bi <= '0; s_tuser <= '{cip, cport, CPORT};
                        stw <= stv[0];
                    end else if (t_req && !tx_take_t) begin
                        tx_take_t <= 1'b1; tk <= t_k; ek <= '0; tx_st <= T_THDR; s_tvalid <= 1'b1; bi <= '0;
                        s_tuser <= '{cip, cport, CPORT};
                    end else if (rf_used >= 7'd48 || (rf_used != 7'd0 && r_age[AGE_LOG2])) begin
                        rn <= (rf_used >= 7'd48) ? 6'd48 : 6'(rf_used); rk <= '0;
                        tx_st <= T_RHDR; s_tvalid <= 1'b1; bi <= '0; s_tuser <= '{rip, rport, PORT};
                    end
                end
                T_STAT: if (fire) begin
                    bi <= bi + 1'b1;
                    // (held still while the stack waits: the next counter is read as this one ends)
                    if (bi >= 7'd3 && sto[1:0] == 2'd3 && sto[6:2] != 5'd19) stw <= stv[5'(sto[6:2]) + 5'd1];
                    if (s_tlast) begin s_tvalid <= 1'b0; tx_st <= T_IDLE; end
                end
                T_RHDR: if (fire) begin
                    bi <= bi + 1'b1;
                    if (bi[2:0] == 3'd7) begin s_tvalid <= 1'b0; tx_st <= T_RLOAD; end
                end
                // rf_head shows rf_r a clock after it changes
                T_RLOAD: if (!rf_pop) begin rrec <= rf_head; bi <= '0; s_tvalid <= 1'b1; tx_st <= T_RREC; end
                T_RREC: if (fire) begin
                    bi <= bi + 1'b1;
                    if (bi[4:0] == 5'd23) begin
                        s_tvalid <= 1'b0; rf_r <= rf_r + 1'b1; rk <= rk + 1'b1;
                        if (s_tlast) begin tx_st <= T_IDLE; rseq <= rseq + 1'b1; n_rep <= n_rep + 1'b1; end
                        else tx_st <= T_RLOAD;
                    end
                end
                T_THDR: if (fire) begin
                    bi <= bi + 1'b1;
                    if (bi[2:0] == 3'd7) begin s_tvalid <= 1'b0; d_req <= 1'b1; tx_st <= T_TREQ; end
                end
                T_TREQ: if (d_ack) begin d_req <= 1'b0; erec <= d_rec; elive <= d_live; bi <= '0; s_tvalid <= 1'b1; tx_st <= T_TENT; end
                default: if (fire) begin            // T_TENT
                    bi <= bi + 1'b1;
                    if (bi[5:0] == 6'd35) begin
                        s_tvalid <= 1'b0;
                        if (s_tlast) tx_st <= T_IDLE;
                        else begin ek <= ek + 1'b1; d_req <= 1'b1; tx_st <= T_TREQ; end
                    end
                end
            endcase
            // wire time of the frame that just went: (payload + 66) bytes, 4 clocks a byte
            if (fire && s_tlast)
                hold <= (tx_st == T_STAT) ? 13'((NB_S + 66) * 4) :
                        (tx_st == T_TENT) ? 13'((8 + 32 * 36 + 66) * 4) : 13'((8 + 24 * int'(rn) + 66) * 4);
            else if (hold != '0) hold <= hold - 1'b1;
        end
    end
    // rf_pop: the read pointer moved last clock (rf_head not yet showing the new record)
    logic [6:0] rf_r_q;
    always_ff @(posedge clk) rf_r_q <= rf_r;
    assign rf_pop = rf_r_q != rf_r;
endmodule

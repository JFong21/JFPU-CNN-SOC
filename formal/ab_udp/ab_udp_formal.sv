// ab_udp (adsb/rtl/ab_udp.sv, guide 91): the ADS-B receiver's network side, for any datagrams from
// the stack (any bytes, lengths, ports, at any pace), any reply back-pressure, any accepted messages
// and any table answers (k-induction, so for every length of run):
//   - the stack is held only at a sample datagram's first byte (waiting for room in the FIFO)
//   - the sample FIFO never overflows: a datagram is taken only when its fill mark and its 512
//     samples fit, and every fill mark asks for 1..64 x 512 silent samples
//   - samples to the core follow a valid/ready handshake (held still until taken)
//   - the report FIFO never holds more than 64; a datagram sends 1..48 records it really has
//   - replies follow AXI-Stream (held still until taken), start only with no received frame
//     waiting in the stack, and are 83 ('S'), 8 + 32 x 36 ('T') or 8 + 24 n ('R') bytes long
//   - a table read is held until answered
// The environment: the stack holds a byte it offered until taken, keeps a datagram's addresses and
// length still, its length is the real one (1 .. 1472 bytes); the tracker answers a table read
// at most once per request.
module ab_udp_formal import ab_pkg::*; (
    input  logic                  clk,
    input  logic                  m_tvalid,
    input  logic [7:0]            m_tdata,
    input  logic                  m_tlast,
    input  net_pkg::udp_rx_meta_t m_tuser,
    input  logic                  rx_pend,
    input  logic                  s_tready,
    input  logic                  smp_ready,
    input  logic                  r_push,
    input  msg_t                  r_msg,
    input  logic                  d_ack,
    input  rec_t                  d_rec,
    input  logic                  d_live,
    input  logic [31:0]           stv0,
    input  logic [9:0]            fa_in      // any FIFO slot (taken at the start, then held)
);
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;

    logic        m_tready, s_tvalid, s_tlast, smp_valid, smp_zero, cfg_upd, d_req;
    logic [7:0]  s_tdata, smp_i, smp_q;
    net_pkg::udp_tx_meta_t s_tuser;
    cfg_t        cfg;
    logic [5:0]  d_slot;
    logic [31:0] n_dgram, n_bad, n_lost, n_resync, n_wait, n_rep, n_repdrop;
    logic [31:0] stv [20];
    always_comb for (int i = 0; i < 20; i++) stv[i] = stv0 ^ 32'(i);

    ab_udp #(.AGE_LOG2 (3)) dut (
        .clk, .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .rx_pend, .s_tvalid, .s_tready, .s_tdata,
        .s_tlast, .s_tuser, .smp_valid, .smp_ready, .smp_i, .smp_q, .smp_zero, .cfg, .cfg_upd, .r_push, .r_msg,
        .d_req, .d_slot, .d_ack, .d_rec, .d_live, .stv, .n_dgram, .n_bad, .n_lost, .n_resync, .n_wait, .n_rep, .n_repdrop
    );

    // the receiver's and sender's states (ab_udp's enums; hierarchical enum names aren't reachable)
    localparam logic [1:0] F_R_FIRST = 2'd0, F_R_HDR = 2'd1, F_R_DATA = 2'd2, F_R_SKIP = 2'd3;
    localparam logic [2:0] F_T_IDLE = 3'd0, F_T_STAT = 3'd1, F_T_RHDR = 3'd2, F_T_RLOAD = 3'd3, F_T_RREC = 3'd4, F_T_THDR = 3'd5, F_T_TREQ = 3'd6, F_T_TENT = 3'd7;

    // ---- the stack --------------------------------------------------------------------------------
    logic        mq_v = 1'b0, mq_last, in_dg = 1'b0;
    logic [7:0]  mq_d;
    net_pkg::udp_rx_meta_t mq_u, dg_u;
    always_ff @(posedge clk) begin
        mq_v <= rst_n && m_tvalid && !m_tready; mq_d <= m_tdata; mq_last <= m_tlast; mq_u <= m_tuser;
        if (!rst_n) in_dg <= 1'b0;
        else if (m_tvalid && m_tready) in_dg <= !m_tlast;
        if (m_tvalid && m_tready && !in_dg) dg_u <= m_tuser;
    end
    always_comb if (rst_n && mq_v) assume (m_tvalid && m_tdata == mq_d && m_tlast == mq_last && m_tuser == mq_u);
    always_comb if (rst_n && in_dg && m_tvalid) assume (m_tuser == dg_u);
    logic [10:0] dg_n = '0;
    always_ff @(posedge clk) if (!rst_n) dg_n <= '0; else if (m_tvalid && m_tready) dg_n <= m_tlast ? 11'd0 : dg_n + 1'b1;
    always_comb if (rst_n && m_tvalid) assume (m_tuser.len >= 11'd1 && m_tuser.len <= 11'd1472 &&
                                              m_tlast == (dg_n == m_tuser.len - 11'd1));
    always_comb if (rst_n) assert ((dg_n == 0) == !in_dg && (!in_dg || dg_n < dg_u.len));
    // the receiver's state follows the datagram: between datagrams it waits for a first byte; in a
    // sample datagram it counts the header, then the data (dg_n = 8 + 2 x samples + have_i)
    always_comb if (rst_n) begin
        assert ((dut.rs == F_R_FIRST) == !in_dg);
        if (dut.rs == F_R_HDR)  assert (dg_u.dport == 16'd29100 && dg_u.len == 11'd1032 && dg_n == 11'(dut.hi) && dg_n >= 1 && dg_n <= 7);
        if (dut.rs == F_R_DATA) assert (dg_u.dport == 16'd29100 && dg_u.len == 11'd1032 && dg_n >= 8 &&
                                          dut.have_i == dg_n[0]);
    end

    // ---- held only at a sample datagram's first byte ------------------------------------------------
    always_comb if (rst_n && m_tvalid && !m_tready) assert (dut.rs == F_R_FIRST && m_tuser.dport == 16'd29100);

    // ---- the sample FIFO ----------------------------------------------------------------------------
    // pushes still to come for the datagram being read: the fill mark (at the header's end) and a
    // sample per two data bytes; they always fit
    logic [10:0] to_come;
    always_comb begin
        to_come = '0;
        if (dut.rs == F_R_HDR) to_come = 11'd513;
        else if (dut.rs == F_R_DATA) to_come = 11'((11'd1032 - dg_n + 11'(dut.have_i)) >> 1);
    end
    always_comb if (rst_n) begin
        assert (12'(dut.sf_used) + 12'(dut.sf_push) + 12'(to_come) <= 12'd1024);
        if (dut.sf_push && dut.sf_din[16]) assert (dut.sf_din[15:0] != 16'd0 && dut.sf_din[15:0] <= 16'd32768 &&
                                                  dut.sf_din[8:0] == 9'd0);
        if (dut.head_v && !smp_zero) assert (dut.fill_n == 16'd0);
        if (!dut.head_v) assert (dut.fill_n == 16'd0);
    end
    // every fill mark in the FIFO asks for 1..64 x 512 samples
    logic [9:0] fa;
    always_ff @(posedge clk) if (!rst_n) fa <= fa_in;
    wire [9:0] fo = fa - dut.sf_r[9:0];
    always_comb if (rst_n && {1'b0, fo} < dut.sf_used && dut.sf[fa][16])
        assert (dut.sf[fa][15:0] != 16'd0 && dut.sf[fa][15:0] <= 16'd32768 && dut.sf[fa][8:0] == 9'd0);
    // (so at the head too, with the right count of silent samples given out so far)
    always_comb if (rst_n && dut.head_v && smp_zero && dut.sf_r[9:0] == fa) assert (dut.fill_n < dut.sf_head[15:0]);
    // the handshake to the core
    logic sv_q = 1'b0, sr_q, sz_q;
    logic [7:0] si_q, sq_q;
    always_ff @(posedge clk) begin sv_q <= rst_n && smp_valid; sr_q <= smp_ready; sz_q <= smp_zero; si_q <= smp_i; sq_q <= smp_q; end
    always_comb if (rst_n && sv_q && !sr_q) assert (smp_valid && smp_zero == sz_q && (sz_q || (smp_i == si_q && smp_q == sq_q)));

    // ---- the report FIFO ----------------------------------------------------------------------------
    always_comb if (rst_n) begin
        assert (dut.rf_used <= 7'd64);
        if (dut.tx_st == F_T_RHDR || dut.tx_st == F_T_RLOAD || dut.tx_st == F_T_RREC)
            assert (dut.rn >= 6'd1 && dut.rn <= 6'd48 && dut.rk < dut.rn && 7'(dut.rn - dut.rk) <= dut.rf_used);
        assert (dut.rf_r_q == dut.rf_r || dut.rf_r_q + 7'd1 == dut.rf_r);
    end

    // ---- replies ------------------------------------------------------------------------------------
    logic        tv_q = 1'b0, tr_q, tl_q, in_rep = 1'b0;
    logic [7:0]  td_q;
    net_pkg::udp_tx_meta_t tu_q;
    logic [10:0] rb = '0;                        // bytes of this reply sent
    always_ff @(posedge clk) begin
        tv_q <= rst_n && s_tvalid; tr_q <= s_tready; td_q <= s_tdata; tl_q <= s_tlast; tu_q <= s_tuser;
        if (!rst_n) begin in_rep <= 1'b0; rb <= '0; end
        else if (s_tvalid && s_tready) begin in_rep <= !s_tlast; rb <= s_tlast ? 11'd0 : rb + 1'b1; end
    end
    always_comb if (rst_n && tv_q && !tr_q) assert (s_tvalid && s_tdata == td_q && s_tlast == tl_q && s_tuser == tu_q);
    // a reply starts only from idle, with nothing waiting in the stack and the last one gone
    always_comb if (rst_n && s_tvalid && !in_rep && !(tv_q && !tr_q))
        assert (dut.tx_st == F_T_STAT || dut.tx_st == F_T_THDR || dut.tx_st == F_T_RHDR);
    always_comb if (rst_n) begin
        assert (in_rep == (rb != 11'd0));
        if (dut.tx_st == F_T_IDLE) assert (!in_rep && !s_tvalid && rb == 0);
        if (dut.tx_st == F_T_STAT) assert (rb == 11'(dut.bi) && dut.bi <= 7'd82);
        if (dut.tx_st == F_T_RHDR) assert (rb == 11'(dut.bi) && dut.bi <= 7'd7 && dut.rk == 6'd0);
        if (dut.tx_st == F_T_RLOAD) assert (!s_tvalid && rb == 11'd8 + 11'd24 * 11'(dut.rk));
        if (dut.tx_st == F_T_RREC) assert (rb == 11'd8 + 11'd24 * 11'(dut.rk) + 11'(dut.bi[4:0]) && dut.bi <= 7'd23);
        if (dut.tx_st == F_T_THDR) assert (rb == 11'(dut.bi) && dut.bi <= 7'd7 && dut.ek == 6'd0);
        if (dut.tx_st == F_T_TREQ) assert (!s_tvalid && d_req && dut.ek <= 6'd31 && rb == 11'd8 + 11'd36 * 11'(dut.ek));
        if (dut.tx_st == F_T_TENT) assert (rb == 11'd8 + 11'd36 * 11'(dut.ek) + 11'(dut.bi[5:0]) && dut.bi <= 7'd35 &&
                                             dut.ek <= 6'd31 && !d_req);
        if (dut.tx_st != F_T_TREQ) assert (!d_req);
    end
    // the lengths
    always_comb if (rst_n && s_tvalid && s_tlast) begin
        if (dut.tx_st == F_T_STAT) assert (rb == 11'd82);
        else if (dut.tx_st == F_T_TENT) assert (rb == 11'(8 + 32 * 36 - 1));
        else assert (dut.tx_st == F_T_RREC && rb == 11'd8 + 11'd24 * 11'(dut.rn) - 11'd1);
    end
    // the stack: nothing waiting and the last frame's wire time over when a reply starts
    logic go_q = 1'b0;
    always_ff @(posedge clk) go_q <= rst_n && dut.tx_st == F_T_IDLE && !rx_pend && dut.hold == 13'd0;
    always_comb if (rst_n && s_tvalid && !in_rep && !tv_q) assert (go_q);

    // ---- table reads: held until answered; the tracker answers once ---------------------------------
    logic dr_q = 1'b0, da_q = 1'b0;
    always_ff @(posedge clk) begin dr_q <= rst_n && d_req; da_q <= d_ack; end
    always_comb if (rst_n && !(d_req && !da_q)) assume (!d_ack);
    always_comb if (rst_n && dr_q && !da_q) assert (d_req);

`ifdef COVER
    always_comb if (rst_n) begin
        cover (s_tvalid && s_tready && dut.tx_st == F_T_STAT && dut.bi == 7'd20);          // a counter going out
        cover (s_tvalid && s_tready && dut.tx_st == F_T_RREC && dut.bi == 7'd23);          // a report record sent
        cover (dut.sf_push && !dut.sf_din[16]);                                             // a sample into the FIFO
        cover (smp_valid && smp_ready && !smp_zero);                                        // ... and out
        cover (cfg_upd);                                                                    // a configuration
        cover (s_tvalid && dut.tx_st == F_T_TENT);                                           // a table entry
        // (a fill mark needs two whole sample datagrams: the board test covers it)
    end
`endif
endmodule

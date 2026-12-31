// gx_udp (gx/rtl/gx_udp.sv, guide 87): the galaxy simulator's network side, for any datagrams from
// the stack (any bytes, lengths, ports, at any pace), any reply back-pressure, any core timing and
// any counters (k-induction, so for every length of run):
//   - commands to the core: a new one only once the last is acknowledged, and its fields held
//     still while it is pending (the toggle crosses to the 100 MHz clock with no synchronizer)
//   - the stack is kept waiting only while a request is served, and then only on the core: a
//     star record waiting for its load, or a command waiting to be taken
//   - a star is loaded or read back only inside the range its datagram named (never past 8191),
//     and an 'L' loads exactly the stars it carried
//   - replies follow AXI-Stream (once up, valid stays up with the same last flag and address, and
//     the same byte but for a stats reply's counters, read live); a reply only when one is due;
//     a dump reply is 6 + 28 cnt bytes
// The environment: the core acknowledges a command (cmd_a <- cmd_t) at any time; the stack holds a
// byte it offered until taken, keeps a datagram's addresses still, and a datagram's length is the
// bytes it has (1..1472).
module gx_udp_formal import gx_pkg::*; (
    input  logic                  clk,
    input  logic                  m_tvalid,
    input  logic [7:0]            m_tdata,
    input  logic                  m_tlast,
    input  net_pkg::udp_rx_meta_t m_tuser,
    input  logic                  s_tready,
    input  logic                  ack_now,
    input  rec_t                  cmd_q,
    input  logic                  done_t,
    input  logic [31:0]           stv0
);
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;

    logic        m_tready, s_tvalid, s_tlast, cmd_t;
    logic [7:0]  s_tdata;
    net_pkg::udp_tx_meta_t s_tuser;
    op_t         cmd_op;
    logic [IW-1:0] cmd_i;
    logic [15:0] cmd_n;
    rec_t        cmd_rec;
    cfg_t        cmd_cfg;
    view_t       cmd_view;
    logic [31:0] n_dgram, n_bad, n_rep;
    logic [31:0] stv [16];
    always_comb for (int i = 0; i < 16; i++) stv[i] = stv0 ^ 32'(i);

    // the core: takes a command some time after it is offered
    logic cmd_a = 1'b0;
    always_ff @(posedge clk) if (!rst_n) cmd_a <= 1'b0; else if (ack_now) cmd_a <= cmd_t;

    gx_udp dut (.clk, .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .s_tvalid, .s_tready,
                .s_tdata, .s_tlast, .s_tuser, .cmd_t, .cmd_op, .cmd_i, .cmd_n, .cmd_rec, .cmd_cfg, .cmd_view,
                .cmd_a, .cmd_q, .done_t, .stv, .n_dgram, .n_bad, .n_rep);

    // the stack: a byte offered stays until taken; a datagram's addresses and length stay still
    logic        mq_v = 1'b0, mq_last, in_dg = 1'b0;
    logic [7:0]  mq_d;
    net_pkg::udp_rx_meta_t mq_u, dg_u;
    logic [10:0] dg_n = '0;                // bytes of this datagram taken so far
    always_ff @(posedge clk) begin
        mq_v <= rst_n && m_tvalid && !m_tready; mq_d <= m_tdata; mq_last <= m_tlast; mq_u <= m_tuser;
        if (!rst_n) begin in_dg <= 1'b0; dg_n <= '0; end
        else if (m_tvalid && m_tready) begin
            in_dg <= !m_tlast;
            dg_n  <= m_tlast ? 11'd0 : dg_n + 1'b1;
            if (!in_dg) dg_u <= m_tuser;
        end
    end
    always_comb if (rst_n) begin
        if (mq_v) assume (m_tvalid && m_tdata == mq_d && m_tlast == mq_last && m_tuser == mq_u);
        if (m_tvalid && in_dg) assume (m_tuser == dg_u);
        if (m_tvalid) assume (m_tuser.len >= 11'd1 && m_tuser.len <= 11'd1472 && m_tlast == (dg_n + 1'b1 == m_tuser.len));
    end

    // ---- commands ----
    wire cbusy = cmd_t != cmd_a;
    logic        cb_q = 1'b0, ct_q;
    op_t         op_q;
    logic [IW-1:0] i_q;
    logic [15:0] n_q;
    rec_t        rec_q;
    cfg_t        cfg_q;
    view_t       view_q;
    always_ff @(posedge clk) begin
        cb_q <= rst_n && cbusy; ct_q <= cmd_t; op_q <= cmd_op; i_q <= cmd_i; n_q <= cmd_n;
        rec_q <= cmd_rec; cfg_q <= cmd_cfg; view_q <= cmd_view;
    end
    always_comb if (rst_n && cb_q)
        assert (cmd_t == ct_q && cmd_op == op_q && cmd_i == i_q && cmd_n == n_q && cmd_rec == rec_q &&
                cmd_cfg == cfg_q && cmd_view == view_q);
    wire flip = rst_n && cmd_t != ct_q;    // a new command this clock (ct_q: last clock's cmd_t)
    logic r_q = 1'b0;
    always_ff @(posedge clk) r_q <= rst_n;

    // the range an 'L' or 'D' named, and the stars loaded
    logic [16:0] lo = '0, hi = '0;         // [lo, hi)
    logic [6:0]  nload = '0;
    always_ff @(posedge clk) begin
        if (!rst_n) begin lo <= '0; hi <= '0; nload <= '0; end
        else if (dut.rs == 3'd1 && dut.op == "L" && dut.bi == 11'd5 && m_tvalid && m_tready) begin
            lo <= {1'b0, dut.hb[2], dut.hb[3]}; hi <= {1'b0, dut.hb[2], dut.hb[3]} + 17'(dut.hb[4]); nload <= '0;
        end else if (dut.ldgo && !cbusy) nload <= nload + 1'b1;
    end
    always_comb if (rst_n && r_q && flip) begin
        if (cmd_op == OP_LOAD) assert (dut.op == "L" && 17'(cmd_i) >= lo && 17'(cmd_i) < hi && hi <= 17'(NMAX));
        if (cmd_op == OP_DUMP) assert (dut.op == "D" && 17'(cmd_i) >= {1'b0, dut.hb[2], dut.hb[3]} &&
                                       17'(cmd_i) < {1'b0, dut.hb[2], dut.hb[3]} + 17'(dut.dcnt) &&
                                       {1'b0, dut.hb[2], dut.hb[3]} + 17'(dut.dcnt) <= 17'(NMAX));
    end
    // an 'L' ends with all its stars loaded
    always_comb if (rst_n && dut.rs == 3'd3 && dut.op == "L" && dut.rq && !cbusy && !dut.ldgo)
        assert (7'(nload) == 7'(hi - lo) && dut.li == 14'(hi));

    // ---- the stack's side ----
    always_comb if (rst_n) begin
        if (!m_tready) assert (dut.rq && (dut.rs == 3'd2 && cbusy || dut.rs == 3'd3));
        if (s_tvalid) assert (dut.xs != 3'd0 && (dut.to_s || dut.rq && dut.rgo));
    end
    // AXI-Stream on the reply
    logic        sv_q = 1'b0, sl_q;
    logic [7:0]  sd_q;
    logic [2:0]  sx_q;
    logic [10:0] stb_q;
    net_pkg::udp_tx_meta_t su_q;
    always_ff @(posedge clk) begin
        sv_q <= rst_n && s_tvalid && !s_tready; sd_q <= s_tdata; sl_q <= s_tlast; su_q <= s_tuser;
        sx_q <= dut.xs; stb_q <= dut.tb;
    end
    always_comb if (rst_n && sv_q) begin
        assert (s_tvalid && s_tlast == sl_q && s_tuser == su_q);
        if (!(sx_q == 3'd1 && stb_q >= 11'd3)) assert (s_tdata == sd_q);
    end
    // reply lengths
    logic [10:0] rc = '0;                  // bytes of this reply sent so far
    always_ff @(posedge clk) if (!rst_n) rc <= '0; else if (s_tvalid && s_tready) rc <= s_tlast ? 11'd0 : rc + 1'b1;
    always_comb if (rst_n && s_tvalid && s_tready && s_tlast) begin
        if (dut.xs == 3'd1) assert (rc == 11'd66);
        else assert (dut.xs == 3'd5 && rc == 11'(5 + 28 * int'(dut.dcnt)));
    end
    always_comb if (rst_n && s_tvalid && s_tready && !s_tlast) assert (rc < 11'd1461);

    // ---- invariants (for the induction) ----
    logic [4:0] rk_q;
    rec_t       dq_q;
    logic [5:0] dl_q;
    always_ff @(posedge clk) begin rk_q <= dut.rk; dq_q <= dut.dq; dl_q <= dut.dleft; end
    wire [16:0] st0  = {1'b0, dut.hb[2], dut.hb[3]};
    wire [6:0]  cnt  = 7'(dut.hb[4]);
    wire [16:0] done_recs = 17'(dut.li) - lo + 17'(dut.ldgo);
    always_comb if (rst_n) begin
        assert (dut.rs <= 3'd4 && dut.xs <= 3'd5 && dut.tk <= 2'd2);
        assert (in_dg == (dut.rs == 3'd1 || dut.rs == 3'd2 || dut.rs == 3'd4));
        if (in_dg) assert (dg_n < dg_u.len && dg_u.len >= 11'd1 && dg_u.len <= 11'd1472); else assert (dg_n == 11'd0);
        if (dut.rs == 3'd1 || dut.rs == 3'd2 || dut.rs == 3'd3)
            assert (dut.rq && !dut.rgo && dut.op == dut.hb[0] && (dut.xs == 3'd0 || dut.xs == 3'd1 && dut.to_s));
        if (dut.rs == 3'd1) assert (dut.bi == dg_n && dut.bi >= 11'd1 && dut.ln == dg_u.len && (dut.op != "L" || dut.bi <= 11'd5));
        if (dut.rq && (dut.rs == 3'd0 || dut.rs == 3'd4)) assert (dut.rgo);
        if (dut.rgo) assert (dut.rq && (dut.tk == 2'd1 || dut.tk == 2'd2));
        if (dut.rgo && dut.tk == 2'd2) assert (dut.op == "D" && dut.dcnt >= 6'd1 && dut.dcnt <= 6'd52 &&
                                              st0 + 17'(dut.dcnt) <= 17'(NMAX));
        if (dut.ldgo) assert ((dut.rs == 3'd2 || dut.rs == 3'd3) && dut.op == "L" && dut.ri == 5'd0);
        if (dut.rs == 3'd2 || dut.rs == 3'd3 && dut.op == "L")
            assert (dut.op == "L" && lo == st0 && hi == st0 + 17'(cnt) && cnt >= 7'd1 && cnt <= 7'd52 &&
                    hi <= 17'(NMAX) && 17'(dut.li) >= lo && 17'(nload) == 17'(dut.li) - lo);
        if (dut.rs == 3'd2) assert (done_recs < 17'(cnt) && dut.ri < 5'd28 && dut.ln == dg_u.len &&
                                    dut.ln == 11'(6 + 28 * int'(cnt)) &&
                                    32'(dg_n) == 32'(6 + 28 * int'(done_recs) + int'(dut.ri)));
        if (dut.rs == 3'd3 && dut.op == "L") assert (done_recs == 17'(cnt));
        // replies
        if (dut.xs == 3'd2 || dut.xs == 3'd3 || dut.xs == 3'd4 || dut.xs == 3'd5)
            assert (dut.rgo && dut.tk == 2'd2 && !dut.to_s);
        if (dut.xs == 3'd1) assert (dut.to_s || dut.rgo && dut.tk == 2'd1);
        assert (s_tvalid == (dut.xs == 3'd1 || dut.xs == 3'd2 || dut.xs == 3'd5));
        if (dut.xs == 3'd0) assert (rc == 11'd0);
        if (dut.xs == 3'd1) assert (rc == dut.tb && dut.tb <= 11'd66);
        if (dut.xs == 3'd2) assert (rc == dut.tb && dut.tb <= 11'd5 && dut.dleft == dut.dcnt && 17'(dut.di) == st0);
        if (dut.xs == 3'd3 || dut.xs == 3'd4 || dut.xs == 3'd5)
            assert (dut.dleft >= 6'd1 && dut.dleft <= dut.dcnt && (dut.xs != 3'd5 || dut.rk < 5'd28) &&
                    17'(dut.di) == st0 + 17'(dut.dcnt - dut.dleft) &&
                    32'(rc) == 32'(6 + 28 * int'(dut.dcnt - dut.dleft) + (dut.xs == 3'd5 ? int'(dut.rk) : 0)));
        if (dut.dump_req) assert (dut.xs == 3'd4 && !cbusy);
        if (dut.tx_done_r) assert (dut.rq && dut.rgo && dut.xs == 3'd0);
        if (dut.tx_done_s) assert (dut.xs == 3'd0);
        if (sv_q) assert (dut.xs == sx_q && dut.tb == stb_q && dut.rk == rk_q && dut.dq == dq_q && dut.dleft == dl_q);
    end

`ifdef COVER
    always_comb if (rst_n) begin
        cover (dut.rs == 3'd3 && dut.op == "L" && dut.rq && !cbusy && !dut.ldgo && nload == 7'd1);  // an L of one star
        cover (s_tvalid && s_tready && s_tlast && dut.xs == 3'd5);                                    // a dump reply
        cover (s_tvalid && s_tready && s_tlast && dut.xs == 3'd1 && dut.to_s);                        // an S done
        cover (s_tvalid && s_tready && s_tlast && dut.xs == 3'd1 && dut.n_bad != 0);                  // stats after a bad one
    end
`endif
endmodule

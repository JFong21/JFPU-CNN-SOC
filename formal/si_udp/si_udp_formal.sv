// si_udp (songid/rtl/si_udp.sv, guide 90): the song recognizer's network side, for any datagrams
// from the stack (any bytes, lengths, ports, at any pace), any reply back-pressure and any results
// from the engine (k-induction, so for every length of run):
//   - no write lands outside its memory: bucket ends < 16,384, entries < 65,536 (the 17-bit address
//     never wraps into the 16-bit port), titles < 512, configuration registers < 7; and all the
//     rest of a write datagram fits where it started (unit x room >= bytes left, at every unit)
//   - a write lands at the datagram's address plus the number of words before it
//   - the stack is held only at an 'E'/'S' datagram's first byte (waiting for the engine) or at
//     an 'A' sample's low byte (waiting for room); samples go in only with room; a cut only when
//     the engine takes one
//   - the reply stream follows AXI-Stream (held still until taken), starts only with no received
//     frame waiting in the stack, and is 4 ('K'), 30 ('R') or 67 ('T') bytes long
// The environment: the stack holds a byte it offered until taken, keeps a datagram's address and
// length still, its length is the real one (1 .. 1472 bytes); the engine's cut_rdy falls right
// after a cut and only then; the source switch (mic) changes only between datagrams.
module si_udp_formal import si_pkg::*; (
    input  logic                  clk,
    input  logic                  m_tvalid,
    input  logic [7:0]            m_tdata,
    input  logic                  m_tlast,
    input  net_pkg::udp_rx_meta_t m_tuser,
    input  logic                  rx_pend,
    input  logic                  s_tready,
    input  logic                  mic,
    input  logic                  in_rdy,
    input  logic                  cut_rdy,
    input  logic                  res_v,
    input  logic                  res_rep,
    input  logic [15:0]           res_seq,
    input  res_t                  res,
    input  logic [31:0]           stv0
);
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;

    logic        m_tready, s_tvalid, s_tlast, in_v, cut_v, cut_rep, lw_we;
    logic [7:0]  s_tdata;
    net_pkg::udp_tx_meta_t s_tuser;
    logic signed [15:0] in_x;
    logic [15:0] cut_seq, lw_addr;
    logic [1:0]  lw_region;
    logic [22:0] lw_data;
    cfg_t        cfg;
    logic [31:0] n_dgram, n_bad, n_samp, n_rep, n_drop, n_lw;
    logic [31:0] stv [16];
    always_comb for (int i = 0; i < 16; i++) stv[i] = stv0 ^ 32'(i);

    si_udp dut (.clk, .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .rx_pend, .s_tvalid,
                .s_tready, .s_tdata, .s_tlast, .s_tuser, .mic, .in_v, .in_x, .in_rdy, .cut_v, .cut_rep,
                .cut_seq, .cut_rdy, .lw_we, .lw_region, .lw_addr, .lw_data, .cfg, .res_v, .res_rep,
                .res_seq, .res, .stv, .n_dgram, .n_bad, .n_samp, .n_rep, .n_drop, .n_lw);

    // ---- the stack --------------------------------------------------------------------------------
    logic        mq_v = 1'b0, mq_last, in_dg = 1'b0;
    logic [7:0]  mq_d;
    net_pkg::udp_rx_meta_t mq_u, dg_u;
    logic [7:0]  dg_first;
    always_ff @(posedge clk) begin
        mq_v <= rst_n && m_tvalid && !m_tready; mq_d <= m_tdata; mq_last <= m_tlast; mq_u <= m_tuser;
        if (!rst_n) in_dg <= 1'b0;
        else if (m_tvalid && m_tready) in_dg <= !m_tlast;
        if (m_tvalid && m_tready && !in_dg) begin dg_u <= m_tuser; dg_first <= m_tdata; end
    end
    always_comb if (rst_n && mq_v) assume (m_tvalid && m_tdata == mq_d && m_tlast == mq_last && m_tuser == mq_u);
    always_comb if (rst_n && in_dg && m_tvalid) assume (m_tuser == dg_u);
    // bytes of this datagram taken so far; the length is real: tlast with the len-th byte
    logic [10:0] dg_n = '0;
    always_ff @(posedge clk) if (!rst_n) dg_n <= '0; else if (m_tvalid && m_tready) dg_n <= m_tlast ? 11'd0 : dg_n + 1'b1;
    always_comb if (rst_n && m_tvalid) assume (m_tuser.len >= 11'd1 && m_tuser.len <= 11'd1472 &&
                                              m_tlast == (dg_n == m_tuser.len - 11'd1));
    always_comb if (rst_n) assert ((dg_n == 0) == !in_dg && (!in_dg || dg_n < dg_u.len));

    // ---- the engine and the switch ------------------------------------------------------------------
    logic cr_q = 1'b0, cv_q = 1'b0, mic_q;
    always_ff @(posedge clk) begin cr_q <= rst_n && cut_rdy; cv_q <= cut_v; mic_q <= mic; end
    always_comb if (rst_n && cr_q && !cv_q) assume (cut_rdy);
    always_comb if (rst_n && cv_q) assume (!cut_rdy);          // the engine takes a cut at once
    always_comb if (rst_n && in_dg) assume (mic == mic_q);

    // ---- writes: the room left ---------------------------------------------------------------------
    function automatic logic [17:0] size(input logic [1:0] r);
        return r == 2'd0 ? 18'd16384 : r == 2'd1 ? 18'd65536 : r == 2'd2 ? 18'd512 : 18'd7;
    endfunction
    function automatic logic [1:0] unit(input logic [1:0] r);
        return r == 2'd2 ? 2'd1 : r == 2'd3 ? 2'd2 : 2'd3;
    endfunction
    wire        w_data = dut.rs == 2'd2 && dut.cmd == "W";
    wire [10:0] left   = dg_u.len - dg_n;                        // bytes still to come
    // where the next write lands, by the harness's own count
    logic [17:0] w_exp;
    always_ff @(posedge clk) begin
        if (m_tvalid && m_tready && dut.rs == 2'd1 && dut.cmd == "W" && dut.hi == 3'd6)
            w_exp <= 18'({dut.hb[4], dut.hb[5], m_tdata});
        else if (lw_we) w_exp <= w_exp + 1'b1;
    end
    always_comb if (rst_n) begin
        if (w_data) begin
            assert (dut.waddr <= size(dut.wreg) && dut.ub < unit(dut.wreg));
            // the rest fits: (the unit's bytes so far + the bytes left) <= unit x room, whole units
            assert (20'(dut.ub) + 20'(left) <= 20'(unit(dut.wreg)) * 20'(size(dut.wreg) - 18'(dut.waddr)) || !in_dg);
            if (in_dg) assert ((13'(dut.ub) + 13'(left)) % 13'(unit(dut.wreg)) == 0);
            if (dut.wreg != 2'd3 && !lw_we) assert (18'(dut.waddr) == w_exp);
            if (dut.wreg != 2'd3 && lw_we) assert (18'(dut.waddr) == w_exp + 18'd1);
        end
        if (lw_we) begin
            assert (lw_region != 2'd3 && 18'(lw_addr) < size(lw_region) && 18'(lw_addr) == w_exp);
            assert (dut.wreg == lw_region && 18'(dut.waddr) == 18'(lw_addr) + 18'd1 && 18'(dut.waddr) <= size(lw_region));
        end
        assert (dut.rs != 2'd3 || in_dg);                          // skipping only inside a datagram
        assert (dut.rs == 2'd0 || in_dg || lw_we);
        assert (in_dg == (dut.rs != 2'd0));
        if (dut.rs == 2'd1 || dut.rs == 2'd2) assert (dut.mine);
        if (dut.rs == 2'd1) assert (!dut.ph);
        if (dut.rs == 2'd1) assert (dut.hi >= 3'd1 && dut.hi <= 3'd6 && 11'(dut.hi) == dg_n &&
                                     (dut.hi <= 3'd2 || (dut.cmd == "W" && !dut.bad)));
        if (w_data) assert (dg_n >= 11'd7 && !dut.bad);
        if (dut.rs == 2'd2) assert ((dut.cmd == "W" || dut.cmd == "A") && !dut.bad && dut.mine && !dut.quiet);
        if (dut.rs == 2'd2 && dut.cmd == "A") assert (dg_n >= 11'd3 && dut.ph == !dg_n[0] && dg_u.len[0]);
    end

    // ---- flow ------------------------------------------------------------------------------------------
    always_comb if (rst_n) begin
        if (m_tvalid && !m_tready)
            assert ((!in_dg && (m_tdata == "E" || m_tdata == "S")) || (in_dg && dut.cmd == "A" && dut.ph));
        if (in_v) assert (in_rdy);
        if (cut_v) assert (cr_q || cut_rdy);
    end
    // inside an 'E'/'S' datagram the engine has been ready since its first byte (no cut under way)
    always_comb if (rst_n && in_dg && (dut.cmd == "E" || dut.cmd == "S") && dut.mine && !mic)
        assert (cr_q && !cv_q && !cut_v && dut.rs != 2'd2);
    always_comb if (rst_n && in_dg) assert (dut.mine == (dg_u.dport == dut.PORT) && dut.cmd == dg_first &&
                                            dut.quiet == (mic && (dg_first == "A" || dg_first == "E" || dg_first == "S")));
    function automatic logic bad0f(input logic [7:0] c, input logic [10:0] n);
        case (c)
            "A":      return n < 11'd3 || !n[0];
            "E", "S": return n != 11'd3;
            "W":      return n < 11'd7;
            "Q":      return n != 11'd3;
            default:  return 1'b1;
        endcase
    endfunction
    always_comb if (rst_n && in_dg) begin
        assert (dut.len == dg_u.len);
        if (dut.cmd != "W" || dut.rs == 2'd1 && dut.hi <= 3'd5) assert (dut.bad == bad0f(dut.cmd, dut.len));
        else assert (dut.bad >= bad0f(dut.cmd, dut.len));
    end
    // cut_v comes the clock after the 'E'/'S' datagram's last byte: the engine was ready at its first
    always_comb if (rst_n && cut_v) assert (cr_q);

    // ---- the reply stream ------------------------------------------------------------------------------
    logic        sv_q = 1'b0, sl_q, rp_q = 1'b0;
    logic [7:0]  sd_q;
    net_pkg::udp_tx_meta_t su_q;
    logic [6:0]  s_n = '0;                                      // bytes of this reply taken
    logic [1:0]  s_k;
    always_ff @(posedge clk) begin
        sv_q <= rst_n && s_tvalid && !s_tready; sd_q <= s_tdata; sl_q <= s_tlast; su_q <= s_tuser;
        rp_q <= rx_pend;
        if (!rst_n) s_n <= '0;
        else if (s_tvalid && s_tready) s_n <= s_tlast ? 7'd0 : s_n + 1'b1;
        if (s_tvalid && s_tready && s_n == 0) s_k <= dut.a_kind;
    end
    logic sv_prev = 1'b0;
    always_ff @(posedge clk) sv_prev <= rst_n && s_tvalid;
    always_comb if (rst_n) begin
        if (sv_q) assert (s_tvalid && s_tlast == sl_q && s_tuser == su_q && s_tdata == sd_q);
        if (s_tvalid && !sv_prev) assert (!rp_q && s_n == 0);
        if (s_tvalid) assert (11'(s_n) == 11'(dut.bi) && dut.tx_st == 1'b1);
        if (s_tvalid && s_tlast) assert (s_n == (dut.a_kind == 2'd0 ? 7'd3 : dut.a_kind == 2'd1 ? 7'd29 : 7'd66));
        if (s_tvalid) assert (dut.blast == (dut.a_kind == 2'd0 ? 7'd3 : dut.a_kind == 2'd1 ? 7'd29 : 7'd66) &&
                              dut.bi <= dut.blast);
        if (!s_tvalid) assert (dut.tx_st == 1'b0 && s_n == 0);
        assert (dut.rq_kind != 2'd3 && dut.a_kind != 2'd3);
    end

`ifdef COVER
    always_comb if (rst_n) begin
        cover (lw_we && lw_region == 2'd1 && lw_addr == 16'hFFFF);           // the last entry
        cover (lw_we && lw_region == 2'd0 && w_exp == 18'd2);                  // a third bucket word
        cover (s_tvalid && s_tready && dut.a_kind == 2'd1 && dut.bi == 7'd5);   // an 'R' reply, c1 going out
        cover (s_tvalid && s_tlast && dut.a_kind == 2'd0 && s_tdata == 8'd1);    // 'K' 1: a bad datagram
        cover (in_v && dut.n_samp == 32'd1);                                   // a second sample
        cover (cut_v && cut_rep);                                              // an 'E'
        cover (dut.cfg.win == 13'd5 && dut.cfg.minv == 8'd9);                  // configuration written
    end
`endif
endmodule

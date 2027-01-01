// fm_udp (fm/rtl/fm_udp.sv, guide 93): the FM receiver's network side, for any datagrams from the
// stack (any bytes, lengths, ports, at any pace), any reply back-pressure, any audio and groups from
// the core at any rate (k-induction, so for every length of run):
//   - the stack is held only at a sample datagram's first byte (waiting for room in the FIFO)
//   - the sample FIFO never overflows: a datagram is taken only when its fill mark and its 512
//     samples fit, and every fill mark asks for 1..64 x 512 silent samples
//   - samples to the core follow a valid/ready handshake (held still until taken)
//   - a configuration is announced only from a 'C' datagram to the control port with all 12 bytes
//     in, and it asks for a status reply
//   - the audio FIFO never holds more than 512 frames nor the group FIFO more than 4; an audio
//     datagram only starts with 256 frames there and never sends more than 2 groups
//   - replies follow AXI-Stream (held still until taken), start only with no received frame waiting
//     in the stack and the last reply's wire time (counted here too) over, carry their magic ('F' 'M' 'S' / 'F' 'M' 'A')
//     and are 3 + 4 x 24 ('S') or 1056 ('A') bytes long
// The environment: the stack holds a byte it offered until taken, keeps a datagram's addresses and
// length still, and its length is the real one (1 .. 1472 bytes).
module fm_udp_formal (
    input  logic                  clk,
    input  logic                  m_tvalid,
    input  logic [7:0]            m_tdata,
    input  logic                  m_tlast,
    input  net_pkg::udp_rx_meta_t m_tuser,
    input  logic                  rx_pend,
    input  logic                  s_tready,
    input  logic                  smp_ready,
    input  logic                  av,
    input  logic signed [15:0]    al,
    input  logic signed [15:0]    ar,
    input  logic                  gv,
    input  logic [63:0]           gd,
    input  logic [7:0]            gs,
    input  logic                  gcp,
    input  logic [31:0]           stv0,
    input  logic [9:0]            fa_in      // any FIFO slot (taken at the start, then held)
);
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;

    logic        m_tready, s_tvalid, s_tlast, smp_valid, cfg_v;
    logic [7:0]  s_tdata, smp_i, smp_q;
    logic [7:0]  cfg_b [12];
    net_pkg::udp_tx_meta_t s_tuser;
    logic [31:0] n_dgram, n_bad, n_lost, n_resync, n_wait, n_asent, n_adrop, n_gdrop;
    logic [31:0] stv [24];
    always_comb for (int i = 0; i < 24; i++) stv[i] = stv0 ^ 32'(i);

    fm_udp dut (
        .clk, .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .rx_pend, .s_tvalid, .s_tready, .s_tdata,
        .s_tlast, .s_tuser, .smp_valid, .smp_ready, .smp_i, .smp_q, .cfg_v, .cfg_b, .av, .al, .ar, .gv, .gd, .gs, .gcp,
        .stv, .n_dgram, .n_bad, .n_lost, .n_resync, .n_wait, .n_asent, .n_adrop, .n_gdrop
    );

    // fm_udp's enums (hierarchical enum names aren't reachable)
    localparam logic [1:0] F_R_FIRST = 2'd0, F_R_HDR = 2'd1, F_R_DATA = 2'd2, F_R_SKIP = 2'd3;
    localparam logic [2:0] F_T_IDLE = 3'd0, F_T_STAT = 3'd1, F_T_AHDR = 3'd2, F_T_AGRP = 3'd3, F_T_AFR = 3'd4;
    localparam logic [15:0] PORT = 16'd29200, CPORT = 16'd29201;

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
    // the receiver's state follows the datagram
    always_comb if (rst_n) begin
        assert ((dut.rs == F_R_FIRST) == !in_dg);
        if (dut.rs == F_R_HDR)  assert (dg_u.dport == PORT && dg_u.len == 11'd1032 && dg_n == 11'(dut.hi) && dg_n >= 1 && dg_n <= 7);
        if (dut.rs == F_R_DATA) assert (dg_u.dport == PORT && dg_u.len == 11'd1032 && dg_n >= 8 && dut.have_i == dg_n[0]);
        // a configuration being read: from a 'C' of 13 bytes or more to the control port, one byte
        // per byte after the 'C', up to 12
        if (in_dg && dut.rs != F_R_SKIP) assert (!dut.kcfg);
        if (in_dg && dut.kcfg) assert (dg_u.dport == CPORT && dg_u.len >= 11'd13 &&
                                       dut.ci == ((dg_n > 11'd12) ? 4'd12 : 4'(dg_n - 11'd1)));
    end
    // announced only with all 12 bytes in, and answered
    always_comb if (rst_n && dut.cfg_v) assert (dut.ci == 4'd12 && dut.q_req && !in_dg);

    // ---- held only at a sample datagram's first byte ------------------------------------------------
    always_comb if (rst_n && m_tvalid && !m_tready) assert (dut.rs == F_R_FIRST && m_tuser.dport == PORT);

    // ---- the sample FIFO ----------------------------------------------------------------------------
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
        if (!smp_valid || !dut.sf_head[16]) assert (dut.fill_n == 16'd0);
    end
    logic [9:0] fa;
    always_ff @(posedge clk) if (!rst_n) fa <= fa_in;
    wire [9:0] fo = fa - dut.sf_r[9:0];
    always_comb if (rst_n && {1'b0, fo} < dut.sf_used && dut.sf[fa][16])
        assert (dut.sf[fa][15:0] != 16'd0 && dut.sf[fa][15:0] <= 16'd32768 && dut.sf[fa][8:0] == 9'd0);
    always_comb if (rst_n && smp_valid && dut.sf_head[16] && dut.sf_r[9:0] == fa) assert (dut.fill_n < dut.sf_head[15:0]);
    // the handshake to the core
    logic sv_q = 1'b0, sr_q;
    logic [7:0] si_q, sq_q;
    always_ff @(posedge clk) begin sv_q <= rst_n && smp_valid; sr_q <= smp_ready; si_q <= smp_i; sq_q <= smp_q; end
    always_comb if (rst_n && sv_q && !sr_q) assert (smp_valid && smp_i == si_q && smp_q == sq_q);

    // ---- the audio and group FIFOs ------------------------------------------------------------------
    always_comb if (rst_n) begin
        assert (dut.af_used <= 10'd512 && dut.gf_used <= 3'd4 && dut.ng <= 2'd2);
        assert (dut.af_r_q == dut.af_r || dut.af_r_q + 10'd1 == dut.af_r);
        // the frames still to send are there
        if (dut.tx_st == F_T_AHDR || dut.tx_st == F_T_AGRP) assert (dut.af_used >= 10'd256);
        if (dut.tx_st == F_T_AFR) assert (10'd256 - 10'(dut.bi[9:2]) <= dut.af_used);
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
    always_comb if (rst_n) begin
        assert (dut.tx_st <= F_T_AFR);
        assert (in_rep == (rb != 11'd0));
        assert (!dut.tx_take_q || (dut.tx_st == F_T_STAT && dut.bi == 11'd0));
        if (dut.tx_st == F_T_IDLE) assert (!in_rep && !s_tvalid && rb == 0);
        if (dut.tx_st == F_T_STAT) assert (s_tuser.sport == CPORT);
        if (dut.tx_st != F_T_STAT && dut.tx_st != F_T_IDLE) assert (s_tuser.sport == PORT);
        if (dut.tx_st == F_T_STAT) assert (s_tvalid && rb == dut.bi && dut.bi <= 11'd98);
        if (dut.tx_st == F_T_AHDR) assert (s_tvalid && rb == dut.bi && dut.bi <= 11'd7);
        if (dut.tx_st == F_T_AGRP) assert (s_tvalid && rb == 11'd8 + dut.bi && dut.bi <= 11'd23);
        if (dut.tx_st == F_T_AFR)  assert (rb == 11'd32 + dut.bi && dut.bi <= 11'd1023 &&
                                          (s_tvalid || dut.bi[1:0] == 2'd0));
    end
    // the magic and the lengths
    always_comb if (rst_n && s_tvalid) begin
        if (rb == 11'd0) assert (s_tdata == "F");
        if (rb == 11'd1) assert (s_tdata == "M");
        if (rb == 11'd2) assert (s_tdata == ((dut.tx_st == F_T_STAT) ? "S" : "A"));
        if (dut.tx_st != F_T_STAT && rb == 11'd3) assert (s_tdata <= 8'd2);
        if (s_tlast) begin
            if (dut.tx_st == F_T_STAT) assert (rb == 11'd98 && s_tuser.sport == CPORT);
            else assert (dut.tx_st == F_T_AFR && rb == 11'd1055 && s_tuser.sport == PORT);
        end
    end
    // the stack: nothing waiting and the last frame's wire time over when a reply starts
    logic go_q = 1'b0;
    always_ff @(posedge clk) go_q <= rst_n && dut.tx_st == F_T_IDLE && !rx_pend && dut.hold == 13'd0;
    always_comb if (rst_n && s_tvalid && !in_rep && !tv_q) assert (go_q);
    // and the wire time of the last reply (its bytes + 66 of headers, preamble and gap, at 4 clocks
    // a byte on 100 Mb/s RMII) has gone by, counted here on its own
    logic [12:0] wire_t = '0;
    always_ff @(posedge clk)
        if (!rst_n) wire_t <= '0;
        else if (s_tvalid && s_tready && s_tlast) wire_t <= 13'((rb + 11'd1 + 11'd66) * 11'd4);
        else if (wire_t != '0) wire_t <= wire_t - 1'b1;
    always_comb if (rst_n) assert (wire_t == dut.hold);

`ifdef COVER
    always_comb if (rst_n) begin
        cover (s_tvalid && s_tready && dut.tx_st == F_T_STAT && dut.bi == 11'd20);   // a counter going out
        cover (cfg_v && dut.cfg_b[11] == 8'h5A);                                     // a configuration's last byte
        cover (dut.sf_push && !dut.sf_din[16]);                                      // a sample into the FIFO
        cover (smp_valid && smp_ready);                                              // ... and out
        // (an audio datagram needs 256 frames first: the board test covers it)
    end
`endif
endmodule

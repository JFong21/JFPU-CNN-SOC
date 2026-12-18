// Formal harness for udp_echo, the example app.
//
// The solver plays the stack: it offers received datagrams on m_* (obeying AXI-Stream: once
// tvalid is up, it and the beat hold until tready) and takes the echo on s_* whenever it
// likes. One received byte, picked anywhere by the solver (free input pick), is watched.
//
// Proved for any number of cycles, with an 8-byte buffer:
//   p_hold      s_tvalid stays up until s_tready, with s_tdata/s_tlast/s_tuser unchanged
//               (the AXI-Stream rule the stack relies on)
//   p_data      the watched byte, when echoed, comes out at the same position with the same
//               value, so the payload is echoed exactly
//   p_len       the echo has as many bytes as the datagram (tlast at the right beat)
//   p_addr      the echo goes back to the sender: dip = its sip, dport = its sport, from PORT
//   p_port      only datagrams to PORT are echoed
module echo_formal #(
    parameter int DEPTH = 8
)(
    input logic        clk,
    input logic        rst_n,
    input logic        m_tvalid,
    input logic [7:0]  m_tdata,
    input logic        m_tlast,
    input logic [74:0] m_tuser,
    input logic        s_tready,
    input logic        pick
);
    import net_pkg::*;
    localparam logic [15:0] PORT = 16'd7;
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume (!rst_n);

    logic        m_tready, s_tvalid, s_tlast;
    logic [7:0]  s_tdata;
    udp_tx_meta_t s_tuser;
    udp_rx_meta_t mu;
    logic [15:0] echoed, other;
    assign mu = m_tuser;
    udp_echo #(.PORT (PORT), .DEPTH (DEPTH)) dut (
        .clk, .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser (mu),
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .echoed, .other
    );

    // ---- the stack's side of m_*: AXI-Stream, datagrams of 1..DEPTH bytes, tuser held -------
    logic        m_wait, in_pkt;         // a beat is offered and not taken / mid-datagram
    logic [7:0]  m_d;
    logic        m_l;
    logic [74:0] m_u, pkt_u;
    logic [10:0] m_n;                    // beats of this datagram so far
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            m_wait <= 1'b0; in_pkt <= 1'b0; m_n <= '0;
        end else begin
            m_wait <= m_tvalid && !m_tready;
            m_d <= m_tdata; m_l <= m_tlast; m_u <= m_tuser;
            if (m_tvalid && m_tready) begin
                in_pkt <= !m_tlast;
                m_n    <= m_tlast ? '0 : m_n + 11'd1;
                pkt_u  <= m_tuser;
            end
        end
    end
    always @(*) if (!init && rst_n) begin
        if (m_wait) assume (m_tvalid && m_tdata == m_d && m_tlast == m_l && m_tuser == m_u);
        if (in_pkt && m_tvalid) assume (m_tuser == pkt_u);
        if (m_tvalid && m_n == 11'(DEPTH - 1)) assume (m_tlast);
    end

    // ---- s_*: the AXI-Stream hold rule ------------------------------------------------
    logic        s_wait;
    logic [7:0]  s_d;
    logic        s_l;
    udp_tx_meta_t s_u;
    always_ff @(posedge clk) begin
        s_wait <= rst_n && s_tvalid && !s_tready;
        s_d <= s_tdata; s_l <= s_tlast; s_u <= s_tuser;
    end
    always @(*) if (!init && rst_n && s_wait)
        p_hold: assert (s_tvalid && s_tdata == s_d && s_tlast == s_l && s_tuser == s_u);

    // ---- the watched byte -------------------------------------------------------------
    // w_st 0: not picked yet; 1: picked, its datagram still arriving; 2: datagram complete
    // and to PORT, waiting for the echo; 3: done (or the datagram wasn't to PORT)
    logic [1:0]  w_st;
    logic [10:0] w_pos, w_len, o_n;
    logic [7:0]  w_val;
    logic [74:0] w_u;
    logic        m_beat, s_beat;
    assign m_beat = m_tvalid && m_tready;
    assign s_beat = s_tvalid && s_tready;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            w_st <= '0; o_n <= '0;
        end else begin
            if (s_beat) o_n <= s_tlast ? '0 : o_n + 11'd1;
            case (w_st)
                2'd0: if (m_beat && pick) begin
                    w_st <= m_tlast ? (udp_rx_meta_t'(m_tuser).dport == PORT ? 2'd2 : 2'd3) : 2'd1;
                    w_pos <= m_n; w_val <= m_tdata; w_u <= m_tuser; w_len <= m_n + 11'd1;
                end
                2'd1: if (m_beat) begin
                    w_len <= m_n + 11'd1;
                    if (m_tlast) w_st <= udp_rx_meta_t'(m_tuser).dport == PORT ? 2'd2 : 2'd3;
                end
                2'd2: if (s_beat && s_tlast) w_st <= 2'd3;
                default: ;
            endcase
        end
    end
    udp_rx_meta_t wu;
    assign wu = w_u;
    always @(*) if (!init && rst_n && w_st == 2'd2 && s_beat) begin
        p_data: assert (o_n != w_pos || s_tdata == w_val);
        p_len:  assert (s_tlast == (o_n == w_len - 11'd1));
        p_addr: assert (s_tuser.dip == wu.sip && s_tuser.dport == wu.sport && s_tuser.sport == PORT);
    end
    // a datagram to another port is never echoed: after it completes, the app is receiving
    logic other_q;
    always_ff @(posedge clk) other_q <= rst_n && m_beat && m_tlast && udp_rx_meta_t'(m_tuser).dport != PORT;
    always @(*) if (!init && rst_n && other_q) p_port: assert (!s_tvalid);

    // helpers for the induction
    always @(*) if (!init && rst_n) begin
        h_st:   assert ((dut.st == 1'b1) == s_tvalid);
        h_k:    assert (dut.st == 1'b1 ? (dut.k < dut.n && o_n == dut.k) : (dut.k == m_n && o_n == '0));
        h_n:    assert (dut.st == 1'b0 || (dut.n >= 11'd1 && dut.n <= 11'(DEPTH)));
        h_m:    assert (m_n < 11'(DEPTH) && (in_pkt == (m_n != '0)));
        h_send: assert (dut.st == 1'b0 || !in_pkt);
        h_rd:   assert (dut.st == 1'b0 || dut.k == '0 || dut.rd_q == dut.mem[dut.k[$clog2(DEPTH)-1:0]]);
        h_w1:   assert (w_st != 2'd1 || (dut.st == 1'b0 && in_pkt && w_pos < m_n &&
                         dut.mem[w_pos[$clog2(DEPTH)-1:0]] == w_val && w_u == pkt_u));
        h_w1b:  assert (w_st != 2'd1 || w_pos != '0 || dut.b0 == w_val);
        h_w2:   assert (w_st != 2'd2 || (dut.st == 1'b1 && dut.n == w_len && w_pos < w_len &&
                         (w_pos == '0 ? dut.b0 == w_val : dut.mem[w_pos[$clog2(DEPTH)-1:0]] == w_val) &&
                         dut.s_tuser == udp_tx_meta_t'{dip: wu.sip, dport: wu.sport, sport: PORT}));
        h_wp:   assert (w_st == 2'd0 || w_st == 2'd3 || w_pos < 11'(DEPTH));
    end
    always @(*) if (!init && rst_n) c_echo: cover (w_st == 2'd2 && s_beat && s_tlast && w_len == 11'd3);
endmodule

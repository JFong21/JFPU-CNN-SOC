// Formal harness for md_rx, the feed parser and sequencer (8 slots, the real configuration).
//
// The solver plays the stack on m_* (AXI-Stream: once tvalid is up, it and the beat hold until
// tready; tuser held through a datagram) with any bytes, the book on msg_rdy and the engine on
// eop_rdy. Proved for any number of cycles (k-induction):
//   p_eop      eop_v only between datagrams: after a datagram's last byte, before the next's first
//   p_wait     inside a datagram the parser holds the stream only for its own one-clock steps
//              (end of header, end of message) or while the book is busy (msg_v up): never for
//              eop_rdy, i.e. never for the output. This is the half of the deadlock argument
//              that is the parser's (md_engine has the other half)
//   p_step     those one-clock steps really take one clock
//   p_hold     msg_v stays up until msg_rdy, with the message fields unchanged
//   p_seq      the message being handed to the book is the one numbered expected - 1: the one
//              just applied, so the book sees messages in sequence order, each once
//   p_nogap    inside a packet being applied, the current message is never numbered past expected
//   p_mono     expected never goes down, and goes up by at most one a clock, except when a 'C'
//              starts over (back to 1)
module rx_formal (
    input logic        clk,
    input logic        rst_n,
    input logic        m_tvalid,
    input logic [7:0]  m_tdata,
    input logic        m_tlast,
    input logic [74:0] m_tuser,
    input logic [31:0] m_tts,
    input logic        msg_rdy,
    input logic        eop_rdy
);
    import md_pkg::*;
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume (!rst_n);

    logic         m_tready, msg_v, side_ok, side, eop_v, eop_req, boundary;
    op_t          op;
    logic [2:0]   slot;
    logic [63:0]  ref_no, nref, req_seq, expected;
    logic [31:0]  shares, price, pub_ip, req_ip, eop_ts, eop_ip;
    logic [7:0][15:0] locate;
    logic [7:0][31:0] base;
    logic [15:0]  pub_port, req_port, req_cnt, eop_port;
    logic [1:0]   eop_kind;
    logic [79:0]  req_sess;
    logic [10:0]  eop_len;
    logic ev_pkt, ev_applied, ev_dup, ev_gap, ev_req, ev_bad_session, ev_malformed, ev_other_type,
          ev_other_symbol, ev_eos;
    net_pkg::udp_rx_meta_t mu;
    assign mu = m_tuser;
    md_rx #(.NSYM (8), .REQ_WAIT (100)) dut (
        .clk, .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser (mu), .m_tts,
        .msg_v, .msg_rdy, .op, .slot, .side_ok, .side, .ref_no, .nref, .shares, .price,
        .locate, .base, .pub_ip, .pub_port, .req_ip, .req_port,
        .eop_v, .eop_rdy, .eop_kind, .eop_req, .req_sess, .req_seq, .req_cnt, .eop_ts, .eop_len,
        .eop_ip, .eop_port,
        .ev_pkt, .ev_applied, .ev_dup, .ev_gap, .ev_req, .ev_bad_session, .ev_malformed,
        .ev_other_type, .ev_other_symbol, .ev_eos, .expected, .boundary
    );

    // ---- the stack's side: AXI-Stream, tuser held through a datagram -----------------------------
    logic in_pkt;                        // a datagram's first byte taken, its last not yet
    logic m_wait;
    logic [7:0] m_d; logic m_l; logic [74:0] m_u, pkt_u;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            in_pkt <= 1'b0; m_wait <= 1'b0;
        end else begin
            m_wait <= m_tvalid && !m_tready;
            m_d <= m_tdata; m_l <= m_tlast; m_u <= m_tuser;
            if (m_tvalid && m_tready) begin
                in_pkt <= !m_tlast;
                pkt_u  <= m_tuser;
            end
        end
    end
    always @(*) if (rst_n && !init) begin
        if (m_wait) assume (m_tvalid && m_tdata == m_d && m_tlast == m_l && m_tuser == m_u);
        if (in_pkt && m_tvalid) assume (m_tuser == pkt_u);
    end

    // ---- properties ------------------------------------------------------------------------------------
    logic [63:0] exp_q;
    logic        mv_q, commit_q;
    logic [63:0] ref_q, nref_q;
    logic [31:0] sh_q, px_q;
    logic [2:0]  slot_q;
    op_t         op_q;
    logic [3:0]  st_q;
    always_ff @(posedge clk) begin
        exp_q <= expected; mv_q <= msg_v && !msg_rdy && rst_n;
        commit_q <= eop_v && eop_rdy && eop_kind == 2'd1;
        ref_q <= ref_no; nref_q <= nref; sh_q <= shares; px_q <= price; slot_q <= slot; op_q <= op;
        st_q <= rst_n ? dut.st : 4'd0;
    end
    always @(posedge clk) if (rst_n && !init) begin
        p_eop:  assert (!eop_v || !in_pkt);
        // (the link between the parser's state and the stream, which makes the rest inductive)
        p_track: assert (dut.st == 4'd0 || dut.st == 4'd10 ? !in_pkt :
                         dut.st == 4'd2 || dut.st == 4'd6 || dut.st == 4'd7 ? in_pkt == !dut.last_seen :
                         in_pkt);
        p_wait: assert (!in_pkt || m_tready || dut.st == 4'd2 || dut.st == 4'd6 || msg_v);
        p_step: assert (!(st_q == 4'd2 && dut.st == 4'd2) && !(st_q == 4'd6 && dut.st == 4'd6));
        p_seq:  assert (!msg_v || dut.mseq == expected - 64'd1);
        // inside an accepted packet the current message is never past `expected` (no gap)
        p_nogap: assert (!(dut.st >= 4'd3 && dut.st <= 4'd6) || dut.mseq <= expected);
    end
    always @(posedge clk) if (rst_n && !init && $past(rst_n)) begin
        p_hold: assert (!mv_q || (msg_v && ref_no == ref_q && nref == nref_q && shares == sh_q &&
                                  price == px_q && slot == slot_q && op == op_q));
        p_mono: assert (commit_q ? expected == 64'd1 : (expected == exp_q || expected == exp_q + 64'd1));
    end

    // reachability: a message handed over, a duplicate, a 'C' committed (step 64). A gap with a
    // re-request needs a 'C' first and then a feed header: over 85 steps, past the cover depth
    // (70, ~30 min), so the block tests (test_gaps, test_request_every_gap) cover that one.
    always @(posedge clk) if (rst_n && !init) begin
        c_msg: cover (msg_v && msg_rdy);
        c_dup: cover (ev_dup);
        c_cfg: cover (commit_q);
    end
endmodule

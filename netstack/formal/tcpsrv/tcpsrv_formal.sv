// Formal harness for tcp_server, the stateless TCP server.
//
// The solver plays the stack (any segments on tm_*, obeying AXI-Stream with tuser steady
// through a segment; ts_tready whenever it likes) and http_status (any response bytes on
// rsp_*, held while waiting for rsp_ready, only after go). Proved for any number of cycles
// (k-induction):
//   p_ts_hold   ts_tvalid holds until ts_tready, with ts_tdata/ts_tlast/ts_tuser unchanged
//   p_tm_steady tm_tready, once up, stays up until a segment's last beat is taken (the engine
//               relies on it: net_engine.sv, the TCP app's contract)
//   p_back      every segment goes back where the last one came from: its MAC, IP and port,
//               from the port it was sent to
//   p_one       at most one segment out for each segment in
//   p_no_rst    a RST is never answered
//   p_rst_win   a RST advertises no window
//   p_rsp       a response (payload) only for a segment with ACK, no SYN, to PORT, whose
//               acknowledgment number is our cookie + 1 (offset 0) and with payload
//   p_cookie    the cookie round trip: a SYN+ACK carries seq = H + (epoch << 24); an ACK to
//               PORT that acknowledges H + (e << 24) + 1 + o, for e this epoch or the last
//               and o <= OMAX, is never answered with a RST; one from any other epoch is
//   p_go        go only for a response; rsp_ready only while sending one
//   p_mss       the MSS option goes on a SYN+ACK, and only there
module tcpsrv_formal (
    input logic        clk,
    input logic        rst_n,
    input logic        tm_tvalid,
    input logic [7:0]  tm_tdata,
    input logic        tm_tlast,
    input net_pkg::tcp_rx_meta_t tm_tuser,
    input logic        ts_tready,
    input logic        rsp_valid,
    input logic [7:0]  rsp_data,
    input logic        rsp_last
);
    import net_pkg::*;
    localparam int OMAX = 20;
    localparam int EL = 2;               // epoch: 4 clocks, so epochs roll over in a few steps
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume (!rst_n);

    // ---- the stack's tm_*: AXI-Stream, tuser steady through a segment -----------------------
    logic        tm_tready, tm_wait, tm_in;
    logic [7:0]  tm_d;
    logic        tm_l;
    tcp_rx_meta_t tm_u, tm_pu;
    always_ff @(posedge clk) begin
        if (!rst_n) begin tm_wait <= 1'b0; tm_in <= 1'b0; end
        else begin
            tm_wait <= tm_tvalid && !tm_tready;
            if (tm_tvalid && tm_tready) begin tm_in <= !tm_tlast; tm_pu <= tm_tuser; end
        end
        tm_d <= tm_tdata; tm_l <= tm_tlast; tm_u <= tm_tuser;
    end
    always @(*) if (!init && rst_n) begin
        if (tm_wait) assume (tm_tvalid && tm_tdata == tm_d && tm_tlast == tm_l && tm_tuser == tm_u);
        if (tm_in && tm_tvalid) assume (tm_tuser == tm_pu);
        if (tm_tvalid && tm_tuser.len == '0) assume (tm_tlast);
    end

    // ---- http_status's rsp_*: held while waiting, only between go and its last byte ---------
    logic        rsp_ready, go, rsp_on, rsp_wait;
    logic [7:0]  rsp_d;
    logic        rsp_l;
    always_ff @(posedge clk) begin
        if (!rst_n) begin rsp_on <= 1'b0; rsp_wait <= 1'b0; end
        else begin
            if (go) rsp_on <= 1'b1;
            if (rsp_valid && rsp_ready && rsp_last) rsp_on <= 1'b0;
            rsp_wait <= rsp_valid && !rsp_ready;
        end
        rsp_d <= rsp_data; rsp_l <= rsp_last;
    end
    always @(*) if (!init && rst_n) begin
        if (rsp_wait) assume (rsp_valid && rsp_data == rsp_d && rsp_last == rsp_l);
        if (!rsp_on) assume (!rsp_valid);
    end

    // ---- the DUT ----------------------------------------------------------------------------
    logic        ts_tvalid, ts_tlast, req_v, req_first;
    logic [7:0]  ts_tdata, req_d;
    tcp_tx_meta_t ts_tuser;
    logic [15:0] n_syn, n_rsp, n_rst;
    tcp_server #(.PORT (16'd80), .EPOCH_LOG2 (EL), .OMAX (OMAX)) dut (
        .clk, .rst_n, .tm_tvalid, .tm_tready, .tm_tdata, .tm_tlast, .tm_tuser,
        .ts_tvalid, .ts_tready, .ts_tdata, .ts_tlast, .ts_tuser,
        .req_v, .req_first, .req_d, .go, .rsp_valid, .rsp_ready, .rsp_data, .rsp_last,
        .n_syn, .n_rsp, .n_rst
    );

    // ---- properties ---------------------------------------------------------------------------
    logic        ts_wait;
    logic [7:0]  ts_d;
    logic        ts_l;
    tcp_tx_meta_t ts_u;
    logic        owe;                    // a segment came in and its answer (if any) isn't out
    tcp_rx_meta_t last_in;               // the last segment's tuser
    logic        tm_rdy_q, tm_end_q;
    always_ff @(posedge clk) begin
        if (!rst_n) begin ts_wait <= 1'b0; owe <= 1'b0; tm_rdy_q <= 1'b0; tm_end_q <= 1'b0; end
        else begin
            ts_wait <= ts_tvalid && !ts_tready;
            if (tm_tvalid && tm_tready && tm_tlast) begin owe <= 1'b1; last_in <= tm_tuser; end
            if (ts_tvalid && ts_tready && ts_tlast) owe <= 1'b0;
            if (dut.st == 2'd2 && dut.none) owe <= 1'b0;      // decided to say nothing
            tm_rdy_q <= tm_tready;
            tm_end_q <= tm_tvalid && tm_tready && tm_tlast;
        end
        ts_d <= ts_tdata; ts_l <= ts_tlast; ts_u <= ts_tuser;
    end
    logic [31:0] h, ck, dd, dl;
    assign h  = dut.h;
    assign ck = h + {dut.ep, 24'd0};
    assign dd = dut.r.ack - h - 32'd1;
    assign dl = last_in.ack - h - 32'd1;     // (a 32-bit wire: inside a wider == it would borrow)
    logic dec_rst_case;                  // S_DEC with an ACK to PORT that isn't a SYN or a RST
    assign dec_rst_case = dut.st == 2'd2 && dut.r.flags[4] && !dut.r.flags[1] && !dut.r.flags[2] &&
                          dut.r.dport == 16'd80;
    always @(*) if (!init && rst_n) begin
        p_ts_hold:  assert (!ts_wait || (ts_tvalid && ts_tdata == ts_d && ts_tlast == ts_l && ts_tuser == ts_u));
        p_tm_steady: assert (!(tm_rdy_q && !tm_end_q) || tm_tready);
        p_back:     assert (!ts_tvalid || (ts_tuser.dmac == last_in.smac && ts_tuser.dip == last_in.sip &&
                            ts_tuser.dport == last_in.sport && ts_tuser.sport == last_in.dport));
        p_one:      assert (!ts_tvalid || owe);
        p_no_rst:   assert (!ts_tvalid || !last_in.flags[2]);
        p_rst_win:  assert (!(ts_tvalid && ts_tuser.flags[2]) || ts_tuser.win == '0);
        p_rsp:      assert (!(ts_tvalid && !ts_tuser.nodata) || (last_in.flags[4] && !last_in.flags[1] &&
                            last_in.dport == 16'd80 && last_in.len != '0 && ts_tuser.seq == last_in.ack &&
                            ts_tuser.flags == 6'b011001 && dl[23:0] == '0));
        p_cookie1:  assert (!(dut.st == 2'd2 && dut.t_flags[1]) || dut.t_seq == ck);
        p_cookie2:  assert (!dec_rst_case || ((dd[31:24] == dut.ep || dd[31:24] == dut.ep - 8'd1) &&
                            dd[23:0] <= 24'(OMAX)) == !dut.t_flags[2]);
        p_mss:      assert (!ts_tvalid || ts_tuser.mss == (ts_tuser.flags[1] && ts_tuser.flags[4]));
        p_go:       assert ((!go || (dut.st == 2'd2 && dut.req)) && (!rsp_ready || (dut.st == 2'd3 && !dut.o_nodata)));
    end
    // helpers for the induction (tcp_server states: 0 S_RX 1 S_HASH 2 S_DEC 3 S_TX)
    always @(*) if (!init && rst_n) begin
        h_r:    assert (dut.st == 2'd0 || (dut.r == last_in && owe));
        h_rx:   assert (dut.st != 2'd0 || !owe);
        h_tm:   assert (dut.st == 2'd0 || !tm_in);
        h_first: assert (dut.first == !tm_in);
        h_hk:   assert (dut.st != 2'd1 || dut.hk <= 4'd9);
        h_rsp:  assert (rsp_on == (dut.st == 2'd3 && !dut.o_nodata) || (!rsp_on && dut.st == 2'd3));
        h_tx:   assert (dut.st != 2'd3 || (dut.o_nodata ? !rsp_on : 1'b1));
        h_dec:  assert (!rsp_on || (dut.st == 2'd3 && !dut.o_nodata));
        h_ts:   assert (!ts_wait || dut.st == 2'd3);
        h_o:    assert (dut.st != 2'd3 || (!dut.o_flags[2] || dut.ts_tuser.win == '0));
        h_ov:   assert (dut.st != 2'd3 || dut.o_nodata || (dut.r.flags[4] && !dut.r.flags[1] &&
                        !dut.r.flags[2] && dut.r.dport == 16'd80 && dut.r.len != '0 &&
                        dut.o_seq == dut.r.ack && dut.o_flags == 6'b011001 && dd[23:0] == '0));
        h_or:   assert (dut.st != 2'd3 || !dut.r.flags[2]);
    end
    always @(*) if (!init && rst_n) begin
        c_synack: cover (ts_tvalid && ts_tready && ts_tuser.flags == 6'b010010);
        c_rsp:    cover (ts_tvalid && ts_tready && ts_tlast && !ts_tuser.nodata);
        c_rst:    cover (ts_tvalid && ts_tready && ts_tuser.flags == 6'b000100 && dut.r.dport == 16'd80);
        c_close:  cover (ts_tvalid && ts_tready && ts_tuser.flags == 6'b010000);
    end
endmodule

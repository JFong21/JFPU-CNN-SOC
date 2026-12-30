// Formal harness for kv_rx, the request side (NSLOT request slots; the proof uses 2 and 4).
//
// The solver plays the stack on m_* (any datagrams: any port, length 1..2047, any bytes; tuser
// held through a datagram) and kv_cmd on rq_done (any time a request is waiting). Proved for any
// number of cycles (k-induction):
//   p_ready  m_tready is always up: the stack never waits on us (the stack contract)
//   p_keep   a datagram is handed to kv_cmd exactly when it is to port 11211, at least 8 bytes long,
//            with total = 1 in its frame header, and a slot was free at its first byte; otherwise
//            it is dropped, and counted (ev_drop) exactly when the reason was no free slot
//   p_order  requests come out in arrival order, each once, with their length - 8, request ID,
//            source address and port
//   p_safe   a slot is never written while it holds a request
module kv_rx_formal #(
    parameter int NSLOT = 2
)(
    input logic        clk,
    input logic        rst_n,
    input logic        m_tvalid,
    input logic [7:0]  m_tdata,
    input logic        m_tlast,
    input logic [74:0] m_tuser,
    input logic        rq_done,
    input logic [10:0] rq_raddr
);
    import kv_pkg::*;
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume (!rst_n);

    net_pkg::udp_rx_meta_t mu;
    assign mu = m_tuser;
    logic        m_tready, rq_full, ev_drop;
    logic [10:0] rq_len;
    logic [15:0] rq_id, rq_sport;
    logic [31:0] rq_sip;
    logic [7:0]  rq_rdata;
    kv_rx #(.NSLOT (NSLOT)) dut (
        .clk, .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser (mu),
        .rq_full, .rq_len, .rq_id, .rq_sip, .rq_sport, .rq_done, .rq_raddr, .rq_rdata, .ev_drop
    );

    // ---- the stack: a datagram's tuser holds from its first byte to its last; at most 2047 bytes
    logic        in_dg;                     // a datagram's first byte taken, its last not yet
    logic [10:0] cnt;                       // its bytes so far
    net_pkg::udp_rx_meta_t mu_q;
    always @(posedge clk) begin
        if (!rst_n) begin in_dg <= 1'b0; cnt <= '0; end
        else if (m_tvalid) begin
            in_dg <= !m_tlast;
            cnt <= m_tlast ? 11'd0 : cnt + 11'd1;
            mu_q <= mu;
        end
    end
    always @(*) begin
        if (cnt != 11'd0 && m_tvalid) assume (mu == mu_q);
        if (cnt == 11'd2046 && m_tvalid) assume (m_tlast);
        if (rq_done) assume (rq_full);
    end

    // ---- the solver's own record of what should come out: a queue of NSLOT requests ------------
    localparam int SB = $clog2(NSLOT);
    logic [NSLOT-1:0][10:0] glen;            // (packed: so they show in a trace)
    logic [NSLOT-1:0][15:0] gid;
    logic [NSLOT-1:0][31:0] gsip;
    logic [NSLOT-1:0][15:0] gport;
    logic [SB-1:0] gw, gr;
    logic [SB:0]   gn;
    // the datagram coming in: does it go in? (port, a free slot at its first byte, header so far)
    logic        g_take, g_hdr;
    logic [15:0] g_id;
    logic        take_first, accept, room_first;
    assign room_first = gn != (SB+1)'(NSLOT);
    assign take_first = mu.dport == PORT && room_first;
    logic        tk, dropq;
    assign tk = cnt == 11'd0 ? take_first : g_take;
    // the datagram is handed over at its last byte when taken, >= 8 bytes and bytes 4..5 = 0, 1
    assign accept = m_tvalid && m_tlast && tk && cnt >= 11'd7 && g_hdr;
    always @(posedge clk) begin
        if (!rst_n) begin
            gw <= '0; gr <= '0; gn <= '0; g_take <= 1'b0; g_hdr <= 1'b1; g_id <= '0;
        end else begin
            if (m_tvalid) begin
                if (cnt == 11'd0) begin g_take <= take_first; g_hdr <= 1'b1; end
                if (cnt == 11'd0) g_id[15:8] <= m_tdata;
                if (cnt == 11'd1) g_id[7:0] <= m_tdata;
                if ((cnt == 11'd4 && m_tdata != 8'd0) || (cnt == 11'd5 && m_tdata != 8'd1)) g_hdr <= 1'b0;
            end
            if (accept) begin
                glen[gw] <= cnt - 11'd7; gid[gw] <= g_id; gsip[gw] <= mu.sip; gport[gw] <= mu.sport;
                gw <= gw + 1'b1;
            end
            if (rq_done) gr <= gr + 1'b1;
            gn <= gn + (SB+1)'(accept) - (SB+1)'(rq_done);
        end
    end

    always @(*) if (rst_n && !init) begin
        p_ready: assert (m_tready);
        p_drop:  assert (ev_drop == dropq);
        p_order: assert (rq_full == (gn != '0) &&
                         (gn == '0 || (rq_len == glen[gr] && rq_id == gid[gr] && rq_sip == gsip[gr] &&
                                       rq_sport == gport[gr])));
        p_safe:  assert (!(dut.wr && dut.full[dut.wslot]));
        // (invariants for the induction)
        i_ptr:   assert (gw == dut.wslot && gr == dut.cur && gn == $countones(dut.full));
        i_cnt:   assert (gw == SB'(int'(gr) + int'(gn)) && gn <= (SB+1)'(NSLOT));
        i_dg:    assert (dut.cnt == cnt && cnt <= 11'd2046 && (cnt == 11'd0 || (dut.keep == g_take && (!g_take || dut.hdr_ok == g_hdr) &&
                         (!g_take || dut.rid[dut.wslot][15:8] == g_id[15:8]) &&
                         (!g_take || cnt < 11'd2 || dut.rid[dut.wslot][7:0] == g_id[7:0]))));
        i_take:  assert (!(cnt != 11'd0 && g_take) || !dut.full[dut.wslot]);
    end
    // the slots in use are the NSLOT after cur, in order, and hold the recorded requests
    for (genvar i = 0; i < NSLOT; i++) begin : g_slot
        logic [SB-1:0] d;                   // how far slot i is after the oldest request
        logic [SB:0]   dx;
        assign d  = SB'(i) - gr;
        assign dx = {1'b0, d};
        always @(*) if (rst_n && !init) begin
            i_slot: assert (dut.full[i] == (dx < gn) &&
                            (!dut.full[i] || (dut.len[i] == glen[i] && dut.rid[i] == gid[i] &&
                                              dut.sip[i] == gsip[i] && dut.sport[i] == gport[i])));
        end
    end
    // (ev_drop: one clock after the first byte of a datagram to the port that found no free slot)
    always @(posedge clk) dropq <= rst_n && m_tvalid && cnt == 11'd0 && mu.dport == PORT && !room_first;

    // reachability: a request in every slot, then one dropped
    always @(*) if (rst_n) begin
        c_full: cover (gn == (SB+1)'(NSLOT) && ev_drop);
    end
endmodule

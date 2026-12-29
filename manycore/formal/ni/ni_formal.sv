// Formal harness for the network interface (manycore/formal/ni/ni.sby, docs/learn/66).
//
// The router proofs assume things about what the local port injects (E1 valid/ready, E3 a
// header names a node of the mesh) and the liveness argument assumes a packet goes out without
// gaps. Those are the network interface's side of the deal, so they are proven here, on the
// real noc_ni, against a completely free CPU (any register access, any time, kept only to the
// Wishbone rule that a stalled request is held) and a free network (any ready, any flit):
//
//   N1 valid/ready on inj: a flit offered and not taken is offered again, unchanged (E1)
//   N2 a packet's header names a node of the mesh, has this tile as source, and len = the
//      words appended since the last SEND; a SEND outside the mesh sends nothing (E3)
//   N3 the packet is exactly the words appended, in order, unchanged, and last is set on its
//      final flit only (on the header if it has no words)
//   N4 no gaps: once a header has gone, the rest of the packet is offered every cycle until its
//      last flit has gone (the liveness argument's "packets leave whole")
//   N5 the receive side is a FIFO: any flit the network hands over (a chosen one, symbolic)
//      is the one RXDATA returns after exactly the flits that came in before it; RX_LAST
//      and RX_AVAIL describe it while it waits, and none is lost or doubled
//
// TXW and RXW are small here (4 words) so the solver can see full buffers; the RTL is the same
// for any power of 2.
module ni_formal import noc_pkg::*; #(
    parameter int W = 3, H = 2,
    parameter int X = 2, Y = 1,
    parameter int TXW = 4,
    parameter int RXW = 4
)(
    input logic        clk,
    input logic        stb,
    input logic        we,
    input logic [4:0]  adr,
    input logic [31:0] dat_w,
    input logic        inj_ready,
    input logic        ej_valid,
    input flit_t       ej_flit,
    input logic        pick              // N5: follow this ej flit (first one taken with pick high)
);
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;

    logic        ack, stall, led, inj_valid, ej_ready;
    logic [31:0] dat_r;
    flit_t       inj_flit;

    noc_ni #(.W(W), .H(H), .X(X), .Y(Y), .TXW(TXW), .RXW(RXW)) dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .ack, .dat_r, .stall,
        .inj_valid, .inj_ready, .inj_flit, .ej_valid, .ej_ready, .ej_flit, .led);

    // ---- the CPU: Wishbone, a stalled request is held ------------------------------------
    always_comb if (!rst_n) assume (!stb);
    always_ff @(posedge clk)
        if (rst_n && $past(rst_n) && $past(stb && stall)) begin
            assume (stb);
            assume (we == $past(we) && adr == $past(adr) && dat_w == $past(dat_w));
        end

    logic take;
    assign take = stb && !stall;
    logic [2:0] off;
    assign off = adr[4:2];

    // ---- transmit: what the CPU appended, and the packet that should go out ----------------
    localparam int TA = $clog2(TXW);
    logic [31:0] sw [TXW];               // words appended since the last SEND
    logic [TA:0] sn;
    logic [31:0] pk [TXW];               // the packet going out
    logic [TA:0] pn;
    logic [31:0] ph;                     // its header
    logic        going;                  // a packet is due on inj
    logic [TA:0] sent;                   // its flits gone so far (0: the header is next)

    wire wr_data = take && we && off == 3'd0;
    wire wr_send = take && we && off == 3'd1;
    wire in_mesh = int'(dat_w[31:28]) < W && int'(dat_w[27:24]) < H;
    wire txf     = inj_valid && inj_ready;

    always_ff @(posedge clk)
        if (!rst_n) begin
            sn <= '0; going <= 1'b0; sent <= '0; pn <= '0; ph <= '0;
        end else begin
            if (wr_data && sn != (TA+1)'(TXW)) begin sw[sn[TA-1:0]] <= dat_w; sn <= sn + 1'b1; end
            if (wr_send) begin
                sn <= '0;
                if (in_mesh) begin
                    going <= 1'b1; sent <= '0; pn <= sn;
                    for (int i = 0; i < TXW; i++) pk[i] <= sw[i];
                    ph <= {dat_w[31:24], 4'(X), 4'(Y), 8'(sn), dat_w[7:0]};
                end
            end
            if (txf) begin
                sent <= sent + 1'b1;
                if (inj_flit[32]) going <= 1'b0;
            end
        end

    always_comb
        if (rst_n) begin
            assert (inj_valid == going);                                              // N2, N4
            if (inj_valid) begin
                if (sent == '0) begin
                    assert (inj_flit[31:0] == ph);                                    // N2
                    assert (int'(inj_flit[31:28]) < W && int'(inj_flit[27:24]) < H);
                    assert (inj_flit[32] == (pn == '0));                              // N3
                end else begin
                    assert (sent <= pn);
                    assert (inj_flit[31:0] == pk[sent[TA:0] - 1'b1]);                 // N3
                    assert (inj_flit[32] == (sent == pn));
                end
            end
        end

    always_ff @(posedge clk)                                                           // N1
        if (rst_n && $past(rst_n) && $past(inj_valid && !inj_ready)) begin
            assert (inj_valid);
            assert (inj_flit == $past(inj_flit));
        end

    // strengthening: the shadow is the interface's own state
    always_comb
        if (rst_n) begin
            assert (dut.busy == going);
            if (!going) assert (dut.txn == sn);
            for (int i = 0; i < TXW; i++)
                if (!going && i < int'(sn)) assert (dut.tx_mem[i] == sw[i]);
            if (going) begin
                assert (dut.txn == pn && sn == '0);
                assert (dut.hdr == ph);
                assert (dut.in_hdr == (sent == '0));
                if (sent != '0) assert (dut.ptr == sent - 1'b1);
                for (int i = 0; i < TXW; i++)
                    if (i < int'(pn)) assert (dut.tx_mem[i] == pk[i]);
            end
            assert (int'(sn) <= TXW && int'(pn) <= TXW);
        end

    // ---- receive: follow one flit through the FIFO ---------------------------------------
    localparam int CW = $clog2(RXW+1) + 1;
    wire         ejf    = ej_valid && ej_ready;
    wire         rd_rx  = take && !we && off == 3'd3;
    wire         popped = rd_rx && !dut.rx_empty;
    logic        armed, done, chk;       // following a flit; it has been read; check dat_r now
    flit_t       v;
    logic [CW-1:0] ahead;                // flits still in front of it

    always_ff @(posedge clk)
        if (!rst_n) begin
            armed <= 1'b0; done <= 1'b0; chk <= 1'b0; ahead <= '0; v <= '0;
        end else begin
            chk <= 1'b0;
            if (!armed && !done && ejf && pick) begin
                armed <= 1'b1; v <= ej_flit;
                ahead <= CW'(dut.rx_cnt) - CW'(popped);
            end else if (armed && popped) begin
                if (ahead == '0) begin armed <= 1'b0; done <= 1'b1; chk <= 1'b1; end
                else ahead <= ahead - 1'b1;
            end
        end

    always_comb
        if (rst_n) begin
            if (armed) begin                                                          // N5
                assert (int'(ahead) < int'(dut.rx_cnt));            // still inside: not lost
                // at the head and visible to the CPU (the FIFO may need one clock to move a
                // word from the RAM into its output register first)
                if (ahead == '0 && !dut.rx_empty) assert (dut.rx_head == v);
            end
            if (chk) assert (ack && dat_r == v[31:0]);
            assert (int'(dut.rx_cnt) <= RXW + 1);
            assert (ej_ready == (int'(dut.u_rx.n) != RXW));
        end
    // STATUS describes the head
    always_ff @(posedge clk)
        if (rst_n && $past(rst_n) && $past(take && !we && off == 3'd2))
            assert (dat_r[0] == $past(!dut.rx_empty) &&
                    dat_r[3] == $past(!dut.rx_empty && dut.rx_head[32]) &&
                    dat_r[31:16] == 16'($past(dut.rx_cnt)));

    // strengthening for the FIFO: storage and count agree, the followed flit sits at its place
    always_comb
        if (rst_n) begin
            assert (int'(dut.u_rx.n) <= RXW);
            assert (dut.u_rx.wp == dut.u_rx.rp + dut.u_rx.n[$clog2(RXW)-1:0]);
            // where the followed flit is: the output register holds place 0 when it is full,
            // the RAM holds the rest from rp on
            if (armed && dut.u_rx.ov && ahead != '0)
                assert (dut.u_rx.mem[dut.u_rx.rp + $clog2(RXW)'(ahead - 1'b1)] == v);
            if (armed && !dut.u_rx.ov)
                assert (dut.u_rx.mem[dut.u_rx.rp + $clog2(RXW)'(ahead)] == v);
            assert (dut.rx_cnt == CW'(dut.u_rx.n) + CW'(dut.u_rx.ov));
        end

    // ---- covers ---------------------------------------------------------------------------
    always_comb
        if (rst_n) begin
            cover (txf && inj_flit[32] && pn == (TA+1)'(TXW));     // a full packet's last flit
            cover (chk && dut.rx_cnt == '0 && done);                // the followed flit read
            cover (armed && ahead == CW'(RXW));                     // ... from the back of a full FIFO
        end
endmodule

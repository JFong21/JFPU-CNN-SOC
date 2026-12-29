// Formal harness for one noc_router (manycore/formal/router/router.sby, docs/learn/66).
//
// The router sits at (MX, MY) of an MW x MH mesh. Its five inputs are driven by a free
// environment that only keeps the link rules (assume), and the harness checks the router's
// contract on its five outputs (assert). The contract is exactly what the neighbours assumed,
// so routers proven this way can be put side by side (assume-guarantee).
//
// Assumptions on every input (what a neighbour or the network interface guarantees):
//   E1 valid/ready: a flit offered and not taken is offered again, unchanged, next cycle
//   E2 a link off the edge of the mesh carries nothing
//   E3 headers name a node inside the mesh, and a header only comes in on the side XY routing
//      sends it from: from the west only if dx >= MX, from the east only if dx <= MX, from the
//      north or south only if dx == MX and dy >= MY / dy <= MY (the neighbour's E-guarantee)
//   E4 (live tasks) a packet is at most L flits; once its header is in, every next flit comes
//      within G cycles; every output on the mesh is ready at least once in any R cycles
//   E5 marking: the harness needs to see which input a flit came in on, so the environment writes
//      the input's number into bits the router never looks at (header bits 7:5, body bits 31:29).
//      The router's decisions depend only on valid, ready, last and header bits 31:24, so any
//      other data behaves the same (data independence); every other bit stays free.
//
// Guarantees on every output (assert):
//   G1 every flit that leaves is the oldest flit still inside from its input, unchanged:
//      nothing lost, doubled, reordered or corrupted (a shadow queue per input)
//   G2 a header leaves only by the port XY routing picks for (MX, MY): this is the turn rule
//      (nothing turns from north/south onto east/west) and E3 for the next router; nothing
//      ever leaves off the edge of the mesh
//   G3 wormhole: between a header and its packet's last flit, an output carries flits from
//      that header's input only, so packets leave whole and alone
//   G4 valid/ready: what an output offers and isn't taken stays the same (E1 for the next one)
//   G5 (live tasks) no flit waits inside the router more than B cycles: the router itself
//      can't lock up or starve an input. With E4 that is round robin among at most five
//      packets of at most L flits.
module router_formal import noc_pkg::*; #(
    parameter int MW = 3, MH = 3,        // the mesh
    parameter int MX = 1, MY = 1,        // this router
    parameter bit LIVE = 0,              // E4 + G5
    parameter int L = 3,                 // flits a packet, at most
    parameter int G = 2,                 // gap inside a packet, under
    parameter int R = 2,                 // cycles an output can be not ready, under
    parameter int B = 40                 // G5's bound
)(
    input logic        clk,
    input logic [4:0]  in_valid,
    input flit_t [4:0] in_flit,
    input logic [4:0]  out_ready
);
    localparam int D = 2;                // router DEPTH

    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;

    logic [4:0] in_ready, out_valid;
    flit_t [4:0] out_flit;

    noc_router #(.X(MX), .Y(MY), .DEPTH(D)) dut (
        .clk, .rst_n, .in_valid, .in_ready, .in_flit, .out_valid, .out_ready, .out_flit);

    // the spec's routing: written again here, not taken from noc_pkg
    function automatic int spec_route(input logic [3:0] dx, input logic [3:0] dy);
        if (int'(dx) > MX) return 2;                 // east
        if (int'(dx) < MX) return 4;                 // west
        if (int'(dy) > MY) return 3;                 // south
        if (int'(dy) < MY) return 1;                 // north
        return 0;                                    // local
    endfunction
    function automatic bit on_mesh(input int p);
        return p == 0 || (p == 1 && MY > 0) || (p == 3 && MY < MH-1) ||
               (p == 2 && MX < MW-1) || (p == 4 && MX > 0);
    endfunction
    function automatic logic [2:0] mark(input flit_t f, input logic hdr);
        return hdr ? f[7:5] : f[31:29];
    endfunction

    // ---- inputs: framing as the environment sees it, and the assumptions --------------------
    logic [4:0] i_mid;                   // input p is in the middle of a packet
    logic [3:0] i_len [5];               // flits of it so far
    logic [3:0] i_gap [5];
    logic [4:0] acc;
    assign acc = in_valid & in_ready;

    always_ff @(posedge clk)
        if (!rst_n)
            for (int p = 0; p < 5; p++) begin i_mid[p] <= 0; i_len[p] <= 0; i_gap[p] <= 0; end
        else
            for (int p = 0; p < 5; p++) begin
                if (acc[p]) begin
                    i_mid[p] <= !in_flit[p][32];
                    i_len[p] <= in_flit[p][32] ? 4'd0 : i_len[p] + 4'd1;
                end
                i_gap[p] <= (i_mid[p] && !in_valid[p]) ? i_gap[p] + 4'd1 : 4'd0;
            end

    always_comb
        for (int p = 0; p < 5; p++) begin
            if (!rst_n) assume (!in_valid[p]);
            if (!on_mesh(p)) assume (!in_valid[p]);                                 // E2
            if (!on_mesh(p)) assume (!out_ready[p]);
            if (in_valid[p]) begin
                assume (mark(in_flit[p], !i_mid[p]) == 3'(p));                      // E5
                if (!i_mid[p]) begin                                                // E3
                    assume (int'(in_flit[p][31:28]) < MW && int'(in_flit[p][27:24]) < MH);
                    if (p == 4) assume (int'(in_flit[p][31:28]) >= MX);
                    if (p == 2) assume (int'(in_flit[p][31:28]) <= MX);
                    if (p == 1) assume (int'(in_flit[p][31:28]) == MX && int'(in_flit[p][27:24]) >= MY);
                    if (p == 3) assume (int'(in_flit[p][31:28]) == MX && int'(in_flit[p][27:24]) <= MY);
                end
            end
            if (LIVE) begin                                                         // E4
                if (in_valid[p] && i_len[p] == 4'(L - 1)) assume (in_flit[p][32]);
                assume (i_gap[p] < 4'(G));
            end
        end

    // E1
    always_ff @(posedge clk)
        if (rst_n && $past(rst_n))
            for (int p = 0; p < 5; p++)
                if ($past(in_valid[p] && !in_ready[p])) begin
                    assume (in_valid[p]);
                    assume (in_flit[p] == $past(in_flit[p]));
                end

    // E4: outputs ready at least once in any R cycles
    logic [3:0] o_wait [5];
    always_ff @(posedge clk)
        for (int o = 0; o < 5; o++)
            o_wait[o] <= (!rst_n || out_ready[o]) ? 4'd0 : o_wait[o] + 4'd1;
    always_comb
        if (LIVE)
            for (int o = 0; o < 5; o++)
                if (on_mesh(o)) assume (o_wait[o] < 4'(R));

    // ---- shadow queues: what went in on each input and hasn't come out --------------------
    flit_t      sq   [5][D];
    logic [1:0] sq_n [5];
    logic [4:0] xfer;
    assign xfer = out_valid & out_ready;

    // which input each output's flit came from, by its mark; whether it is a header
    logic [4:0] o_mid;                   // output o is in the middle of a packet
    logic [2:0] o_src [5];               // and that packet came from this input
    logic [2:0] o_mark [5];
    logic [4:0] popq [5];                // popq[p][o]: output o took input p's oldest flit
    always_comb
        for (int p = 0; p < 5; p++) begin
            popq[p] = '0;
            for (int o = 0; o < 5; o++) begin
                o_mark[o] = mark(out_flit[o], !o_mid[o]);
                if (xfer[o] && o_mark[o] == 3'(p)) popq[p][o] = 1'b1;
            end
        end

    always_ff @(posedge clk)
        if (!rst_n)
            for (int p = 0; p < 5; p++) sq_n[p] <= 0;
        else
            for (int p = 0; p < 5; p++) begin
                automatic logic pop = |popq[p];
                automatic int n = int'(sq_n[p]);
                if (pop) begin
                    for (int k = 0; k < D - 1; k++) sq[p][k] <= sq[p][k+1];
                    n = n - 1;
                end
                if (acc[p]) sq[p][n] <= in_flit[p];
                sq_n[p] <= 2'(n + int'(acc[p]));
            end

    always_ff @(posedge clk)
        if (!rst_n)
            for (int o = 0; o < 5; o++) begin o_mid[o] <= 0; o_src[o] <= 0; end
        else
            for (int o = 0; o < 5; o++)
                if (xfer[o]) begin
                    o_mid[o] <= !out_flit[o][32];
                    if (!o_mid[o]) o_src[o] <= o_mark[o];
                end

    // ---- guarantees -------------------------------------------------------------------------
    always_comb
        if (rst_n)
            for (int o = 0; o < 5; o++) begin
                if (!on_mesh(o)) assert (!out_valid[o]);                       // G2
                if (out_valid[o]) begin
                    assert (int'(o_mark[o]) < 5);
                    if (!o_mid[o]) begin
                        assert (spec_route(out_flit[o][31:28], out_flit[o][27:24]) == o);
                        assert (int'(out_flit[o][31:28]) < MW && int'(out_flit[o][27:24]) < MH);
                    end else
                        assert (o_mark[o] == o_src[o]);                       // G3
                end
                if (xfer[o] && int'(o_mark[o]) < 5) begin                             // G1
                    assert (sq_n[o_mark[o]] != 0);
                    assert (out_flit[o] == sq[o_mark[o]][0]);
                end
            end
    always_comb
        if (rst_n)
        for (int p = 0; p < 5; p++) begin
            assert ($onehot0(popq[p]));                                        // G1
            assert (int'(sq_n[p]) <= D);
        end

    always_ff @(posedge clk)                                                           // G4
        if (rst_n && $past(rst_n))
            for (int o = 0; o < 5; o++)
                if ($past(out_valid[o] && !out_ready[o])) begin
                    assert (out_valid[o]);
                    assert (out_flit[o] == $past(out_flit[o]));
                end

    // G5: the oldest flit of each input leaves within B cycles
    logic [7:0] age [5];
    always_ff @(posedge clk)
        for (int p = 0; p < 5; p++)
            age[p] <= (!rst_n || sq_n[p] == 0 || |popq[p]) ? 8'd0 : age[p] + 8'd1;
    always_comb
        if (LIVE && rst_n)
            for (int p = 0; p < 5; p++) assert (int'(age[p]) < B);

    // ---- strengthening for induction: the shadow queues are the router's buffers ----------
    always_comb
        if (rst_n)
            for (int p = 0; p < 5; p++) begin
                assert (int'(sq_n[p]) == int'(dut.cnt[p]));
                for (int k = 0; k < D; k++)
                    if (k < int'(sq_n[p])) assert (sq[p][k] == dut.buf_q[p][1'(dut.rp[p] + 1'(k))]);
                // the input side is mid-packet iff the newest flit inside isn't a last one (or, with
                // nothing inside, iff the router is mid-packet on that input)
                assert (i_mid[p] == (sq_n[p] == 0 ? dut.mid[p] : !sq[p][sq_n[p] - 2'd1][32]));
            end
    always_comb
        if (rst_n)
            for (int o = 0; o < 5; o++) begin
                // an output in the middle of a packet is held by that packet's input, which is
                // in the middle of it too
                if (o_mid[o]) begin
                    assert (dut.locked[o] && dut.owner[o] == o_src[o]);
                    assert (dut.mid[o_src[o]]);
                end
                assert (dut.rr[o] < 3'd5);
                if (dut.locked[o]) assert (dut.owner[o] < 3'd5);
            end

    // ---- covers: the harness isn't vacuous ---------------------------------------------
    always_comb
        if (rst_n) begin
            c_long: cover (xfer[2] && o_mid[2] && out_flit[2][32] && xfer[0] && xfer[4]);
            c_all:  cover (&(xfer | ~5'b11111));
        end
endmodule

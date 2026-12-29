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
//   G5 the router itself never stalls or starves anyone: an output with a flit to send offers
//      it (no idling), and a waiting header goes out after at most 4 headers from other inputs
//      (round robin). So how long a flit waits depends only on how long the packets ahead of
//      it are and how fast the next router takes them: bounded, if those are (guide 66).
module router_formal import noc_pkg::*; #(
    parameter int MW = 3, MH = 3,        // the mesh
    parameter int MX = 1, MY = 1         // this router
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

    noc_router #(.X(MX), .Y(MY), .W(MW), .H(MH), .DEPTH(D)) dut (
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
    logic [4:0] acc;
    assign acc = in_valid & in_ready;

    always_ff @(posedge clk)
        if (!rst_n)
            for (int p = 0; p < 5; p++) i_mid[p] <= 0;
        else
            for (int p = 0; p < 5; p++) begin
                if (acc[p]) i_mid[p] <= !in_flit[p][32];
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
        end

    // E1
    always_ff @(posedge clk)
        if (rst_n && $past(rst_n))
            for (int p = 0; p < 5; p++)
                if ($past(in_valid[p] && !in_ready[p])) begin
                    assume (in_valid[p]);
                    assume (in_flit[p] == $past(in_flit[p]));
                end

    // ---- shadow queues: what went in on each input and hasn't come out --------------------
    flit_t      sq   [5][D];
    logic [D-1:0] sq_h [5];              // that entry is a header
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
                    for (int k = 0; k < D - 1; k++) begin sq[p][k] <= sq[p][k+1]; sq_h[p][k] <= sq_h[p][k+1]; end
                    n = n - 1;
                end
                if (acc[p]) begin sq[p][n] <= in_flit[p]; sq_h[p][n] <= !i_mid[p]; end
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

    // G5a no idling: an output that has a header asking for it (and is between packets), or is
    //     in the middle of a packet whose next flit is inside, offers a flit
    // G5b fairness: while a header waits for its output, at most 4 headers from other inputs go
    //     out there before it (round robin over the other four: one may already hold the
    //     output when it arrives, then at most the three between that one and it). G5a + G5b bound every wait by the environment's own delays
    //     (packet length, gaps, ready), with no assumption about them in this proof
    logic [2:0] want [5];                // the output input p's head header asks for
    logic [4:0] hwait;                   // input p's oldest flit is a header that didn't go
    always_comb
        for (int p = 0; p < 5; p++) begin
            want[p]  = 3'(spec_route(sq[p][0][31:28], sq[p][0][27:24]));
            hwait[p] = sq_n[p] != 0 && sq_h[p][0];
        end
    always_comb
        if (rst_n)
            for (int o = 0; o < 5; o++) begin
                for (int p = 0; p < 5; p++)
                    if (hwait[p] && want[p] == 3'(o) && !o_mid[o]) assert (out_valid[o]);
                if (o_mid[o] && sq_n[o_src[o]] != 0) assert (out_valid[o]);
            end
    logic [2:0] passed [5];              // headers of other inputs out of want[p] since p's header got to the front
    always_ff @(posedge clk)
        for (int p = 0; p < 5; p++)
            if (!rst_n || !hwait[p] || |popq[p]) passed[p] <= 0;
            else if (xfer[want[p]] && !o_mid[want[p]] && o_mark[want[p]] != 3'(p) && passed[p] != 3'd7)
                passed[p] <= passed[p] + 3'd1;
    always_comb
        if (rst_n) for (int p = 0; p < 5; p++) assert (passed[p] <= 3'd4);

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
                    assert (dut.locked[o] && dut.owner_oh[o] == (5'b1 << o_src[o]));
                    assert (dut.mid[o_src[o]]);
                end
                assert (dut.rr[o] < 3'd5);
                if (dut.locked[o]) assert ($onehot(dut.owner_oh[o]));
            end

    // ---- covers: the harness isn't vacuous ---------------------------------------------
    always_comb
        if (rst_n) begin
            c_long: cover (xfer[2] && o_mid[2] && out_flit[2][32] && xfer[0] && xfer[4]);
            c_all:  cover (&(xfer | ~5'b11111));
            c_fair: cover (passed[0] == 3'd4);       // G5b's bound is reached, so it is the tight one
        end
endmodule

// One router of the mesh (docs/learn/66): five ports (local, north, east, south, west),
// wormhole switching, XY routing, round-robin output arbitration.
//
// Each input has a DEPTH-flit buffer; its ready is "buffer not full", from flops. The flit at
// the head of an input's buffer is a header when the input is not in the middle of a packet
// (mid = 0). A header asks for the output xy_route() picks. An output that nobody holds gives
// itself to one of the inputs asking for it, round robin from the input after the last
// winner, and from then on takes flits from that input only, until the flit with last = 1 has
// gone through: a packet's flits leave in one unbroken train (wormhole switching), and the
// output can't be taken over in the middle. The winner is picked and its header sent in the
// same cycle when the next router has room (no extra latency per hop); if it has no room, the
// output still belongs to the winner, so what an output offers never changes while it waits.
//
// Why the network can't lock up (docs/learn/66, manycore/formal): with XY routing a packet
// never turns from a north/south link onto an east/west one, so links can be numbered such
// that every packet uses them in increasing order: no cycle of packets each waiting for the
// next one's link (Dally and Seitz). formal/router.sby proves the turn rule and the rest of
// this router's contract; formal/mesh.sby checks whole small meshes.
module noc_router import noc_pkg::*; #(
    parameter int X     = 0,             // this router's column and row
    parameter int Y     = 0,
    parameter int DEPTH = 2              // input buffer flits, a power of 2 (2 is full speed)
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic [4:0]    in_valid,
    output logic [4:0]    in_ready,
    input  flit_t [4:0]   in_flit,
    output logic [4:0]    out_valid,
    input  logic [4:0]    out_ready,
    output flit_t [4:0]   out_flit
);
    localparam int AW = $clog2(DEPTH);
    if (DEPTH < 2 || (1 << AW) != DEPTH) begin : g_bad
        $error("noc_router: DEPTH must be a power of 2, at least 2");
    end

    // ---- input buffers ------------------------------------------------------------------
    flit_t          buf_q [5][DEPTH];
    logic [AW:0]    cnt   [5];
    logic [AW-1:0]  rp    [5], wp [5];
    logic [4:0]     hv;                  // a flit waits at the head
    flit_t [4:0]    head;
    logic [4:0]     mid;                 // in the middle of a packet: the head is not a header
    logic [4:0]     pop;

    always_comb
        for (int i = 0; i < 5; i++) begin
            in_ready[i] = cnt[i] != (AW+1)'(DEPTH);
            hv[i]       = cnt[i] != '0;
            head[i]     = buf_q[i][rp[i]];
        end

    always_ff @(posedge clk)
        for (int i = 0; i < 5; i++)
            if (in_valid[i] && in_ready[i]) buf_q[i][wp[i]] <= in_flit[i];

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)
            for (int i = 0; i < 5; i++) begin
                cnt[i] <= '0; rp[i] <= '0; wp[i] <= '0; mid[i] <= 1'b0;
            end
        else
            for (int i = 0; i < 5; i++) begin
                if (in_valid[i] && in_ready[i]) wp[i] <= wp[i] + 1'b1;
                if (pop[i]) begin
                    rp[i]  <= rp[i] + 1'b1;
                    mid[i] <= !head[i][32];
                end
                cnt[i] <= cnt[i] + (AW+1)'(in_valid[i] && in_ready[i]) - (AW+1)'(pop[i]);
            end

    // ---- route: which output each waiting header asks for -------------------------------
    logic [4:0] req [5];                 // req[o][i]: input i's header asks for output o
    always_comb begin
        for (int o = 0; o < 5; o++) req[o] = '0;
        for (int i = 0; i < 5; i++)
            if (hv[i] && !mid[i])
                req[xy_route(head[i][31:28], head[i][27:24], 4'(X), 4'(Y))][i] = 1'b1;
    end

    // ---- outputs: hold, arbitrate, cross ------------------------------------------------
    logic [4:0] locked;                  // output o belongs to input owner[o]
    logic [2:0] owner [5];
    logic [2:0] rr    [5];               // round robin: search starts at this input
    logic [2:0] win   [5];
    logic       any   [5];
    logic [2:0] sel   [5];
    logic [4:0] xfer;

    always_comb
        for (int o = 0; o < 5; o++) begin
            // the first asking input at or after rr[o], wrapping around
            any[o] = |req[o];
            win[o] = rr[o];
            for (int k = 4; k >= 0; k--) begin
                automatic logic [3:0] j = 4'(rr[o]) + 4'(k);
                if (j >= 4'd5) j = j - 4'd5;
                if (req[o][j[2:0]]) win[o] = j[2:0];
            end
            sel[o]       = locked[o] ? owner[o] : win[o];
            out_valid[o] = (locked[o] || any[o]) && hv[sel[o]];
            out_flit[o]  = head[sel[o]];
            xfer[o]      = out_valid[o] && out_ready[o];
        end

    always_comb begin
        pop = '0;
        for (int o = 0; o < 5; o++)
            if (xfer[o]) pop[sel[o]] = 1'b1;
    end

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)
            for (int o = 0; o < 5; o++) begin
                locked[o] <= 1'b0; owner[o] <= '0; rr[o] <= '0;
            end
        else
            for (int o = 0; o < 5; o++) begin
                if (!locked[o] && any[o]) begin
                    owner[o] <= win[o];
                    rr[o]    <= (win[o] == 3'd4) ? 3'd0 : win[o] + 3'd1;
                    // a one-flit packet that goes straight through never holds the output
                    locked[o] <= !(xfer[o] && out_flit[o][32]);
                end else if (locked[o] && xfer[o] && out_flit[o][32])
                    locked[o] <= 1'b0;
            end
endmodule

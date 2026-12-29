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
    parameter int W     = 16,            // the mesh (links past its edge aren't built)
    parameter int H     = 16,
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

    // ---- which input may feed which output -----------------------------------------------
    // XY routing only ever needs these turns: east and west outputs take flits from the local
    // port and the opposite side; north and south from everything but themselves; local from
    // everyone. Links off the edge of the mesh don't exist. Building only these paths makes the
    // crossbar about half the size, and the turn rule part of the hardware (a header that
    // asked for a forbidden turn would never be granted; formal/router.sby proves none does)
    localparam logic [4:0] PORT_ON = {X > 0, Y < H-1, X < W-1, Y > 0, 1'b1};   // {W,S,E,N,L}
    localparam logic [4:0] TURN [5] = '{5'b11111,    // L <- everyone
                                        5'b11101,    // N <- L, E, S, W
                                        5'b10001,    // E <- L, W
                                        5'b10111,    // S <- L, N, E, W
                                        5'b00101};   // W <- L, E
    function automatic logic [4:0] allow(input logic [2:0] o);
        return PORT_ON[o] ? (TURN[o] & PORT_ON) : 5'b0;
    endfunction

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

    logic [4:0] push;
    assign push = in_valid & in_ready & PORT_ON;
    always_ff @(posedge clk)
        for (int i = 0; i < 5; i++)
            if (push[i]) buf_q[i][wp[i]] <= in_flit[i];

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)
            for (int i = 0; i < 5; i++) begin
                cnt[i] <= '0; rp[i] <= '0; wp[i] <= '0; mid[i] <= 1'b0;
            end
        else
            for (int i = 0; i < 5; i++) begin
                if (push[i]) wp[i] <= wp[i] + 1'b1;
                if (pop[i]) begin
                    rp[i]  <= rp[i] + 1'b1;
                    mid[i] <= !head[i][32];
                end
                cnt[i] <= cnt[i] + (AW+1)'(push[i]) - (AW+1)'(pop[i]);
            end

    // ---- route: which output each waiting header asks for -------------------------------
    logic [4:0] req [5];                 // req[o][i]: input i's header asks for output o
    always_comb begin
        for (int o = 0; o < 5; o++) req[o] = '0;
        for (int i = 0; i < 5; i++)
            if (hv[i] && !mid[i])
                req[xy_route(head[i][31:28], head[i][27:24], 4'(X), 4'(Y))][i] = 1'b1;
        for (int o = 0; o < 5; o++) req[o] = req[o] & allow(3'(o));
    end

    // ---- outputs: hold, arbitrate, cross ------------------------------------------------
    logic [4:0] locked;                  // output o belongs to input owner_oh[o] (one-hot)
    logic [4:0] owner_oh [5];
    logic [2:0] rr    [5];               // round robin: search starts at this input
    logic [2:0] win   [5];
    logic [4:0] win_oh [5];
    logic       any   [5];
    logic [4:0] sel_oh [5];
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
            win_oh[o]    = req[o] & (5'b1 << win[o]);
            sel_oh[o]    = (locked[o] ? owner_oh[o] : win_oh[o]) & allow(3'(o));
            out_valid[o] = |(sel_oh[o] & hv);
            out_flit[o]  = '0;
            for (int i = 0; i < 5; i++)
                if (sel_oh[o][i]) out_flit[o] = out_flit[o] | head[i];
            xfer[o]      = out_valid[o] && out_ready[o];
        end

    always_comb begin
        pop = '0;
        for (int o = 0; o < 5; o++)
            if (xfer[o]) pop = pop | sel_oh[o];
    end

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)
            for (int o = 0; o < 5; o++) begin
                locked[o] <= 1'b0; owner_oh[o] <= '0; rr[o] <= '0;
            end
        else
            for (int o = 0; o < 5; o++) begin
                if (!locked[o] && any[o]) begin
                    owner_oh[o] <= win_oh[o];
                    rr[o]       <= (win[o] == 3'd4) ? 3'd0 : win[o] + 3'd1;
                    // a one-flit packet that goes straight through never holds the output
                    locked[o]   <= !(xfer[o] && out_flit[o][32]);
                end else if (locked[o] && xfer[o] && out_flit[o][32])
                    locked[o] <= 1'b0;
            end
endmodule

// Formal harness for wg/rtl/wg_replay.sv (WireGuard's replay window), formal/... style.
//
// The window lives in flops as in wg_engine: each clock a counter arrives (any value) and, if
// wg_replay says it is fresh, the "tag" (a free input) decides whether it is accepted. One
// counter X, chosen freely and held for the whole run, is watched: seen says it was accepted.
//   p_never_twice   X is never accepted a second time, whatever came before
//   p_fresh_ok      X is accepted if it is fresh: above top, or in the window and not seen,
//                   and below REJECT_AFTER_MESSAGES
//   p_reject        nothing at or past REJECT_AFTER_MESSAGES is ever accepted
// k-induction (mode prove) makes these hold for runs of any length; the invariant below (the
// window's bit for X says exactly whether X was seen) is what makes the induction go through.
// (Inputs are free at every step. read_slang doesn't honour (* anyconst *), so X is an input
// held still by an assumption.)
module replay_formal #(parameter int WIN = 64) (
    input logic        clk,
    input logic [63:0] ctr,
    input logic        tag_ok,
    input logic [63:0] X
);
    localparam logic [63:0] REJECT = 64'hFFFF_FFFF_FFFF_DFFF;
    logic [63:0] x_q;
    logic        started = 1'b0;
    always_ff @(posedge clk) begin x_q <= X; started <= 1'b1; end
    always_comb if (started) assume (X == x_q);

    logic [63:0]    top = '0;
    logic [WIN-1:0] bits = '0;
    logic           any = 1'b0, seen = 1'b0;

    logic           ok;
    logic [63:0]    n_top;
    logic [WIN-1:0] n_bits;
    wg_replay #(.WIN(WIN)) dut (.ctr, .any, .top, .bits, .ok, .n_top, .n_bits);

    wire accept = ok && tag_ok;
    always_ff @(posedge clk) if (accept) begin
        top <= n_top; bits <= n_bits; any <= 1'b1;
        if (ctr == X) seen <= 1'b1;
    end

    wire [63:0] off   = top - X;
    wire        inwin = any && X <= top && off < 64'(WIN);

    always_comb begin
        // invariants
        if (!any) assert (!seen && bits == '0);
        if (any)  assert (bits[0]);                       // top itself was accepted
        if (seen) assert (any && X <= top);
        if (inwin) assert (bits[off[$clog2(WIN)-1:0]] == seen);
        // the properties
        if (seen && ctr == X) assert (!ok);                                     // p_never_twice
        if (!seen && ctr == X && X < REJECT && (!any || X > top || inwin)) assert (ok);   // p_fresh_ok
        if (ctr >= REJECT) assert (!ok);                                       // p_reject
    end

    // covers: X accepted out of order (below top, inside the window), and the window sliding
    logic slid = 1'b0;
    always_ff @(posedge clk) if (accept && any && ctr > top + 64'(WIN)) slid <= 1'b1;
    always_comb begin
        cover (seen && X < top && top - X == 64'(WIN - 1));
        cover (seen && slid);
    end
endmodule

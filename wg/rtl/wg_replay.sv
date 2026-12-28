// WireGuard's replay check for one receive counter against one keypair's window, combinational.
//
// The window (RFC 6479 style, as the WireGuard paper asks): `top` is the highest counter accepted
// so far and bit i of `bits` says top - i was accepted (bit 0 is top itself). A counter is fresh
// if it is above top, or within the WIN counters at or below top and not yet marked; and below
// REJECT_AFTER_MESSAGES (2^64 - 2^13 - 1), past which a keypair must never be used. wg_engine
// asks `ok` before it spends any time on the packet (pre-check), and writes back the updated
// window only after the packet's tag checked: a forged packet can't move the window.
//
// WIN is local policy: WireGuard's Linux and Go implementations keep 8,128 counters, which
// matters when packets are reordered across many CPUs. One sender on a LAN reorders little; the
// default 64 keeps the four keypairs' windows and the one shared shifter small.
// formal/replay.sby proves this function never accepts a counter twice and never refuses a
// fresh one inside the window.
module wg_replay #(
    parameter int WIN = 64
)(
    input  logic [63:0]    ctr,
    input  logic           any,      // the keypair has accepted a packet (top and bits mean something)
    input  logic [63:0]    top,
    input  logic [WIN-1:0] bits,
    output logic           ok,       // fresh: accept if the tag checks
    output logic [63:0]    n_top,    // the window after accepting ctr
    output logic [WIN-1:0] n_bits
);
    localparam logic [63:0] REJECT = 64'hFFFF_FFFF_FFFF_DFFF;   // 2^64 - 2^13 - 1

    logic [63:0] off, sh;
    logic        above;
    assign above = !any || ctr > top;
    assign off   = top - ctr;                 // how far below top (when not above)
    assign sh    = ctr - top;                 // how far above top (when above)

    always_comb begin
        ok = (ctr < REJECT) && (above || (off < 64'(WIN) && !bits[off[$clog2(WIN)-1:0]]));
        if (!any) begin
            n_top  = ctr;
            n_bits = WIN'(1);
        end else if (above) begin
            n_top  = ctr;
            n_bits = (sh < 64'(WIN)) ? ((bits << sh[$clog2(WIN)-1:0]) | WIN'(1)) : WIN'(1);
        end else begin
            n_top  = top;
            n_bits = bits | (WIN'(1) << off[$clog2(WIN)-1:0]);
        end
    end
endmodule

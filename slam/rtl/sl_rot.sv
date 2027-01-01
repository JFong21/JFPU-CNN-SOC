// The rotation unit (sl_model.rot): (ox, oy) = (bx + rnd(u C - v S), by + rnd(u S + v C)), C and S
// the cell-scaled cosine and sine of the angle a from the 4096-entry table (COS_T, a block RAM read
// twice a clock), rnd(p) = (p + 2^13) >>> 14. One a clock, LAT = 4 clocks later; tag rides along.
// The mapper uses it for everything: moving the pose by the odometry (u, v = the move in mm), and
// the end of every beam (u = range, v = 0) for every heading it tries.
module sl_rot #(parameter int TW = 24) (
    input  logic               clk,
    input  logic               in_v,
    input  logic signed [18:0] bx, by,       // Q8 cells
    input  logic signed [16:0] u, v,         // mm
    input  logic [15:0]        a,            // 1/65536 turn
    input  logic [TW-1:0]      in_tag,
    output logic               out_v,
    output logic signed [23:0] ox, oy,       // Q8 cells
    output logic [TW-1:0]      out_tag
);
`include "sl_tables.svh"
    localparam int LAT = 4;
    // stage 1: the table indices
    logic [11:0] ci, si;
    logic signed [18:0] bx1, by1, bx2, by2, bx3, by3;
    logic signed [16:0] u1, v1, u2, v2;
    always_ff @(posedge clk) begin
        automatic logic [16:0] ar = {1'b0, a} + 17'd8;
        ci <= ar[15:4];
        si <= ar[15:4] - 12'd1024;
        bx1 <= bx; by1 <= by; u1 <= u; v1 <= v;
    end
    // stage 2: the table (block RAM, registered read)
    logic signed [17:0] c2, s2;
    always_ff @(posedge clk) begin
        c2 <= COS_T[ci];
        s2 <= COS_T[si];
        bx2 <= bx1; by2 <= by1; u2 <= u1; v2 <= v1;
    end
    // stage 3: the four products
    logic signed [34:0] uc, vs, us, vc;
    always_ff @(posedge clk) begin
        uc <= u2 * c2; vs <= v2 * s2; us <= u2 * s2; vc <= v2 * c2;
        bx3 <= bx2; by3 <= by2;
    end
    // stage 4: sums, rounding, the base
    always_ff @(posedge clk) begin
        automatic logic signed [35:0] sx = 36'(uc) - 36'(vs) + 36'sd8192;
        automatic logic signed [35:0] sy = 36'(us) + 36'(vc) + 36'sd8192;
        ox <= 24'(bx3) + 24'(sx >>> 14);
        oy <= 24'(by3) + 24'(sy >>> 14);
    end
    // valid and tag
    logic [LAT-1:0]  vq;
    logic [TW-1:0]   tq [LAT];
    always_ff @(posedge clk) begin
        vq <= {vq[LAT-2:0], in_v};
        tq[0] <= in_tag;
        for (int i = 1; i < LAT; i++) tq[i] <= tq[i-1];
    end
    initial vq = '0;
    assign out_v = vq[LAT-1];
    assign out_tag = tq[LAT-1];
endmodule

// The adder tree: the sum of the 64 lanes' L2 products, six registered levels. tag rides along
// (the core's record of which sample / action the sum is for).
module rl_tree import rl_pkg::*; #(
    parameter int TW = 12
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic signed [33:0] p [NH],
    input  logic               v,
    input  logic [TW-1:0]      tag,
    output logic signed [39:0] sum,
    output logic               sv,
    output logic [TW-1:0]      stag
);
    logic signed [39:0] l1 [32];
    logic signed [39:0] l2 [16];
    logic signed [39:0] l3 [8];
    logic signed [39:0] l4 [4];
    logic signed [39:0] l5 [2];
    always_ff @(posedge clk) begin
        for (int i = 0; i < 32; i++) l1[i] <= 40'(p[2 * i]) + 40'(p[2 * i + 1]);
        for (int i = 0; i < 16; i++) l2[i] <= l1[2 * i] + l1[2 * i + 1];
        for (int i = 0; i < 8; i++)  l3[i] <= l2[2 * i] + l2[2 * i + 1];
        for (int i = 0; i < 4; i++)  l4[i] <= l3[2 * i] + l3[2 * i + 1];
        for (int i = 0; i < 2; i++)  l5[i] <= l4[2 * i] + l4[2 * i + 1];
        sum <= l5[0] + l5[1];
    end
    logic [TREE_LAT-1:0] vq;
    logic [TW-1:0]       tq [TREE_LAT];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            vq <= '0;
            for (int i = 0; i < TREE_LAT; i++) tq[i] <= '0;
        end else begin
            vq <= {vq[TREE_LAT-2:0], v};
            tq[0] <= tag;
            for (int i = 1; i < TREE_LAT; i++) tq[i] <= tq[i - 1];
        end
    end
    assign sv = vq[TREE_LAT-1];
    assign stag = tq[TREE_LAT-1];
endmodule

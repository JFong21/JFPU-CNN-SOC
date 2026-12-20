// Empty stand-ins for the datapath blocks inside accel_engine. Their outputs are left
// undriven, which formal treats as "any value, every cycle". The engine proof is about
// control (when the array is loaded, fed and drained, when buffers are written), and
// these blocks have proofs of their own (../pe_array, ../requant). Cutting them out
// takes 64 multipliers away from the solver.
module pe_array #(
    parameter int N = 8,
    parameter int M = N,
    localparam int LATENCY = (N - 1) + (M - 1) + 2
)(
    input  logic               clk,
    input  logic               load,
    input  logic signed [31:0] bias  [M],
    input  logic        [8*N-1:0] act,
    input  logic        [8*M-1:0] wt,
    output logic signed [31:0] acc [N][M]
);
endmodule

module pe_array_pipe #(
    parameter int N = 8,
    parameter int M = N
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               first,
    input  logic signed [31:0] bias  [M],
    input  logic        [8*N-1:0] act,
    input  logic        [8*M-1:0] wt,
    output logic signed [31:0] shadow [N][M]
);
endmodule

module requant (
    input  logic               clk,
    input  logic               in_valid,
    input  logic signed [31:0] acc,
    input  logic        [15:0] m,
    input  logic        [4:0]  s,
    input  logic               relu,
    output logic               out_valid,
    output logic signed [7:0]  y
);
endmodule

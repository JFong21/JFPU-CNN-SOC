// Top of the systolic array study: one GEMM engine, chosen by DF.
//   DF 0  os       output-stationary, tile by tile (the scheme of rtl/accel)
//   DF 1  os_pipe  output-stationary, tiles back to back
//   DF 2  ws       weight-stationary, double-buffered weights
// R x C is the array: R rows, C columns, both powers of two and at least 2.
// See docs/learn/16-systolic-tradeoffs.md.
//
// A dimension of 0 finishes at once (done the next cycle, nothing written). The memories
// are not range-checked: the operands and the result must fit A_BYTES, W_BYTES, O_WORDS
// in the engine's layout, or addresses wrap.
module sa_gemm #(
    parameter int DF      = 0,
    parameter int R       = 8,
    parameter int C       = 8,
    parameter int A_BYTES = 16384,
    parameter int W_BYTES = 16384,
    parameter int O_WORDS = 8192
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  logic [15:0] cfg_m,
    input  logic [11:0] cfg_k,
    input  logic [11:0] cfg_n,
    output logic        busy,
    output logic        done,
    input  logic        ld_we,
    input  logic        ld_sel,
    input  logic [19:0] ld_addr,
    input  logic [7:0]  ld_lane,
    input  logic [7:0]  ld_data,
    input  logic [19:0] rd_addr,
    input  logic [7:0]  rd_lane,
    output logic [31:0] rd_data
);
    if (R < 2 || C < 2 || (R & (R - 1)) != 0 || (C & (C - 1)) != 0) begin : g_bad_size
        $fatal(1, "sa_gemm: R and C must be powers of two, at least 2");
    end
    if (DF == 2) begin : g_ws
        gemm_ws #(.R(R), .C(C), .A_BYTES(A_BYTES), .W_BYTES(W_BYTES), .O_WORDS(O_WORDS)) u_eng (.*);
    end else begin : g_os
        gemm_os #(.R(R), .C(C), .PIPE(DF == 1), .A_BYTES(A_BYTES), .W_BYTES(W_BYTES),
                  .O_WORDS(O_WORDS)) u_eng (.*);
    end
endmodule

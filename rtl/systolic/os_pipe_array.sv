// Output-stationary systolic array that runs tiles back to back (rtl/systolic).
//
// Same dataflow as rtl/accel/pe_array: row i gets act lane i delayed i cycles, column j
// gets wt lane j delayed j cycles, a moves right, b moves down, and each PE keeps its
// own running sum. The difference is how a tile ends. pe_array resets every
// accumulator at once (LOAD), so the next tile has to wait until the last products
// have reached the far corner, and then until the results are read out.
//
// Here a FIRST flag travels with the first element of every tile, along the row, at
// exactly the speed of the data. When it reaches a PE, that PE copies its finished sum
// into a shadow register and starts the new sum from the new product, in the same
// cycle. So there is no gap between tiles: the shadow registers hold tile t while
// the accumulators already work on tile t+1, and the engine reads the shadows out.
//
// Timing (E = the cycle a tile's first element is on act/wt, and first is high):
//   PE(i,j) sees element k at E+k+i+j, adds its product one cycle later.
//   PE(i,j)'s shadow holds the finished previous tile from cycle E+i+j+2 until the
//   next tile's first flag arrives, E'+i+j+1 inclusive.
(* use_dsp = "yes" *)
module os_pipe_array #(
    parameter int N = 8,                  // rows
    parameter int M = N                   // columns
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               first,             // with element 0 of a tile
    input  logic        [8*N-1:0] act,
    input  logic        [8*M-1:0] wt,
    output logic signed [31:0] shadow [N][M]
);
    logic signed [7:0] a_skew [N];
    logic signed [7:0] b_skew [M];
    logic              f_skew [N];

    for (genvar d = 0; d < N; d++) begin : g_skew_a
        if (d == 0) begin : g_direct
            assign a_skew[0] = act[7:0];
            assign f_skew[0] = first;
        end else begin : g_delay
            logic signed [7:0] a_sr [d];
            logic [d-1:0]      f_sr;
            always_ff @(posedge clk) begin
                a_sr[0] <= act[8*d +: 8];
                for (int t = 1; t < d; t++) a_sr[t] <= a_sr[t-1];
            end
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) f_sr <= '0;
                else        f_sr <= d'({f_sr, first});
            end
            assign a_skew[d] = a_sr[d-1];
            assign f_skew[d] = f_sr[d-1];
        end
    end
    for (genvar d = 0; d < M; d++) begin : g_skew_b
        if (d == 0) begin : g_direct
            assign b_skew[0] = wt[7:0];
        end else begin : g_delay
            logic signed [7:0] b_sr [d];
            always_ff @(posedge clk) begin
                b_sr[0] <= wt[8*d +: 8];
                for (int t = 1; t < d; t++) b_sr[t] <= b_sr[t-1];
            end
            assign b_skew[d] = b_sr[d-1];
        end
    end

    logic signed [7:0] a_h [N][M+1];
    logic signed [7:0] b_v [N+1][M];
    logic              f_h [N][M+1];
    for (genvar i = 0; i < N; i++) begin : g_row
        assign a_h[i][0] = a_skew[i];
        assign f_h[i][0] = f_skew[i];
    end
    for (genvar j = 0; j < M; j++) begin : g_col
        assign b_v[0][j] = b_skew[j];
    end

    for (genvar i = 0; i < N; i++) begin : g_r
        for (genvar j = 0; j < M; j++) begin : g_c
            logic signed [15:0] prod;
            logic signed [31:0] acc;
            // every PE on one anti-diagonal holds the same f_d; without dont_touch Vivado
            // merges them into one register that drives many PEs (the 16x16 critical path)
            (* dont_touch = "true" *) logic f_d;
            always_ff @(posedge clk) begin
                a_h[i][j+1] <= a_h[i][j];
                b_v[i+1][j] <= b_v[i][j];
                prod        <= a_h[i][j] * b_v[i][j];
                if (f_d) begin
                    shadow[i][j] <= acc;
                    acc          <= 32'(prod);
                end else begin
                    acc          <= acc + 32'(prod);
                end
            end
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    f_h[i][j+1] <= 1'b0;
                    f_d         <= 1'b0;
                end else begin
                    f_h[i][j+1] <= f_h[i][j];
                    f_d         <= f_h[i][j];
                end
            end
        end
    end
endmodule

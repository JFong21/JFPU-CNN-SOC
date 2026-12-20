// Pipelined output-stationary array for the detector build (accel_engine PIPE=1).
//
// The dataflow is pe_array's: row i = act lane i delayed i cycles, column j = wt lane j
// delayed j cycles, a moves right, b moves down, every PE keeps its own int32 sum.
// The difference is how a tile ends, borrowed from rtl/systolic/os_pipe_array.sv
// (guide 16): instead of one LOAD that resets every PE at once (so the array must be
// empty first), a FIRST flag rides along with element 0 of every tile, at exactly the
// speed of the data. When it reaches PE(i,j), in the same cycle, that PE
//   - copies its finished sum (the previous tile) into its shadow register, and
//   - starts the new sum at bias[j] + the new product.
// So tiles follow each other with no gap: the shadows hold tile t while the
// accumulators already work on tile t+1, and the engine reads the shadows out.
//
//   acc    <= (f_d ? bias[j] : acc) + prod        a DSP48 MAC: the Z mux picks C or P
//   shadow <= acc                  when f_d
//
// Timing (E = the cycle element 0 of a tile and FIRST are on act/wt/first):
//   PE(i,j) sees element k at E+k+i+j and adds its product one cycle later.
//   bias[j] is read by PE(i,j) at E+i+j+1, so it must hold from E+j+1 to E+N+j.
//   PE(i,j)'s shadow holds the finished previous tile from E+i+j+2 until the next
//   tile's FIRST arrives, E'+i+j+1 inclusive. With E' - E >= N, column f can be read
//   from every row at once anywhere in E+N+1+f .. E'+f+1.
// Feed zeros when there is no data. A FIRST with zero data (a "push") closes a tile
// without starting a real one.
(* use_dsp = "yes" *)
module pe_array_pipe #(
    parameter int N = 8,                  // rows
    parameter int M = N                   // columns
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               first,             // with element 0 of a tile
    input  logic signed [31:0] bias  [M],
    input  logic        [8*N-1:0] act,            // byte i -> row i
    input  logic        [8*M-1:0] wt,             // byte j -> column j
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
    for (genvar d = 0; d < M; d++) begin : g_skew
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

    logic signed [7:0] a_h [N][M+1];    // a_h[i][j] is the input to PE(i,j)
    logic signed [7:0] b_v [N+1][M];    // b_v[i][j] likewise
    logic              f_h [N][M+1];    // the FIRST flag, travelling with a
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
            // merges them into one register that drives many PEs (guide 16.5)
            (* dont_touch = "true" *) logic f_d;
            always_ff @(posedge clk) begin
                a_h[i][j+1] <= a_h[i][j];
                b_v[i+1][j] <= b_v[i][j];
                prod        <= a_h[i][j] * b_v[i][j];
                acc         <= (f_d ? bias[j] : acc) + 32'(prod);
                if (f_d) shadow[i][j] <= acc;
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

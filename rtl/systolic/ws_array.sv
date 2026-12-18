// Weight-stationary systolic array (rtl/systolic), the dataflow of Google's TPU v1.
//
// Every PE holds one weight. Row i is reduction index k = kt*N + i, column j is output
// channel n = nt*M + j, so the array holds an N x M slice of the weight matrix.
// Activations enter on the left, one output position m per cycle (row i delayed i
// cycles) and move right. Partial sums move down: PE(i,j) adds a*w to the sum coming
// from above, so the bottom of column j produces sum over i of A[m][kt*N+i]*W[..][j].
// That is only part of the dot product when K > N; the engine adds the parts up in
// its output memory.
//
// Each PE has two weight registers. The engine writes the next tile's weights into
// the shadow ones, one row per cycle (w_we selects the row, w_data is the row), while
// the array still computes with the active ones. A SWAP flag travels with the tile's
// first activation, so each PE switches to the new weights exactly when the new
// tile's data reaches it, and tiles run back to back.
//
// Timing (E = the cycle a tile's element m=0 is on act, swap high):
//   PE(i,j) sees element m at E+m+i+j.
//   out[j] for element m is valid at E+m+N+M-1 for every j (the bottom deskew lines
//   line the columns up).
//   Row i's shadow weights may be written (w_we high) in any cycle from E+i+M-1 (the
//   cycle the last PE of the row swaps; the write lands after it) to E'+i-1 (just
//   before the next tile's swap reaches the row).
module ws_array #(
    parameter int N = 8,                  // rows    (reduction)
    parameter int M = N                   // columns (output channels)
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               swap,              // with element 0 of a tile
    input  logic        [8*N-1:0] act,
    input  logic        [N-1:0]   w_we,           // one-hot row select
    input  logic        [8*M-1:0] w_data,
    output logic signed [31:0] out [M]
);
    logic signed [7:0] a_skew [N];
    logic              s_skew [N];
    for (genvar d = 0; d < N; d++) begin : g_skew_a
        if (d == 0) begin : g_direct
            assign a_skew[0] = act[7:0];
            assign s_skew[0] = swap;
        end else begin : g_delay
            logic signed [7:0] a_sr [d];
            logic [d-1:0]      s_sr;
            always_ff @(posedge clk) begin
                a_sr[0] <= act[8*d +: 8];
                for (int t = 1; t < d; t++) a_sr[t] <= a_sr[t-1];
            end
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) s_sr <= '0;
                else        s_sr <= d'({s_sr, swap});
            end
            assign a_skew[d] = a_sr[d-1];
            assign s_skew[d] = s_sr[d-1];
        end
    end

    logic signed [7:0]  a_h [N][M+1];
    logic               s_h [N][M+1];
    logic signed [31:0] p_v [N+1][M];      // p_v[i][j] is the partial sum into PE(i,j)
    for (genvar i = 0; i < N; i++) begin : g_row
        assign a_h[i][0] = a_skew[i];
        assign s_h[i][0] = s_skew[i];
    end
    for (genvar j = 0; j < M; j++) begin : g_col
        assign p_v[0][j] = '0;
    end

    for (genvar i = 0; i < N; i++) begin : g_r
        for (genvar j = 0; j < M; j++) begin : g_c
            logic signed [7:0] w_sh, w_act, w_use;
            assign w_use = s_h[i][j] ? w_sh : w_act;
            always_ff @(posedge clk) begin
                if (w_we[i]) w_sh <= w_data[8*j +: 8];
                w_act       <= w_use;
                a_h[i][j+1] <= a_h[i][j];
                p_v[i+1][j] <= p_v[i][j] + 32'(a_h[i][j] * w_use);
            end
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) s_h[i][j+1] <= 1'b0;
                else        s_h[i][j+1] <= s_h[i][j];
            end
        end
    end

    // deskew: column j comes out j cycles after column 0, so delay it M-1-j more
    for (genvar j = 0; j < M; j++) begin : g_out
        if (j == M - 1) begin : g_direct
            assign out[j] = p_v[N][j];
        end else begin : g_delay
            logic signed [31:0] d_sr [M-1-j];
            always_ff @(posedge clk) begin
                d_sr[0] <= p_v[N][j];
                for (int t = 1; t < M - 1 - j; t++) d_sr[t] <= d_sr[t-1];
            end
            assign out[j] = d_sr[M-2-j];
        end
    end
endmodule

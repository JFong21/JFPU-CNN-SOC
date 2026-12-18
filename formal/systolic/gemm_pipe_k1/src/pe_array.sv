// 8x8 output-stationary systolic array with its edge skew (spec 6.4).
//   row i    = output position, fed act byte i, delayed i cycles
//   column j = kernel,          fed weight byte j, delayed j cycles
// PE(i,j) sees act_i[k] and wt_j[k] together at feed time k + i + j, so after the
// last feed it takes 2*(N-1) cycles for the wavefront to reach PE(N-1,N-1), plus
// the PE's own two registers (product, accumulate). That total is LATENCY: an
// input presented in cycle t has been accumulated everywhere by cycle t+LATENCY.
// Feed zeros when there is no data; zeros pass through harmlessly.
module pe_array #(
    parameter int N = 8,                  // rows
    parameter int M = N,                  // columns
    localparam int LATENCY = (N - 1) + (M - 1) + 2
)(
    input  logic               clk,
    input  logic               load,              // acc[i][j] <= bias[j], all PEs
    input  logic signed [31:0] bias  [M],
    input  logic        [8*N-1:0] act,            // byte i -> row i
    input  logic        [8*M-1:0] wt,             // byte j -> column j
    output logic signed [31:0] acc [N][M]
);
    // triangular skew registers: lane d is delayed d cycles
    logic signed [7:0] a_skew [N];
    logic signed [7:0] b_skew [M];

    for (genvar d = 0; d < N; d++) begin : g_skew_a
        if (d == 0) begin : g_direct
            assign a_skew[0] = act[7:0];
        end else begin : g_delay
            logic signed [7:0] a_sr [d];
            always_ff @(posedge clk) begin
                a_sr[0] <= act[8*d +: 8];
                for (int t = 1; t < d; t++) a_sr[t] <= a_sr[t-1];
            end
            assign a_skew[d] = a_sr[d-1];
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

    for (genvar i = 0; i < N; i++) begin : g_row
        assign a_h[i][0] = a_skew[i];
    end
    for (genvar j = 0; j < M; j++) begin : g_col
        assign b_v[0][j] = b_skew[j];
    end

    for (genvar i = 0; i < N; i++) begin : g_r
        for (genvar j = 0; j < M; j++) begin : g_c
            pe u_pe (
                .clk   (clk),
                .load  (load),
                .bias  (bias[j]),
                .a_in  (a_h[i][j]),
                .b_in  (b_v[i][j]),
                .a_out (a_h[i][j+1]),
                .b_out (b_v[i+1][j]),
                .acc   (acc[i][j])
            );
        end
    end
endmodule

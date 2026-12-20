// Formal harness for pe_array_pipe (the detector's pipelined array, accel_engine PIPE=1).
//
// Same idea as pe_array_formal.sv: the solver drives act, wt, first and bias freely, the
// harness keeps a history of what was fed, and every register in the array has to agree
// with that history, every cycle, for runs of any length.
//
// The model, from the pe_array_pipe header comment:
//   hist_a[i][k], hist_w[j][k], hist_f[k]   what was fed on each lane / on FIRST, k+1 cycles ago
//   FIRST reaches PE(i,j) together with the byte it came with, i+j cycles after it went in,
//   and PE(i,j) acts on it one cycle later (f_d), when that byte's product is ready:
//     Rlag   <= (f_d ? bias[j] : Rlag) + product        the running sum of the current tile
//     Slag   <= f_d ? Rlag : Slag                         the finished previous tile
//
// Properties:
//   p_pipe     every data and FIRST register in the array (edge skew lines, each PE's a/b/
//              FIRST outputs and its f_d) holds exactly what the history says
//   p_prod     each PE's product register is last cycle's a_in * b_in
//   p_acc      acc == Rlag in every PE
//   p_shadow   shadow == Slag in every PE
// Together: the shadow of PE(i,j) holds bias[j] + sum of act_i * wt_j over the elements fed
// from one FIRST up to (not including) the next, from E+i+j+2 until the FIRST after that
// reaches it. That window is what accel_engine's p_drain_window checks the drain against.
//
// MATMUL (bmc_pipe_matmul) adds p_matmul: the far corner's shadow against an untimed model
// of tiles (no skew, no latency), bounded, bytes -2..2, bias held constant.
module pe_array_pipe_formal #(
    parameter int N = 2,
    parameter int M = 3
)(
    input logic        clk,
    input logic        rst_n,
    input logic        first_in,
    input logic [31:0] bias_flat [M],
    input logic [8*N-1:0] act,
    input logic [8*M-1:0] wt
);
    localparam int D = N + M - 2;                    // largest skew, PE(N-1, M-1)

    logic signed [31:0] bias [M];
    for (genvar j = 0; j < M; j++) begin : g_b
        assign bias[j] = bias_flat[j];
    end
    logic signed [31:0] shadow [N][M];

    // the FIRST flags have a reset, the data path has none: hold reset low in cycle 0
    // (so the flag registers are known) and never again, and feed no FIRST in it
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) assume(rst_n == !init);
    logic first;
    assign first = first_in && !init;

    pe_array_pipe #(.N(N), .M(M)) dut (
        .clk(clk), .rst_n(rst_n), .first(first), .bias(bias), .act(act), .wt(wt), .shadow(shadow)
    );

    // ---- the feed history --------------------------------------------------------------
    logic signed [7:0] hist_a [N][D+1];
    logic signed [7:0] hist_w [M][D+1];
    logic              hist_f [D+2];
    always @(posedge clk) begin
        for (int i = 0; i < N; i++) begin
            hist_a[i][0] <= act[8*i +: 8];
            for (int k = 1; k <= D; k++) hist_a[i][k] <= hist_a[i][k-1];
        end
        for (int j = 0; j < M; j++) begin
            hist_w[j][0] <= wt[8*j +: 8];
            for (int k = 1; k <= D; k++) hist_w[j][k] <= hist_w[j][k-1];
        end
        hist_f[0] <= first;
        for (int k = 1; k <= D + 1; k++) hist_f[k] <= hist_f[k-1];
    end

    function automatic logic signed [7:0] exp_a(input int i, input int j);
        return (i + j == 0) ? act[7:0] : hist_a[i][i+j-1];
    endfunction
    function automatic logic signed [7:0] exp_w(input int i, input int j);
        return (i + j == 0) ? wt[7:0] : hist_w[j][i+j-1];
    endfunction
    function automatic logic exp_f(input int i, input int j);
        return (i + j == 0) ? first : hist_f[i+j-1];
    endfunction

    logic pipe_ok;
    always @(*) begin
        pipe_ok = 1'b1;
        for (int i = 0; i < N; i++)
            for (int j = 0; j <= M; j++) begin
                if (dut.a_h[i][j] != exp_a(i, j)) pipe_ok = 1'b0;
                if (dut.f_h[i][j] != exp_f(i, j)) pipe_ok = 1'b0;
            end
        for (int i = 0; i <= N; i++)
            for (int j = 0; j < M; j++)
                if (dut.b_v[i][j] != exp_w(i, j)) pipe_ok = 1'b0;
    end
    logic sr_ok_a [N];
    logic sr_ok_w [M];
    assign sr_ok_a[0] = 1'b1;
    assign sr_ok_w[0] = 1'b1;
    for (genvar d = 1; d < N; d++) begin : g_sra
        always @(*) begin
            sr_ok_a[d] = 1'b1;
            for (int t = 0; t < d; t++) begin
                if (dut.g_skew_a[d].g_delay.a_sr[t] != hist_a[d][t]) sr_ok_a[d] = 1'b0;
                if (dut.g_skew_a[d].g_delay.f_sr[t] != hist_f[t])    sr_ok_a[d] = 1'b0;
            end
        end
    end
    for (genvar d = 1; d < M; d++) begin : g_srw
        always @(*) begin
            sr_ok_w[d] = 1'b1;
            for (int t = 0; t < d; t++)
                if (dut.g_skew[d].g_delay.b_sr[t] != hist_w[d][t]) sr_ok_w[d] = 1'b0;
        end
    end
    logic all_ok;
    always @(*) begin
        all_ok = pipe_ok;
        for (int d = 0; d < N; d++) if (!sr_ok_a[d]) all_ok = 1'b0;
        for (int d = 0; d < M; d++) if (!sr_ok_w[d]) all_ok = 1'b0;
    end

    // ---- the arithmetic (see pe_array_formal.sv for why ref_prod multiplies the DUT's wires)
    logic signed [15:0] ref_prod [N][M];
    logic signed [31:0] Rlag [N][M];
    logic signed [31:0] Slag [N][M];
    for (genvar i = 0; i < N; i++) begin : g_mi
        for (genvar j = 0; j < M; j++) begin : g_mj
            logic fd;
            assign fd = dut.g_r[i].g_c[j].f_d;
            always @(posedge clk) begin
                ref_prod[i][j] <= dut.a_h[i][j] * dut.b_v[i][j];
                Rlag[i][j]     <= (fd ? bias[j] : Rlag[i][j]) + 32'(ref_prod[i][j]);
                if (fd) Slag[i][j] <= Rlag[i][j];
            end
        end
    end

    // cycle 0: the history and the model are whatever the array holds; from then on, proved
    always @(*) begin
        if (init) assume(all_ok);
        else      p_pipe: assert(all_ok);
    end
    for (genvar i = 0; i < N; i++) begin : g_ci
        for (genvar j = 0; j < M; j++) begin : g_cj
            always @(*) begin
                if (init) begin
                    assume(dut.g_r[i].g_c[j].prod == ref_prod[i][j]);
                    assume(dut.g_r[i].g_c[j].acc == Rlag[i][j]);
                    assume(shadow[i][j] == Slag[i][j]);
                    assume(dut.g_r[i].g_c[j].f_d == hist_f[i+j]);
                end else begin
                    p_prod:   assert(dut.g_r[i].g_c[j].prod == ref_prod[i][j]);
                    p_acc:    assert(dut.g_r[i].g_c[j].acc == Rlag[i][j]);
                    p_shadow: assert(shadow[i][j] == Slag[i][j]);
                    p_fd:     assert(dut.g_r[i].g_c[j].f_d == hist_f[i+j]);
                end
            end
        end
    end

    // two tiles back to back, the far corner's shadow holding a nonzero result
    logic [1:0] n_first = 0;
    always @(posedge clk) if (first && n_first != 2'd3) n_first <= n_first + 1'b1;
    always @(*) c_shadow: cover(n_first >= 2'd2 && dut.g_r[N-1].g_c[M-1].f_d == 1'b0 &&
                                shadow[N-1][M-1] != bias[M-1] && shadow[N-1][M-1] != 0);

`ifdef MATMUL
    // Untimed tiles: R is the sum of the current tile as fed (no skew, no latency), S the
    // previous tile's, both switched the cycle FIRST is fed. Once no FIRST has been fed for
    // D+2 cycles, the corner PE has caught up: its shadow is S.
    function automatic logic signed [31:0] mul(input logic signed [7:0] a, input logic signed [7:0] b);
        logic signed [15:0] p;
        p = a * b;
        return 32'(p);
    endfunction
    logic signed [31:0] R, S;
    logic seen2 = 1'b0;                              // two FIRSTs fed: S is a whole tile
    logic seen1 = 1'b0;
    always @(posedge clk) begin
        if (first) begin
            S <= R;
            R <= bias[M-1] + mul(act[8*(N-1) +: 8], wt[8*(M-1) +: 8]);
            seen1 <= 1'b1;
            seen2 <= seen1;
        end else begin
            R <= R + mul(act[8*(N-1) +: 8], wt[8*(M-1) +: 8]);
        end
    end
    logic settled;
    always @(*) begin
        settled = !first;
        for (int k = 0; k <= D + 1; k++) if (hist_f[k]) settled = 1'b0;
    end
    always @(*) if (seen2 && settled) p_matmul: assert(shadow[N-1][M-1] == S);
    always @(*) begin
        for (int i = 0; i < N; i++) assume($signed(act[8*i +: 8]) >= -2 && $signed(act[8*i +: 8]) <= 2);
        for (int j = 0; j < M; j++) assume($signed(wt[8*j +: 8]) >= -2 && $signed(wt[8*j +: 8]) <= 2);
    end
    logic [31:0] bias_q [M];
    always @(posedge clk) bias_q <= bias_flat;
    always @(*) if (!init) for (int j = 0; j < M; j++) assume(bias_flat[j] == bias_q[j]);
`endif
endmodule

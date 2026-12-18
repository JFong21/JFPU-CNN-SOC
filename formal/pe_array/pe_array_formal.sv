// Formal harness for pe_array: proves the systolic array computes a matrix multiply.
//
// The solver drives act, wt, load and bias with any values it likes, every cycle.
// The harness keeps its own simple model of what the answer should be, and the
// solver proves the array agrees with it in every reachable state, for runs of any
// length, not just on the tests someone thought of.
//
// The model, written from the pe_array header comment rather than from its RTL:
//
//   hist_a[i][k], hist_w[j][k]   the bytes fed on act lane i / wt lane j, k+1 cycles ago
//
//   Rlag = bias[j] + sum over feeds since the last load of act_i * wt_j, where a feed
//          counts once it has had time to reach PE(i,j): i+j cycles of skew and travel,
//          plus the product register.
//
// Properties:
//   p_pipe     every pipeline register in the array (the edge skew lines, and each PE's
//              a/b outputs) holds exactly the byte the spec says: the byte fed on its
//              lane i+j cycles before PE(i,j) uses it. This is the dataflow of the array.
//   p_prod     each PE's product register is last cycle's a_in * b_in
//   p_timing   acc[i][j] == bias[j] + the sum of those products since the load, every PE,
//              every cycle after a load
// Together: acc[i][j] = bias[j] + sum over feeds k of act_i[k] * wt_j[k], with each feed
// landing i+j+2 cycles after it went in. Once the last i+j+1 feeds were zero (nothing in
// flight) it is the complete dot product, which is what the engine drains.
//
// The one thing the array needs from its user, assumed here and proved of accel_engine
// in ../accel_engine: in the N+M-2 cycles before a load, every byte fed is zero, so no
// product from the previous tile is still travelling when acc resets.
//
// Why there is no warm-up: flops start at any value in formal, the array's included.
// Rather than wait D cycles for the harness history to fill, the harness *assumes* in
// cycle 0 that its history is whatever the array holds (as if those bytes were fed before
// we started watching), then *asserts* it stays that way. With every pipeline register
// tied to the model like this, k-induction only has to look one or two cycles deep.
//
// MATMUL (bmc_matmul task) adds p_matmul, the corner PE against a plain untimed matmul.

module pe_array_formal #(
    parameter int N = 2,
    parameter int M = 3
)(
    input logic        clk,
    input logic        load,
    input logic [31:0] bias_flat [M],
    input logic [8*N-1:0] act,
    input logic [8*M-1:0] wt
);
    localparam int D = N + M - 2;                    // largest skew, PE(N-1, M-1)

    logic signed [31:0] bias [M];
    for (genvar j = 0; j < M; j++) begin : g_b
        assign bias[j] = bias_flat[j];
    end
    logic signed [31:0] acc [N][M];

    pe_array #(.N(N), .M(M)) dut (
        .clk(clk), .load(load), .bias(bias), .act(act), .wt(wt), .acc(acc)
    );

    logic first = 1'b1;                              // cycle 0 only
    always @(posedge clk) first <= 1'b0;

    // ---- the feed history --------------------------------------------------------------
    logic signed [7:0] hist_a [N][D+1];
    logic signed [7:0] hist_w [M][D+1];
    always @(posedge clk) begin
        for (int i = 0; i < N; i++) begin
            hist_a[i][0] <= act[8*i +: 8];
            for (int k = 1; k <= D; k++) hist_a[i][k] <= hist_a[i][k-1];
        end
        for (int j = 0; j < M; j++) begin
            hist_w[j][0] <= wt[8*j +: 8];
            for (int k = 1; k <= D; k++) hist_w[j][k] <= hist_w[j][k-1];
        end
    end

    // the byte the spec says is at a_h[i][j] (input to PE(i,j), or a_out of PE(i,j-1)):
    // lane i's byte fed i+j cycles ago. j = 0 is the edge skew register's output.
    function automatic logic signed [7:0] exp_a(input int i, input int j);
        return (i + j == 0) ? act[7:0] : hist_a[i][i+j-1];
    endfunction
    function automatic logic signed [7:0] exp_w(input int i, input int j);
        return (i + j == 0) ? wt[7:0] : hist_w[j][i+j-1];
    endfunction

    // every register in the array's dataflow agrees with the history
    logic skew_ok;
    always @(*) begin
        skew_ok = 1'b1;
        for (int i = 0; i < N; i++)
            for (int j = 0; j <= M; j++)
                if (dut.a_h[i][j] != exp_a(i, j)) skew_ok = 1'b0;
        for (int i = 0; i <= N; i++)
            for (int j = 0; j < M; j++)
                if (dut.b_v[i][j] != exp_w(i, j)) skew_ok = 1'b0;
    end
    // ...and so do the stages inside each edge skew line (lane d has d of them)
    logic sr_ok_a [N];
    logic sr_ok_w [M];
    assign sr_ok_a[0] = 1'b1;
    assign sr_ok_w[0] = 1'b1;
    for (genvar d = 1; d < N; d++) begin : g_sra
        always @(*) begin
            sr_ok_a[d] = 1'b1;
            for (int t = 0; t < d; t++)
                if (dut.g_skew_a[d].g_delay.a_sr[t] != hist_a[d][t]) sr_ok_a[d] = 1'b0;
        end
    end
    for (genvar d = 1; d < M; d++) begin : g_srw
        always @(*) begin
            sr_ok_w[d] = 1'b1;
            for (int t = 0; t < d; t++)
                if (dut.g_skew[d].g_delay.b_sr[t] != hist_w[d][t]) sr_ok_w[d] = 1'b0;
        end
    end
    logic pipe_ok;
    always @(*) begin
        pipe_ok = skew_ok;
        for (int d = 0; d < N; d++) if (!sr_ok_a[d]) pipe_ok = 1'b0;
        for (int d = 0; d < M; d++) if (!sr_ok_w[d]) pipe_ok = 1'b0;
    end

    // ---- the arithmetic -----------------------------------------------------------------
    // ref_prod is the product of the two bytes on each PE's a/b inputs, registered, i.e.
    // last cycle's a_in * b_in. It multiplies the very same wires the PE does, so yosys
    // merges the two multipliers into one and the solver never compares multipliers.
    // That is deliberate: a SAT solver can take hours to prove two multipliers equal,
    // even 8-bit ones. p_pipe already proves those wires carry the right bytes, so
    // "acc == bias + sum of ref_prod" plus p_pipe is the whole theorem.
    logic signed [15:0] ref_prod [N][M];
    logic signed [31:0] Rlag [N][M];
    logic               seen_load = 1'b0;
    always @(posedge clk) begin
        if (load) seen_load <= 1'b1;
        for (int i = 0; i < N; i++)
            for (int j = 0; j < M; j++) begin
                ref_prod[i][j] <= dut.a_h[i][j] * dut.b_v[i][j];
                Rlag[i][j]     <= load ? bias[j] : Rlag[i][j] + 32'(ref_prod[i][j]);
            end
    end

    // ---- the drain contract (the array's one requirement) ------------------------------
    logic drained;
    always @(*) begin
        drained = 1'b1;                              // this cycle's own feed is part of the tile
        for (int k = 0; k < D; k++) begin
            for (int i = 0; i < N; i++) if (hist_a[i][k] != 0) drained = 1'b0;
            for (int j = 0; j < M; j++) if (hist_w[j][k] != 0) drained = 1'b0;
        end
    end
    always @(*) if (load) assume(drained);

    // a PE has nothing in flight once the last i+j+1 feeds on its lanes were zero
    function automatic logic quiet(input int i, input int j);
        for (int k = 0; k <= i + j; k++)
            if (hist_a[i][k] != 0 || hist_w[j][k] != 0) return 1'b0;
        return 1'b1;
    endfunction

    always @(*) begin
        if (first) assume(pipe_ok);                  // history = what the array holds
        else       p_pipe: assert(pipe_ok);
    end
    for (genvar i = 0; i < N; i++) begin : g_ci
        for (genvar j = 0; j < M; j++) begin : g_cj
            always @(*) begin
                if (first) assume(dut.g_r[i].g_c[j].u_pe.prod == ref_prod[i][j]);
                else       p_prod: assert(dut.g_r[i].g_c[j].u_pe.prod == ref_prod[i][j]);
                if (seen_load) p_timing: assert(acc[i][j] == Rlag[i][j]);
            end
        end
    end

    // a real run worth looking at: the far corner PE ends a tile with a nonzero dot product
    always @(*) c_result: cover(seen_load && quiet(N-1, M-1) && acc[N-1][M-1] != bias[M-1]);

`ifdef MATMUL
    // The readable result, against the plain matmul with no timing in it at all:
    //   load: R <= bias + a*w     else: R <= R + a*w     (this cycle's bytes, unskewed)
    // Once the last d+1 feeds were zero nothing is in flight, so acc must equal R.
    // Comparing two differently-ordered sums of full 8-bit products is hard for a SAT
    // solver (it has to rediscover that addition commutes, bit by bit), so this one is a
    // bounded check (BMC) with bytes limited to -2..2: enough to catch a feed landing in
    // the wrong cycle or the wrong PE, which is what it is for. p_timing above is the proof.
    // only the far corner PE, the one with the longest path
    function automatic logic signed [31:0] mul(input logic signed [7:0] a, input logic signed [7:0] b);
        logic signed [15:0] p;
        p = a * b;
        return 32'(p);
    endfunction
    logic signed [31:0] R;
    always @(posedge clk) R <= (load ? bias[M-1] : R) + mul(act[8*(N-1) +: 8], wt[8*(M-1) +: 8]);
    always @(*) if (seen_load && quiet(N-1, M-1)) p_matmul: assert(acc[N-1][M-1] == R);
    always @(*) begin
        for (int i = 0; i < N; i++) assume($signed(act[8*i +: 8]) >= -2 && $signed(act[8*i +: 8]) <= 2);
        for (int j = 0; j < M; j++) assume($signed(wt[8*j +: 8]) >= -2 && $signed(wt[8*j +: 8]) <= 2);
    end
`endif
endmodule

// Formal harness for the systolic study engines (rtl/systolic/sa_gemm), end to end.
//
// The harness is a test bench whose data the solver picks. It:
//   1. resets the engine,
//   2. writes every word of A and W through the load port, in the engine's layout (the
//      headers of gemm_os.sv and gemm_ws.sv), with bytes the solver chooses, and keeps
//      its own copy of the matrices,
//   3. starts one M x K x N GEMM and checks that done comes exactly when the cycle
//      formula says (study/systolic/sweep.py model(), the guide's table),
//   4. reads back one output entry, OUT[sel_m][sel_n], where sel_m and sel_n are also
//      the solver's choice, and checks it equals sum over k of A[sel_m][k]*W[k][sel_n].
// Since the solver may pick any data and any entry, a pass means every entry is right
// for every input, for this shape, within the bounded depth (which covers the whole run).
//
// Data bytes are limited to -2..2. Asking a solver to prove that the engine's multiplier
// and the harness's multiplier agree on all 8-bit values is very slow (formal/README:
// "never prove two different multipliers equal"), and the dataflow bugs this is after
// (a wrong skew, a tile boundary off by one, a weight swapped in a cycle early, a
// partial sum added twice) show up with small numbers just as well. The full 8-bit
// range is covered by the simulation sweep.
module gemm_formal #(
    parameter int DF = 0,
    parameter int R  = 2,
    parameter int C  = 2,
    parameter int M  = 3,
    parameter int K  = 3,
    parameter int N  = 3
)(
    input logic              clk,
    input logic signed [7:0] d            // the next byte to load
);
    function automatic int cdiv(int a, int b);
        return (a + b - 1) / b;
    endfunction
    localparam int MT = cdiv(M, R), NT = cdiv(N, C), KT = cdiv(K, R);
    localparam int A_WORDS = (DF == 2) ? M * KT : MT * K;
    localparam int W_WORDS = (DF == 2) ? NT * KT * R : NT * K;
    localparam int LA = A_WORDS * R;
    localparam int LW = W_WORDS * C;
    localparam int CYC = (DF == 0) ? MT * NT * (K + R + 2 * C + 2) + 3
                       : (DF == 1) ? MT * NT * ((K > R ? (K > C ? K : C) : (R > C ? R : C))) + R + C + 6
                       :             KT * NT * ((M > R ? (M > C ? M : C) : (R > C ? R : C))) + 2 * R + C + 8;
    // small memories: exactly what this shape needs, rounded up to a power of two
    localparam int A_BYTES = (1 << $clog2(LA + 1));
    localparam int W_BYTES = (1 << $clog2(LW + 1));
    localparam int O_WORDS = (DF == 2) ? (1 << $clog2(NT * M * C + 1)) : (1 << $clog2(NT * C * MT * R + 1));

    logic        rst_n, start, ld_we, ld_sel, busy, done;
    logic [19:0] ld_addr, rd_addr;
    logic [7:0]  ld_lane, rd_lane, ld_data;
    logic [31:0] rd_data;
    sa_gemm #(.DF(DF), .R(R), .C(C), .A_BYTES(A_BYTES), .W_BYTES(W_BYTES), .O_WORDS(O_WORDS)) dut (
        .clk, .rst_n, .start, .cfg_m(16'(M)), .cfg_k(12'(K)), .cfg_n(12'(N)), .busy, .done,
        .ld_we, .ld_sel, .ld_addr, .ld_lane, .ld_data, .rd_addr, .rd_lane, .rd_data);

    // ---- the sequence --------------------------------------------------------------------
    localparam int T_LOAD  = 2;                        // two cycles of reset first
    localparam int T_START = T_LOAD + LA + LW;
    localparam int T_DONE  = T_START + 1 + CYC;       // CYC counts from the cycle after start
    localparam int T_RD    = T_DONE + 2;
    logic [15:0] t = '0;
    always @(posedge clk) if (t != 16'hFFFF) t <= t + 16'd1;

    assign rst_n = t >= 16'(T_LOAD);
    assign start = t == 16'(T_START);

    // ---- load: step s is word s / LANES, lane s % LANES of A, then of W ---------------
    int s, word, lane, m, k, n, kt, nt, mt, ti;
    logic valid;
    always @(*) begin
        s = int'(t) - T_LOAD;
        valid = 1'b0; m = 0; k = 0; n = 0;
        word = 0; lane = 0; kt = 0; nt = 0; mt = 0; ti = 0;
        ld_we = 1'b0; ld_sel = 1'b0;
        if (s >= 0 && s < LA) begin
            ld_we = 1'b1; ld_sel = 1'b0;
            word = s / R; lane = s % R;
            if (DF == 2) begin m = word / KT; kt = word % KT; k = kt * R + lane; end
            else         begin mt = word / K; k = word % K;   m = mt * R + lane; end
            valid = m < M && k < K;
        end else if (s >= LA && s < LA + LW) begin
            ld_we = 1'b1; ld_sel = 1'b1;
            word = (s - LA) / C; lane = (s - LA) % C;
            if (DF == 2) begin
                ti = word / R; nt = ti / KT; kt = ti % KT; k = kt * R + word % R;
            end else begin
                nt = word / K; k = word % K;
            end
            n = nt * C + lane;
            valid = n < N && k < K;
        end
    end
    assign ld_addr = 20'(word);
    assign ld_lane = 8'(lane);
    assign ld_data = d;

    // padding bytes are zero, as the test bench writes them; real ones are small
    always @(*) if (ld_we) assume(valid ? (d >= -8'sd2 && d <= 8'sd2) : d == 8'sd0);

    logic signed [7:0] am [M][K];
    logic signed [7:0] wm [K][N];
    always @(posedge clk) begin
        if (ld_we && valid && !ld_sel) am[m][k] <= d;
        if (ld_we && valid &&  ld_sel) wm[k][n] <= d;
    end

    // ---- the checked entry: an arbitrary constant (a flop that only reloads itself) ------
    logic [7:0] sel_m, sel_n;
    always @(posedge clk) begin sel_m <= sel_m; sel_n <= sel_n; end
    always @(*) assume(sel_m < 8'(M) && sel_n < 8'(N));

    logic signed [31:0] expect_v;
    always @(*) begin
        expect_v = '0;
        for (int kk = 0; kk < K; kk++)
            expect_v = expect_v + 32'(am[sel_m][kk]) * 32'(wm[kk][sel_n]);
    end
    assign rd_addr = (DF == 2) ? 20'(int'(sel_n) / C * M + int'(sel_m))
                               : 20'(int'(sel_n) * MT + int'(sel_m) / R);
    assign rd_lane = (DF == 2) ? 8'(int'(sel_n) % C) : 8'(int'(sel_m) % R);

    // ---- properties ----------------------------------------------------------------------
    always @(posedge clk) begin
        if (t > 16'(T_START) && t <= 16'(T_RD)) begin
            p_done_on_time: assert (done == (t == 16'(T_DONE)));
            p_busy:         assert (busy == (t < 16'(T_DONE)));
        end
        if (t == 16'(T_RD))
            p_result: assert (rd_data == expect_v);
        if (t == 16'(T_RD))
            c_result: cover (expect_v != 0 && expect_v != 1);
        // the run really ends: without this a too-short depth would pass p_result unchecked
        c_end: cover (t == 16'(T_RD) + 16'd1);
    end
endmodule

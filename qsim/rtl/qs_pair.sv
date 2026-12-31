// One pair unit: a 2x2 complex matrix on two amplitudes (a0, a1), the block-floating-point shift
// and rounding, saturation (qs_model.QSim.apply):
//   o0 = U00 a0 + U01 a1,  o1 = U10 a0 + U11 a1      (U = u when en, else the identity)
//   each component sat18((acc + 2^(sh-1)) >> sh)
// 16 multipliers (four qs_mac4 chains). Latency 9; sat: a component was clipped.
module qs_pair import qs_pkg::*; (
    input  logic                  clk,
    input  logic signed [W-1:0]   a0r, a0i, a1r, a1i,
    input  logic                  en,
    input  logic [7:0][CW-1:0]    u,          // the pass's matrix
    input  logic [7:0][CW-1:0]    un,         // the same with the imaginary parts negated
    input  logic signed [44:0]    rc,         // 2^(sh-1)
    input  logic [4:0]            sh,
    output logic signed [W-1:0]   o0r, o0i, o1r, o1i,
    output logic [3:0]            sat
);
    localparam logic signed [CW-1:0] K = CW'(1 << FB);
    logic signed [W-1:0]  bin [4];
    assign bin = '{a0r, a0i, a1r, a1i};
    // terms (a0r, a0i, a1r, a1i) for each component, as in qs_model:
    //   re0 = u00r a0r - u00i a0i + u01r a1r - u01i a1i     im0 = u00i a0r + u00r a0i + u01i a1r + u01r a1i
    //   re1, im1 the same with u10, u11
    logic signed [CW-1:0] cu [4][4], ci [4][4];
    always_comb begin
        for (int r = 0; r < 2; r++) begin
            // row r: Ua = u[r][0] (indices 4r, 4r+1), Ub = u[r][1] (4r+2, 4r+3)
            cu[2*r][0]   = coef_t'(u[4*r]);     cu[2*r][1]   = coef_t'(un[4*r+1]);
            cu[2*r][2]   = coef_t'(u[4*r+2]);   cu[2*r][3]   = coef_t'(un[4*r+3]);
            cu[2*r+1][0] = coef_t'(u[4*r+1]);   cu[2*r+1][1] = coef_t'(u[4*r]);
            cu[2*r+1][2] = coef_t'(u[4*r+3]);   cu[2*r+1][3] = coef_t'(u[4*r+2]);
        end
        // the identity: re0 = a0r, im0 = a0i, re1 = a1r, im1 = a1i
        for (int c = 0; c < 4; c++) for (int j = 0; j < 4; j++) ci[c][j] = '0;
        ci[0][0] = K; ci[1][1] = K; ci[2][2] = K; ci[3][3] = K;
    end
    logic signed [44:0] acc [4];
    for (genvar c = 0; c < 4; c++) begin : g_c
        qs_mac4 u_mac (.clk, .b (bin), .en, .cu (cu[c]), .ci (ci[c]), .rc, .p (acc[c]));
    end
    // shift (8..25), then saturate
    logic signed [36:0] v [4];
    logic signed [W-1:0] o [4];
    always_ff @(posedge clk) begin
        for (int c = 0; c < 4; c++) begin
            v[c] <= 37'(acc[c] >>> sh);
            if (v[c] > 37'sd131071) begin o[c] <= 18'sd131071; sat[c] <= 1'b1; end
            else if (v[c] < -37'sd131072) begin o[c] <= -18'sd131072; sat[c] <= 1'b1; end
            else begin o[c] <= W'(v[c]); sat[c] <= 1'b0; end
        end
    end
    assign {o0r, o0i, o1r, o1i} = {o[0], o[1], o[2], o[3]};
endmodule

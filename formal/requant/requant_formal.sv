// Formal harness for requant: the output byte matches ml/intmodel.py requant() for
// every possible acc, M, S and relu, not just the values the tests happened to use.
//
//   prod = acc * M;  if S > 0: prod = (prod + 2^(S-1)) >> S;  y = clamp(prod, relu ? 0 : -128, 127)
//
// The reference below is written a different way on purpose, so a shared mistake is
// unlikely: "round half up, then shift" is the same as "shift (floor), then add the
// last bit shifted out", and the clamp is written as two saturations.
//
// What is and isn't proved here:
//   - the multiply. The harness reads requant's own product register and checks it is
//     acc * M of the right input, by multiplying the same two registers requant
//     multiplies. Yosys merges the two multipliers, so this checks the widths, the sign
//     extension and the timing, not that "*" multiplies. Proving two different multiplier
//     circuits equal is famously hard for SAT solvers; "*" is trusted, like the adder.
//   - everything after it (round, shift, clamp, ReLU, valid timing) is proved exactly.
//
// The contract requant needs from accel_engine: S and relu are not registered with the
// data, so they must stay put while a value is in the pipeline. accel_engine feeds them
// from the CSRs, which accel_top holds stable while busy. Assumed here.
module requant_formal (
    input logic               clk,
    input logic               in_valid,
    input logic signed [31:0] acc,
    input logic        [15:0] m,
    input logic        [4:0]  s_in,
    input logic               relu_in
);
    // S and relu: free constants (flops with no init that keep their value)
    logic [4:0] s;
    logic       relu;
    always @(posedge clk) begin
        s    <= s;
        relu <= relu;
    end

    logic              out_valid;
    logic signed [7:0] y;
    requant dut (.clk(clk), .in_valid(in_valid), .acc(acc), .m(m), .s(s), .relu(relu),
                 .out_valid(out_valid), .y(y));

    // ---- the input, delayed alongside the pipeline -------------------------------------
    logic [3:0]         v_h;                 // v_h[k]: in_valid k+1 cycles ago
    logic signed [31:0] acc_h [4];
    logic        [15:0] m_h [4];
    logic [3:0]         age = 0;
    always @(posedge clk) begin
        v_h      <= {v_h[2:0], in_valid};
        acc_h[0] <= acc;
        m_h[0]   <= m;
        for (int k = 1; k < 4; k++) begin
            acc_h[k] <= acc_h[k-1];
            m_h[k]   <= m_h[k-1];
        end
        if (age != 4'hf) age <= age + 1'b1;
    end

    // the multiply, on requant's own operand registers (see the header)
    logic signed [47:0] prod_ref;
    always @(posedge clk) prod_ref <= dut.acc1 * dut.m1;
    logic signed [47:0] prod_q, prod_qq;     // the product, one and two cycles after stage 2
    always @(posedge clk) begin
        prod_q  <= dut.prod2;
        prod_qq <= prod_q;
    end

    // ---- the reference --------------------------------------------------------------
    function automatic logic signed [7:0] spec(input logic signed [47:0] p,
                                               input logic [4:0] sh, input logic rl);
        logic signed [63:0] q, lo;
        q = 64'(p) >>> sh;                       // floor(p / 2^S)
        if (sh != 0 && p[sh - 1]) q = q + 1;     // round half up: add the last bit shifted out
        lo = rl ? 64'sd0 : -64'sd128;
        if (q > 64'sd127) q = 64'sd127;
        if (q < lo)       q = lo;
        return q[7:0];
    endfunction

    always @(*) begin
        if (age >= 2) begin
            p_acc1:  assert(dut.acc1 == 48'(acc_h[0]));     // stage 1 sign-extends acc
            p_m1:    assert(dut.m1 == {32'd0, m_h[0]});     // ...and zero-extends M
        end
        if (age >= 3) p_prod: assert(dut.prod2 == prod_ref);
        if (age >= 5) begin
            p_valid: assert(out_valid == v_h[3]);          // exactly 4 cycles, no drops
            if (out_valid) p_y: assert(y == spec(prod_qq, s, relu));
        end
    end

    // the interesting corners are all reachable
    always @(*) begin
        if (age >= 5 && out_valid) begin
            c_sat_hi: cover(y == 8'sd127 && s == 5'd31);
            c_sat_lo: cover(y == -8'sd128 && !relu);
            c_relu:   cover(y == 8'sd0 && relu && acc_h[3] < 0);
            c_half:   cover(s == 5'd1 && acc_h[3] == -32'sd1 && m_h[3] == 16'd1 && y == 8'sd0);
        end
    end
endmodule

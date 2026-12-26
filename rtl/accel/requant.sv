// Requantization + ReLU (spec 4.1), pipelined, LATENCY cycles in to out.
//   prod = acc * M                       M unsigned 16-bit, prod signed 48-bit
//   y    = (prod + (1 << (S-1))) >>> S   S in 0..31; S = 0: no rounding, no shift
//   y    = clamp(y, relu ? 0 : -128, 127)
// ml/intmodel.py requant() is the definition this has to match bit for bit.
//
// Stage 3 does no addition: q = (2*prod) >>> S, one 49-bit arithmetic shift. Then
//   S >= 1: q = floor(prod / 2^(S-1)), and floor((prod + 2^(S-1)) / 2^S) = (q + 1) >>> 1
//           (prod = q*2^(S-1) + r with 0 <= r < 2^(S-1); the r/2^S < 1/2 left over
//           never carries (q+1)/2 past the next integer)
//   S  = 0: q = 2*prod, and (q + 1) >>> 1 = prod, so no special case
// Stage 4 clamps on q, against constants (no carry chain), and only the 8 output bits
// need the + 1: y = (q[8:0] + 1) >> 1. The old stage 3 (a 48-bit add of 1 << (S-1),
// then a shift) was the build's worst path, 10.35 ns estimated (guide 52).
module requant (
    input  logic               clk,
    input  logic               in_valid,
    input  logic signed [31:0] acc,
    input  logic        [15:0] m,
    input  logic        [4:0]  s,
    input  logic               relu,
    output logic               out_valid,
    output logic signed [7:0]  y
);
    localparam int LATENCY = 4;

    // stage 1: register the operands (DSP A/B regs)
    logic signed [47:0] acc1;           // widened here so the multiply is 48-bit
    logic signed [47:0] m1;
    logic               v1;
    // stage 2: the 32 x 17 signed multiply (M register)
    logic signed [47:0] prod2;
    logic               v2;
    // stage 3: the shift; q = (2*prod) >>> s
    logic signed [48:0] q3;
    logic               v3;
    logic        [8:0]  q3p1;               // q3[8:0] + 1: bit k+1 is y bit k

    assign q3p1 = q3[8:0] + 9'd1;

    always_ff @(posedge clk) begin
        acc1  <= 48'(acc);                  // sign-extends
        m1    <= {32'd0, m};
        v1    <= in_valid;

        prod2 <= acc1 * m1;                // |acc*M| < 2^47, so 48 bits is exact
        v2    <= v1;

        q3    <= $signed({prod2, 1'b0}) >>> s;
        v3    <= v2;

        // y = (q3 + 1) >>> 1, so y > 127 <=> q3 >= 255, y < 0 <=> q3 <= -2,
        // y < -128 <=> q3 <= -258
        if (q3 >= 49'sd255)                        y <= 8'sd127;
        else if (relu && q3 <= -49'sd2)            y <= 8'sd0;
        else if (!relu && q3 <= -49'sd258)         y <= -8'sd128;
        else                                       y <= q3p1[8:1];
        out_valid <= v3;
    end
endmodule

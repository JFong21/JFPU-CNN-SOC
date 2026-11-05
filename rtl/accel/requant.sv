// Requantization + ReLU (spec 4.1), pipelined, LATENCY cycles in to out.
//   prod = acc * M                       M unsigned 16-bit, prod signed 48-bit
//   y    = (prod + (1 << (S-1))) >>> S   S in 0..31; S = 0: no rounding, no shift
//   y    = clamp(y, relu ? 0 : -128, 127)
// ml/intmodel.py requant() is the definition this has to match bit for bit.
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
    // stage 3: round and shift
    logic signed [47:0] sh3;
    logic               v3;

    always_ff @(posedge clk) begin
        acc1  <= 48'(acc);                  // sign-extends
        m1    <= {32'd0, m};
        v1    <= in_valid;

        prod2 <= acc1 * m1;                // |acc*M| < 2^47, so 48 bits is exact
        v2    <= v1;

        if (s == 5'd0) sh3 <= prod2;
        else           sh3 <= (prod2 + (48'sd1 <<< (s - 5'd1))) >>> s;
        v3    <= v2;

        if (sh3 > 48'sd127)                        y <= 8'sd127;
        else if (relu && sh3 < 48'sd0)             y <= 8'sd0;
        else if (!relu && sh3 < -48'sd128)         y <= -8'sd128;
        else                                       y <= sh3[7:0];
        out_valid <= v3;
    end
endmodule

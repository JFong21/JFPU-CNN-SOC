// Pure logic, no clock: two 4-bit numbers from the switches, their sum, difference and
// comparison on the LEDs.
module adder (
    input  wire [3:0] a,        // SW3..0
    input  wire [3:0] b,        // SW7..4
    output wire [4:0] sum,      // LED4..0
    output wire [3:0] diff,     // LED8..5   a - b (mod 16)
    output wire       eq,       // LED9
    output wire       lt        // LED10     a < b
);
    assign sum  = a + b;
    assign diff = a - b;
    assign eq   = a == b;
    assign lt   = a < b;
endmodule

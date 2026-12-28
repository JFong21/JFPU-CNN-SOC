// An 8 x 8 multiplier, pure logic: SW7..0 times SW15..8 on the 16 LEDs. It fills most of the
// fabric and makes the router work (try it with fewer wires per tile side).
module mult (
    input  wire [7:0]  a,
    input  wire [7:0]  b,
    output wire [15:0] p
);
    assign p = a * b;
endmodule

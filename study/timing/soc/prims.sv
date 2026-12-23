// Black-box stand-ins so read_slang can elaborate the board top; native Yosys maps them to the
// real 7-series cells by name.
(* blackbox *) module MMCME2_BASE #(
    parameter int CLKIN1_PERIOD = 10.0, parameter int CLKFBOUT_MULT_F = 5.0, parameter int DIVCLK_DIVIDE = 1,
    parameter int CLKOUT0_DIVIDE_F = 1.0, parameter int CLKOUT1_DIVIDE = 1, parameter int CLKOUT2_DIVIDE = 1,
    parameter int CLKOUT3_DIVIDE = 1, parameter int CLKOUT2_PHASE = 0.0
)(input CLKIN1, input CLKFBIN, output CLKFBOUT, output CLKOUT0, output CLKOUT1, output CLKOUT2,
  output CLKOUT3, output CLKOUT4, output CLKOUT5, output CLKOUT6, output CLKFBOUTB, output CLKOUT0B,
  output CLKOUT1B, output CLKOUT2B, output CLKOUT3B, output LOCKED, input RST, input PWRDWN);
endmodule
(* blackbox *) module BUFG (input I, output O); endmodule
(* blackbox *) module ODDR #(parameter DDR_CLK_EDGE = "OPPOSITE_EDGE")
    (input C, input CE, input D1, input D2, input R, input S, output Q); endmodule
(* blackbox *) module IOBUF (input I, input T, output O, inout IO); endmodule

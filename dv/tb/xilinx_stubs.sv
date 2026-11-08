// Simulation stand-ins for the Xilinx primitives the board tops use (MMCME2_BASE, BUFG, ODDR,
// IOBUF), just enough for dv/tests/test_board.py to exercise the tops' clocking and reset
// under Verilator. Not the vendor models:
//   MMCME2_BASE  each CLKOUTn runs at CLKIN1 x CLKFBOUT_MULT_F / DIVIDE, for integer ratios
//                (1 = CLKIN1 itself, 2, 4, ...); CLKOUT2_PHASE is ignored. LOCKED rises
//                LOCK_CYCLES input cycles after start and drops while the testbench holds
//                `MMCM_UNLOCK high (a define naming the toplevel's input), re-locking after.
//   BUFG         a wire.   ODDR  SAME_EDGE: Q = D1 in the high phase, D2 in the low phase.
//   IOBUF        T = 1 releases the pad.
module MMCME2_BASE #(
    parameter real CLKIN1_PERIOD    = 10.0,
    parameter real CLKFBOUT_MULT_F  = 10.0,
    parameter int  DIVCLK_DIVIDE    = 1,
    parameter real CLKOUT0_DIVIDE_F = 10.0,
    parameter int  CLKOUT1_DIVIDE   = 10,
    parameter int  CLKOUT2_DIVIDE   = 10,
    parameter real CLKOUT2_PHASE    = 0.0,
    parameter int  LOCK_CYCLES      = 64
)(
    input  logic CLKIN1, CLKFBIN, RST, PWRDWN,
    output logic CLKFBOUT, CLKFBOUTB, LOCKED,
    output logic CLKOUT0, CLKOUT0B, CLKOUT1, CLKOUT1B, CLKOUT2, CLKOUT2B,
    output logic CLKOUT3, CLKOUT3B, CLKOUT4, CLKOUT5, CLKOUT6
);
    localparam int R0 = int'(CLKOUT0_DIVIDE_F / CLKFBOUT_MULT_F);
    localparam int R1 = int'(CLKOUT1_DIVIDE / CLKFBOUT_MULT_F);
    localparam int R2 = int'(CLKOUT2_DIVIDE / CLKFBOUT_MULT_F);

`ifdef MMCM_UNLOCK
    wire unlock = `MMCM_UNLOCK;            // testbench hook: 1 = lose lock
`else
    wire unlock = 1'b0;
`endif
    logic [7:0] lock_cnt = '0;
    always_ff @(posedge CLKIN1) begin
        if (unlock)                         lock_cnt <= '0;
        else if (lock_cnt != 8'(LOCK_CYCLES)) lock_cnt <= lock_cnt + 8'd1;
    end
    assign LOCKED = lock_cnt == 8'(LOCK_CYCLES) && !unlock;

    logic [7:0] c1 = '0, c2 = '0, c0 = '0;
    logic d0 = 1'b0, d1 = 1'b0, d2 = 1'b0;
    always_ff @(posedge CLKIN1) begin
        c0 <= (c0 == 8'(R0 / 2 - 1)) ? '0 : c0 + 8'd1;  if (c0 == 8'(R0 / 2 - 1)) d0 <= !d0;
        c1 <= (c1 == 8'(R1 / 2 - 1)) ? '0 : c1 + 8'd1;  if (c1 == 8'(R1 / 2 - 1)) d1 <= !d1;
        c2 <= (c2 == 8'(R2 / 2 - 1)) ? '0 : c2 + 8'd1;  if (c2 == 8'(R2 / 2 - 1)) d2 <= !d2;
    end
    assign CLKOUT0 = R0 == 1 ? CLKIN1 : d0;
    assign CLKOUT1 = R1 == 1 ? CLKIN1 : d1;
    assign CLKOUT2 = R2 == 1 ? CLKIN1 : d2;
    assign CLKFBOUT = CLKIN1;
    assign {CLKFBOUTB, CLKOUT0B, CLKOUT1B, CLKOUT2B, CLKOUT3, CLKOUT3B, CLKOUT4, CLKOUT5, CLKOUT6} = '0;
endmodule

module BUFG (input logic I, output logic O);
    assign O = I;
endmodule

module ODDR #(
    parameter DDR_CLK_EDGE = "SAME_EDGE"
)(
    input  logic C, CE, D1, D2, R, S,
    output logic Q
);
    assign Q = C ? D1 : D2;
endmodule

module IOBUF (input logic I, input logic T, output logic O, inout wire IO);
    assign IO = T ? 1'bz : I;
    assign O  = IO;
endmodule

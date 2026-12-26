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
    parameter int  CLKOUT3_DIVIDE   = 10,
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
    // faster than CLKIN1 (the MIG's 200 MHz from 100) can't be made here: CLKIN1 stands in
    localparam int R3 = (CLKOUT3_DIVIDE < CLKFBOUT_MULT_F) ? 1 : int'(CLKOUT3_DIVIDE / CLKFBOUT_MULT_F);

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

    logic [7:0] c1 = '0, c2 = '0, c0 = '0, c3 = '0;
    logic d0 = 1'b0, d1 = 1'b0, d2 = 1'b0, d3 = 1'b0;
    always_ff @(posedge CLKIN1) begin
        c0 <= (c0 == 8'(R0 / 2 - 1)) ? '0 : c0 + 8'd1;  if (c0 == 8'(R0 / 2 - 1)) d0 <= !d0;
        c1 <= (c1 == 8'(R1 / 2 - 1)) ? '0 : c1 + 8'd1;  if (c1 == 8'(R1 / 2 - 1)) d1 <= !d1;
        c2 <= (c2 == 8'(R2 / 2 - 1)) ? '0 : c2 + 8'd1;  if (c2 == 8'(R2 / 2 - 1)) d2 <= !d2;
        c3 <= (c3 == 8'(R3 / 2 - 1)) ? '0 : c3 + 8'd1;  if (c3 == 8'(R3 / 2 - 1)) d3 <= !d3;
    end
    assign CLKOUT0 = R0 == 1 ? CLKIN1 : d0;
    assign CLKOUT1 = R1 == 1 ? CLKIN1 : d1;
    assign CLKOUT2 = R2 == 1 ? CLKIN1 : d2;
    assign CLKOUT3 = R3 == 1 ? CLKIN1 : d3;
    assign CLKFBOUT = CLKIN1;
    assign {CLKFBOUTB, CLKOUT0B, CLKOUT1B, CLKOUT2B, CLKOUT3B, CLKOUT4, CLKOUT5, CLKOUT6} = '0;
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

// The MIG (scripts/mig/mig_ddr2.tcl) as the board tops see it: the DDR2 pins left alone and
// mig_ui_model behind the user interface, its ui_clk half of sys_clk_i. +define+MIG_INIT="file"
// starts the DDR2 model with that image (the language model's board test: loading all of it
// over a 1 Mbaud UART would take ~900 M clocks); +define+MIG_AW=n models 2^n 16-byte words
module mig_ddr2 (
    inout  wire  [15:0] ddr2_dq,
    inout  wire  [1:0]  ddr2_dqs_p, ddr2_dqs_n,
    output logic [12:0] ddr2_addr,
    output logic [2:0]  ddr2_ba,
    output logic        ddr2_ras_n, ddr2_cas_n, ddr2_we_n,
    output logic [0:0]  ddr2_ck_p, ddr2_ck_n, ddr2_cke, ddr2_cs_n, ddr2_odt,
    output logic [1:0]  ddr2_dm,
    input  logic        sys_clk_i,
    input  logic        sys_rst,
    input  logic [26:0] app_addr,
    input  logic [2:0]  app_cmd,
    input  logic        app_en,
    input  logic [127:0] app_wdf_data,
    input  logic        app_wdf_end,
    input  logic [15:0] app_wdf_mask,
    input  logic        app_wdf_wren,
    output logic [127:0] app_rd_data,
    output logic        app_rd_data_end,
    output logic        app_rd_data_valid,
    output logic        app_rdy,
    output logic        app_wdf_rdy,
    input  logic        app_sr_req, app_ref_req, app_zq_req,
    output logic        app_sr_active, app_ref_ack, app_zq_ack,
    output logic        ui_clk,
    output logic        ui_clk_sync_rst,
    output logic        init_calib_complete
);
    assign ddr2_addr = '0; assign ddr2_ba = '0;
    assign {ddr2_ras_n, ddr2_cas_n, ddr2_we_n} = 3'b111;
    assign {ddr2_ck_p, ddr2_ck_n, ddr2_cke, ddr2_cs_n, ddr2_odt} = 5'b01010;
    assign ddr2_dm = '0;
    assign {app_sr_active, app_ref_ack, app_zq_ack} = '0;
    logic uc = 1'b0;
    always_ff @(posedge sys_clk_i) uc <= !uc;
    assign ui_clk = uc;
    assign app_rd_data_end = app_rd_data_valid;
`ifndef MIG_INIT
 `define MIG_INIT ""
`endif
`ifndef MIG_AW
 `define MIG_AW 16
`endif
    mig_ui_model #(.INIT (`MIG_INIT), .MEM_AW (`MIG_AW)) u_model (
        .ui_clk, .sys_rst_n (sys_rst), .ui_clk_sync_rst, .init_calib_complete,
        .app_addr, .app_cmd, .app_en, .app_rdy, .app_wdf_data, .app_wdf_mask, .app_wdf_wren,
        .app_wdf_end, .app_wdf_rdy, .app_rd_data, .app_rd_data_valid,
        .n_reads (), .n_writes (), .n_row_miss (), .n_refresh ()
    );
endmodule

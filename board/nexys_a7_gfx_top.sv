// Nexys A7-100T top for the 3D graphics demo (guide 39): the MNIST-size SoC (soc_top, BIG = 0)
// with GFX = 1, i.e. the graphics unit (gfx/rtl/gfx_unit.sv) in slot 8, its two framebuffers in
// the board's DDR2 behind the MIG (scripts/mig/mig_ddr2.tcl, as the detector's weights), and the
// VGA port. fw/gfx.c spins a lit torus; the 7-segment display shows the last render in us.
// Pins: constraints/nexys_a7.xdc + nexys_a7_jtag.xdc + nexys_a7_gfx.xdc (VGA) + nexys_a7_ddr.xdc.
//
// One MMCM: 100 MHz for the SoC and 200 MHz for the MIG (its system clock and IDELAY reference).
// The MIG resets only with the MMCM, not with CPU_RESETN.
// Reset: CPU_RESETN (active low) or MMCM not locked, asserted asynchronously, released
// synchronously after a few clocks.
module nexys_a7_gfx_top #(
    parameter     FW_HEX      = "",
    parameter     WEIGHT_INIT = "",
    parameter     BIAS_INIT   = "",
    parameter     IMAGE_INIT  = "",
    parameter int CLK_MHZ     = 100,     // the SoC clock (the MMCM's VCO is 1000 MHz)
    parameter int MEM_WORDS   = 8192     // fw/gfx.c links for 32 KiB (fw/link32.ld)
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    input  logic        BTNC, BTNU, BTNL, BTNR, BTND,
    output logic [15:0] LED,
    output logic        CA, CB, CC, CD, CE, CF, CG, DP,
    output logic [7:0]  AN,
    input  logic        UART_TXD_IN,     // PC -> FPGA
    output logic        UART_RXD_OUT,    // FPGA -> PC
    // RISC-V JTAG debug on Pmod JA, as nexys_a7_top (constraints/nexys_a7_jtag.xdc)
    input  logic        JA_TCK,
    input  logic        JA_TMS,
    input  logic        JA_TDI,
    output logic        JA_TDO,
    // VGA
    output logic [3:0]  VGA_R,
    output logic [3:0]  VGA_G,
    output logic [3:0]  VGA_B,
    output logic        VGA_HS,
    output logic        VGA_VS,
    // DDR2: pin names as in the MIG's project file, scripts/mig/mig_ddr2.prj
    inout  wire  [15:0] ddr2_dq,
    inout  wire  [1:0]  ddr2_dqs_p,
    inout  wire  [1:0]  ddr2_dqs_n,
    output logic [12:0] ddr2_addr,
    output logic [2:0]  ddr2_ba,
    output logic        ddr2_ras_n,
    output logic        ddr2_cas_n,
    output logic        ddr2_we_n,
    output logic [0:0]  ddr2_ck_p,
    output logic [0:0]  ddr2_ck_n,
    output logic [0:0]  ddr2_cke,
    output logic [0:0]  ddr2_cs_n,
    output logic [1:0]  ddr2_dm,
    output logic [0:0]  ddr2_odt
);
    logic clkfb, clk_m, mig_m, clk, mig_clk, locked;
    MMCME2_BASE #(
        .CLKIN1_PERIOD    (10.0),
        .CLKFBOUT_MULT_F  (10.0),
        .DIVCLK_DIVIDE    (1),
        .CLKOUT0_DIVIDE_F (1000.0 / CLK_MHZ),
        .CLKOUT3_DIVIDE   (5)           // 200 MHz for the MIG (output 3, as the detector top)
    ) u_mmcm (
        .CLKIN1   (CLK100MHZ),
        .CLKFBIN  (clkfb),
        .CLKFBOUT (clkfb),
        .CLKOUT0  (clk_m),
        .CLKOUT3  (mig_m),
        .LOCKED   (locked),
        .RST      (1'b0),
        .PWRDWN   (1'b0),
        .CLKFBOUTB(), .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(), .CLKOUT3B(),
        .CLKOUT4(), .CLKOUT5(), .CLKOUT6()
    );
    BUFG u_bufg_clk (.I(clk_m), .O(clk));
    BUFG u_bufg_mig (.I(mig_m), .O(mig_clk));

    // reset synchronizer: async assert, sync release
    logic [3:0] rst_sr;
    logic       rst_n;
    always_ff @(posedge clk or negedge CPU_RESETN or negedge locked) begin
        if (!CPU_RESETN || !locked) rst_sr <= '0;
        else                        rst_sr <= {rst_sr[2:0], 1'b1};
    end
    assign rst_n = rst_sr[3];

    // the MIG's user interface
    logic         ui_clk, ui_rst, ddr_calib_done, app_en, app_rdy, app_wdf_wren, app_wdf_end;
    logic         app_wdf_rdy, app_rd_data_valid;
    logic [26:0]  app_addr;
    logic [2:0]   app_cmd;
    logic [127:0] app_wdf_data, app_rd_data;
    logic [15:0]  app_wdf_mask;
    logic [7:0]   seg_n;

    soc_top #(
        .FW_HEX      (FW_HEX),
        .WEIGHT_INIT (WEIGHT_INIT),
        .BIAS_INIT   (BIAS_INIT),
        .IMAGE_INIT  (IMAGE_INIT),
        .GFX         (1'b1),
        .DDR_MODEL   (1'b0),
        .MEM_WORDS   (MEM_WORDS),
        .CLK_HZ      (CLK_MHZ * 1_000_000)
    ) u_soc (
        .clk          (clk),
        .jtag_tck     (JA_TCK),
        .jtag_tms     (JA_TMS),
        .jtag_tdi     (JA_TDI),
        .jtag_tdo     (JA_TDO),
        .rst_n        (rst_n),
        .leds         (LED),
        .sw           (SW),
        .btn          ({BTND, BTNR, BTNL, BTNU, BTNC}),
        .seg_n        (seg_n),
        .an_n         (AN),
        .uart_rxd     (UART_TXD_IN),     // synchronized inside the UART
        .uart_txd     (UART_RXD_OUT),
        .eth_clk      (1'b0),
        .rmii_crs_dv  (1'b0),
        .rmii_rxd     (2'd0),
        .rmii_tx_en   (),
        .rmii_txd     (),
        .phy_rst_n    (),
        .mdc          (),
        .mdio_o       (),
        .mdio_oe      (),
        .mdio_i       (1'b0),
        .cam_pclk     (1'b0),
        .cam_href     (1'b0),
        .cam_vsync    (1'b0),
        .cam_d        (8'd0),
        .cam_xclk     (),
        .cam_rst_n    (),
        .cam_pwdn     (),
        .cam_sioc     (),
        .cam_siod_oe  (),
        .cam_siod_i   (1'b1),
        .vga_r        (VGA_R),
        .vga_g        (VGA_G),
        .vga_b        (VGA_B),
        .vga_hs       (VGA_HS),
        .vga_vs       (VGA_VS),
        .vga_sof      (),
        .pdm_clk      (),
        .pdm_dat      (4'd0),
        .servo        (),
        .stp_step     (),
        .stp_dir      (),
        .stp_en_n     (),
        .stp_home     (1'b0),
        .lep_sck      (),
        .lep_cs_n     (),
        .lep_miso     (1'b0),
        .mav_rxd      (1'b1),
        .mav_txd      (),
        .drop_safe    (1'b0),
        .drop_pwm     (),
        .strobe       (),
        .siren        (),
        .scratch_we   (),
        .console_we   (),
        .scratch      (),
        .console_data (),
        .accel_busy   (),
        .ui_clk            (ui_clk),
        .ui_rst            (ui_rst),
        .ddr_calib_done    (ddr_calib_done),
        .app_addr          (app_addr),
        .app_cmd           (app_cmd),
        .app_en            (app_en),
        .app_rdy           (app_rdy),
        .app_wdf_data      (app_wdf_data),
        .app_wdf_mask      (app_wdf_mask),
        .app_wdf_wren      (app_wdf_wren),
        .app_wdf_end       (app_wdf_end),
        .app_wdf_rdy       (app_wdf_rdy),
        .app_rd_data       (app_rd_data),
        .app_rd_data_valid (app_rd_data_valid)
    );
    assign {DP, CG, CF, CE, CD, CC, CB, CA} = seg_n;

    mig_ddr2 u_mig (
        .ddr2_dq, .ddr2_dqs_p, .ddr2_dqs_n, .ddr2_addr, .ddr2_ba, .ddr2_ras_n, .ddr2_cas_n,
        .ddr2_we_n, .ddr2_ck_p, .ddr2_ck_n, .ddr2_cke, .ddr2_cs_n, .ddr2_dm, .ddr2_odt,
        .sys_clk_i           (mig_clk),
        .sys_rst             (locked),          // active low (the .prj's SysResetPolarity)
        .app_addr            (app_addr),
        .app_cmd             (app_cmd),
        .app_en              (app_en),
        .app_wdf_data        (app_wdf_data),
        .app_wdf_end         (app_wdf_end),
        .app_wdf_mask        (app_wdf_mask),
        .app_wdf_wren        (app_wdf_wren),
        .app_rd_data         (app_rd_data),
        .app_rd_data_end     (),
        .app_rd_data_valid   (app_rd_data_valid),
        .app_rdy             (app_rdy),
        .app_wdf_rdy         (app_wdf_rdy),
        .app_sr_req          (1'b0),
        .app_ref_req         (1'b0),
        .app_zq_req          (1'b0),
        .app_sr_active       (),
        .app_ref_ack         (),
        .app_zq_ack          (),
        .ui_clk              (ui_clk),
        .ui_clk_sync_rst     (ui_rst),
        .init_calib_complete (ddr_calib_done)
    );
endmodule

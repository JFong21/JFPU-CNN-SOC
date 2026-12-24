// Nexys A7-100T top for the person detector / smart camera: the BIG SoC, its Ethernet pins and
// clocks, the VGA port, an OV7670 camera on Pmods JC (data) and JD (control), and the alarm
// (LED11) on Pmod JB pin 1 for a buzzer or relay. Pins: constraints/nexys_a7_cam.xdc.
// The sound-tracking pan head (rtl/snd_track.sv): eight PDM mics on Pmod JA, wired as in
// beamformer/ (two clock pins carrying the same clock, four data lines, a mic pair on each),
// the pan servo's signal on Pmod JB pin 2, and the 360-degree stepper driver on Pmod JB pins
// 3/4/7 (STEP, DIR, EN, active low) with its home switch on pin 8.
// Pins: constraints/nexys_a7_track.xdc.
// The search-and-rescue payload (rtl/sar_io.sv) on Pmod JXADC used as plain digital pins: a FLIR
// Lepton 3.5 (SPI), the flight controller's MAVLink serial port, the release servo, a strobe
// and a siren. SW14 stands in for the payload's safety switch (up = drops allowed).
// Pins: constraints/nexys_a7_sar.xdc.
// One MMCM makes the 100 MHz system clock, the 50 MHz Ethernet clock, and the PHY's 50 MHz
// reference at 306 degrees (3 ns early), which the pin sees ~8 ns late through BUFG/ODDR/OBUF.
// That balances the RMII windows in nexys_a7_eth.xdc: RX sampled a cycle later, setup +3.2 /
// hold +1.0 ns, TX setup +12 / hold +0.9 ns (Vivado 2023.2, worst corners, LAN8720A datasheet).
// WMEM = 1 (scripts/build.tcl's default for -prog detect, guide 22): the accelerator's weights
// live in the board's DDR2 (Micron MT47H64M16HR-25E, 128 MB, 16 bits), behind a Xilinx MIG that
// scripts/mig/mig_ddr2.tcl generates (native interface, 325 MHz DDR2, ui_clk 81.25 MHz). The MMCM's
// fourth output is the MIG's 200 MHz system clock (also its IDELAY reference); its pins are
// constrained by the MIG itself. The MIG resets only with the MMCM, not with CPU_RESETN, so the
// weights survive a CPU reset.
module nexys_a7_det_top #(
    parameter     FW_HEX      = "",
    parameter     WEIGHT_INIT = "",
    parameter     BIAS_INIT   = "",
    parameter     IMAGE_INIT  = "",
    parameter     SND_COEF    = "",
    parameter     SND_DELAY   = "",
    parameter bit SND_RING    = 1'b0,       // scripts/build.tcl builds the ring (with delay_tab_ring.hex)
    parameter int CLK_MHZ     = 100,
    parameter int UART_BAUD   = 4_000_000,
    parameter int COLS        = 16,         // must match ml/det_netdef.py COLS
    parameter bit WMEM        = 1'b1,       // weights in DDR2 (the MIG); 0: in block RAM
    parameter int MEM_WORDS   = 8192,       // CPU memories, words each: fw/detect.c and fw/sar.c link for 32 KiB
    // simulation only (dv/tests/test_board_pins.py), to make slow things fast; the defaults
    // are what the board runs (soc_top's own defaults)
    parameter int SND_BLOCK_LOG2  = 11,
    parameter int STEP_CLK_HZ     = 0,
    parameter int SERVO_PERIOD_US = 20_000,
    parameter int MAV_BAUD        = 115_200,
    parameter int LEP_RESYNC      = 0,
    parameter int SAR_TIME_DIV    = 1
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    input  logic        BTNC, BTNU, BTNL, BTNR, BTND,
    output logic [15:0] LED,
    output logic        CA, CB, CC, CD, CE, CF, CG, DP,
    output logic [7:0]  AN,
    input  logic        UART_TXD_IN,
    output logic        UART_RXD_OUT,
    // LAN8720 RMII
    output logic        ETH_REFCLK,
    output logic        ETH_RSTN,
    input  logic        ETH_CRSDV,
    input  logic [1:0]  ETH_RXD,
    output logic        ETH_TXEN,
    output logic [1:0]  ETH_TXD,
    output logic        ETH_MDC,
    inout  wire         ETH_MDIO,
    // VGA
    output logic [3:0]  VGA_R,
    output logic [3:0]  VGA_G,
    output logic [3:0]  VGA_B,
    output logic        VGA_HS,
    output logic        VGA_VS,
    // OV7670 (no FIFO)
    input  logic [7:0]  CAM_D,
    input  logic        CAM_PCLK,
    input  logic        CAM_HREF,
    input  logic        CAM_VSYNC,
    output logic        CAM_XCLK,
    output logic        CAM_SIOC,
    inout  wire         CAM_SIOD,
    output logic        CAM_RESET,          // active low on the module
    output logic        CAM_PWDN,
    // Pmod JB pin 1
    output logic        ALARM,
    // mic array on Pmod JA, pan servo on Pmod JB pin 2
    output logic        PDM_CLK0,
    output logic        PDM_CLK1,
    input  logic [3:0]  PDM_DAT,
    output logic        SERVO,
    output logic        STP_STEP,
    output logic        STP_DIR,
    output logic        STP_EN_N,
    input  logic        STP_HOME,           // hall switch, active low by default (STP_CTRL[3])
    // search-and-rescue payload on Pmod JXADC
    output logic        LEP_SCK,
    output logic        LEP_CS_N,
    input  logic        LEP_MISO,
    input  logic        MAV_RX,             // from the flight controller's TELEM TX
    output logic        MAV_TX,             // to its TELEM RX
    // DDR2 (WMEM): pin names as in the MIG's project file, scripts/mig/mig_ddr2.prj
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
    output logic [0:0]  ddr2_odt,
    output logic        DROP_PWM,
    output logic        STROBE,
    output logic        SIREN
);
    logic clkfb, clk_m, eth_m, ref_m, clk, eth_clk, locked, mig_m;
    MMCME2_BASE #(
        .CLKIN1_PERIOD    (10.0),
        .CLKFBOUT_MULT_F  (10.0),
        .DIVCLK_DIVIDE    (1),
        .CLKOUT0_DIVIDE_F (10.0),
        .CLKOUT1_DIVIDE   (20),
        .CLKOUT2_DIVIDE   (20),
        .CLKOUT2_PHASE    (306.0),
        .CLKOUT3_DIVIDE   (5)           // 200 MHz for the MIG
    ) u_mmcm (
        .CLKIN1   (CLK100MHZ),
        .CLKFBIN  (clkfb),
        .CLKFBOUT (clkfb),
        .CLKOUT0  (clk_m),
        .CLKOUT1  (eth_m),
        .CLKOUT2  (ref_m),
        .LOCKED   (locked),
        .RST      (1'b0),
        .PWRDWN   (1'b0),
        .CLKOUT3  (mig_m),
        .CLKFBOUTB(), .CLKOUT0B(), .CLKOUT1B(), .CLKOUT2B(), .CLKOUT3B(),
        .CLKOUT4(), .CLKOUT5(), .CLKOUT6()
    );
    BUFG u_bufg_clk (.I(clk_m), .O(clk));
    BUFG u_bufg_eth (.I(eth_m), .O(eth_clk));
    logic ref_g;
    BUFG u_bufg_ref (.I(ref_m), .O(ref_g));
    ODDR #(.DDR_CLK_EDGE("SAME_EDGE")) u_ref_pin (
        .C (ref_g), .CE (1'b1), .D1 (1'b1), .D2 (1'b0), .R (1'b0), .S (1'b0), .Q (ETH_REFCLK)
    );

    // reset synchronizer: async assert, sync release
    logic [3:0] rst_sr;
    logic       rst_n;
    always_ff @(posedge clk or negedge CPU_RESETN or negedge locked) begin
        if (!CPU_RESETN || !locked) rst_sr <= '0;
        else                        rst_sr <= {rst_sr[2:0], 1'b1};
    end
    assign rst_n = rst_sr[3];

    logic mdio_o, mdio_oe, mdio_i;
    IOBUF u_mdio (.I (mdio_o), .T (!mdio_oe), .O (mdio_i), .IO (ETH_MDIO));

    logic siod_oe, siod_i;
    IOBUF u_siod (.I (1'b0), .T (!siod_oe), .O (siod_i), .IO (CAM_SIOD));   // open drain

    logic [7:0] seg_n;
    logic       pdm_clk;
    assign PDM_CLK0 = pdm_clk;      // two pins, so each drives four mics, not eight
    assign PDM_CLK1 = pdm_clk;
    // the MIG's user interface (DDR2 below)
    logic         ui_clk, ui_rst, ddr_calib_done, app_en, app_rdy, app_wdf_wren, app_wdf_end;
    logic         app_wdf_rdy, app_rd_data_valid;
    logic [26:0]  app_addr;
    logic [2:0]   app_cmd;
    logic [127:0] app_wdf_data, app_rd_data;
    logic [15:0]  app_wdf_mask;

    soc_top #(
        .DEBUG       (1'b0),           // no free Pmod pins for JTAG here (guide 36)
        .FW_HEX      (FW_HEX),
        .WEIGHT_INIT (WEIGHT_INIT),
        .BIAS_INIT   (BIAS_INIT),
        .IMAGE_INIT  (IMAGE_INIT),
        .SND_COEF    (SND_COEF),
        .SND_DELAY   (SND_DELAY),
        .SND_RING    (SND_RING),
        .SND_BLOCK_LOG2  (SND_BLOCK_LOG2),
        .STEP_CLK_HZ     (STEP_CLK_HZ),
        .SERVO_PERIOD_US (SERVO_PERIOD_US),
        .MAV_BAUD        (MAV_BAUD),
        .LEP_RESYNC      (LEP_RESYNC),
        .SAR_TIME_DIV    (SAR_TIME_DIV),
        .BIG         (1'b1),
        .COLS        (COLS),
        .WMEM        (WMEM),
        .DDR_MODEL   (1'b0),
        .MEM_WORDS   (MEM_WORDS),
        .CLK_HZ      (CLK_MHZ * 1_000_000),
        .UART_BAUD   (UART_BAUD)
    ) u_soc (
        .clk          (clk),
        .jtag_tck     (1'b0),
        .jtag_tms     (1'b0),
        .jtag_tdi     (1'b0),
        .jtag_tdo     (),
        .rst_n        (rst_n),
        .leds         (LED),
        .sw           (SW),
        .btn          ({BTND, BTNR, BTNL, BTNU, BTNC}),
        .seg_n        (seg_n),
        .an_n         (AN),
        .uart_rxd     (UART_TXD_IN),
        .uart_txd     (UART_RXD_OUT),
        .eth_clk      (eth_clk),
        .rmii_crs_dv  (ETH_CRSDV),
        .rmii_rxd     (ETH_RXD),
        .rmii_tx_en   (ETH_TXEN),
        .rmii_txd     (ETH_TXD),
        .phy_rst_n    (ETH_RSTN),
        .mdc          (ETH_MDC),
        .mdio_o       (mdio_o),
        .mdio_oe      (mdio_oe),
        .mdio_i       (mdio_i),
        .cam_pclk     (CAM_PCLK),
        .cam_href     (CAM_HREF),
        .cam_vsync    (CAM_VSYNC),
        .cam_d        (CAM_D),
        .cam_xclk     (CAM_XCLK),
        .cam_rst_n    (CAM_RESET),
        .cam_pwdn     (CAM_PWDN),
        .cam_sioc     (CAM_SIOC),
        .cam_siod_oe  (siod_oe),
        .cam_siod_i   (siod_i),
        .vga_r        (VGA_R),
        .vga_g        (VGA_G),
        .vga_b        (VGA_B),
        .vga_hs       (VGA_HS),
        .vga_vs       (VGA_VS),
        .vga_sof      (),
        .pdm_clk      (pdm_clk),
        .pdm_dat      (PDM_DAT),
        .servo        (SERVO),
        .stp_step     (STP_STEP),
        .stp_dir      (STP_DIR),
        .stp_en_n     (STP_EN_N),
        .stp_home     (STP_HOME),
        .lep_sck      (LEP_SCK),
        .lep_cs_n     (LEP_CS_N),
        .lep_miso     (LEP_MISO),
        .mav_rxd      (MAV_RX),
        .mav_txd      (MAV_TX),
        .drop_safe    (SW[14]),
        .drop_pwm     (DROP_PWM),
        .strobe       (STROBE),
        .siren        (SIREN),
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

    // ---- DDR2 through the MIG ---------------------------------------------------------------
    if (WMEM) begin : g_mig
        logic mig_clk;
        BUFG u_bufg_mig (.I(mig_m), .O(mig_clk));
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
    end else begin : g_no_mig
        // the pins stay idle: CKE low keeps the DDR2 in power-down
        assign ui_clk = 1'b0;
        assign {ui_rst, ddr_calib_done, app_rdy, app_wdf_rdy, app_rd_data_valid} = '0;
        assign app_rd_data = '0;
        assign ddr2_addr = '0; assign ddr2_ba = '0;
        assign {ddr2_ras_n, ddr2_cas_n, ddr2_we_n} = 3'b111;
        assign ddr2_ck_p = 1'b0; assign ddr2_ck_n = 1'b1; assign ddr2_cke = 1'b0;
        assign ddr2_cs_n = 1'b1; assign ddr2_dm = '0; assign ddr2_odt = 1'b0;
    end
    assign ALARM = LED[11];
endmodule

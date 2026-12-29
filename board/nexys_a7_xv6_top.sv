// Nexys A7-100T top for xv6 on the board (guide 67): the MNIST-size SoC (soc_top, BIG = 0) with
// the processor xv6 needs (S/U modes, the Sv32 MMU, atomics: MMU = A_EXT = 1, guide 41), its
// 4 KiB instruction and data caches in front of the board's DDR2 (the Xilinx MIG, as the language
// model's top), the microSD card controller on the board's card slot (SD = 1, slot 9, guide 44)
// and the CPU's Ethernet controller on the LAN8720A PHY (NIC = 1, slot 8, guide 45).
//
// Power-up: fw/sdboot.c in the on-chip memory starts the card, reads the kernel out of the card's
// kernel partition (os/xv6/mksdimg.py --kernel) into DDR2 and starts it; xv6 then uses the
// card's file system partition as its disk and the Ethernet port as 192.168.7.2. The console is
// the USB-UART (UART_BAUD, 115200 8N1 by default). No card: the boot loader waits for the kernel
// on the UART (host/load_ddr.py), and the kernel uses its built-in RAM disk.
// LEDs: the boot loader's state until xv6 starts, then whatever xv6 leaves there.
// Pins: constraints/nexys_a7.xdc + nexys_a7_eth.xdc (RMII) + nexys_a7_sd.xdc (the card slot) +
// nexys_a7_ddr.xdc (the ui_clk crossing; the MIG brings its own pins) + nexys_a7_jtag.xdc (RISC-V
// JTAG debug on Pmod JA, guide 36).
//
// One hart (HARTS = 1, write-back data cache). The two-hart build works in simulation
// (make xv6-net-smp-test) but is bigger and slower to close; this is the first board try.
//
// Clocks, one MMCM (VCO 1000 MHz): the SoC clock (CLK_MHZ, 50 by default: the MMU core's
// estimated worst path is ~10 ns, too close for 100 MHz on a first board build; 100 can be tried
// with build.tcl -clk_mhz 100), the 50 MHz Ethernet clock, the PHY's 50 MHz reference at 306
// degrees through the ODDR u_ref_pin (nexys_a7_eth.xdc's RMII timing is written against it, as
// for the detector and GPS tops), and the MIG's 200 MHz. The MIG resets only with the MMCM, not
// with CPU_RESETN, so DDR2 keeps its contents over the CPU reset button.
// Reset: CPU_RESETN (active low) or MMCM not locked, asserted asynchronously, released
// synchronously after a few clocks.
module nexys_a7_xv6_top #(
    parameter     FW_HEX      = "",
    parameter     WEIGHT_INIT = "",
    parameter     BIAS_INIT   = "",
    parameter     IMAGE_INIT  = "",
    parameter int CLK_MHZ     = 50,        // 50 or 100 (1000 / CLK_MHZ is the MMCM's divider)
    parameter int UART_BAUD   = 115_200,
    parameter int MEM_WORDS   = 4096,      // fw/sdboot.c links for 16 KiB (fw/link.ld)
    // The card slot's card-detect switch (SD_CD). Which way it reads on the real board is not
    // confirmed, and sd_spi refuses every command while it says "no card", so a wrong guess would
    // stop the card from ever being used. 0 (default): ignore the pin and treat the slot as full;
    // an empty slot then shows up as a card that doesn't answer CMD0, which the boot loader and
    // xv6 both report as "no card". 1: use the pin, low = card in (once checked on the board).
    parameter bit SD_CD_PIN   = 1'b0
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
    // RISC-V JTAG debug on Pmod JA (constraints/nexys_a7_jtag.xdc)
    input  logic        JA_TCK,
    input  logic        JA_TMS,
    input  logic        JA_TDI,
    output logic        JA_TDO,
    // Ethernet PHY (LAN8720A, RMII, REF_CLK from the FPGA)
    output logic        ETH_REFCLK,
    output logic        ETH_RSTN,
    input  logic        ETH_CRSDV,
    input  logic [1:0]  ETH_RXD,
    output logic        ETH_TXEN,
    output logic [1:0]  ETH_TXD,
    output logic        ETH_MDC,
    inout  wire         ETH_MDIO,
    // microSD slot, SPI mode (constraints/nexys_a7_sd.xdc)
    output logic        sd_sck,
    output logic        sd_cs_n,
    output logic        sd_mosi,
    input  logic        sd_miso,
    output logic        sd_pwr_n,
    input  logic        sd_cd_n,
    input  logic        sd_dat1,         // unused in SPI mode, pulled up
    input  logic        sd_dat2,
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
    if (CLK_MHZ != 50 && CLK_MHZ != 100) begin : g_bad_clk
        $error("nexys_a7_xv6_top: CLK_MHZ must be 50 or 100");
    end
    logic clkfb, clk_m, eth_m, ref_m, mig_m, clk, eth_clk, mig_clk, locked;
    MMCME2_BASE #(
        .CLKIN1_PERIOD    (10.0),
        .CLKFBOUT_MULT_F  (10.0),
        .DIVCLK_DIVIDE    (1),
        .CLKOUT0_DIVIDE_F (1000.0 / CLK_MHZ),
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
        .CLKOUT3  (mig_m),
        .LOCKED   (locked),
        .RST      (1'b0),
        .PWRDWN   (1'b0),
        .CLKFBOUTB(), .CLKOUT0B(), .CLKOUT1B(), .CLKOUT2B(), .CLKOUT3B(),
        .CLKOUT4(), .CLKOUT5(), .CLKOUT6()
    );
    BUFG u_bufg_clk (.I(clk_m), .O(clk));
    BUFG u_bufg_eth (.I(eth_m), .O(eth_clk));
    BUFG u_bufg_mig (.I(mig_m), .O(mig_clk));
    logic ref_g;
    BUFG u_bufg_ref (.I(ref_m), .O(ref_g));
    ODDR #(.DDR_CLK_EDGE("SAME_EDGE")) u_ref_pin (
        .C (ref_g), .CE (1'b1), .D1 (1'b1), .D2 (1'b0), .R (1'b0), .S (1'b0), .Q (ETH_REFCLK)
    );

    // reset synchronizer: async assert, sync release
    (* ASYNC_REG = "TRUE" *) logic [3:0] rst_sr;
    logic       rst_n;
    always_ff @(posedge clk or negedge CPU_RESETN or negedge locked) begin
        if (!CPU_RESETN || !locked) rst_sr <= '0;
        else                        rst_sr <= {rst_sr[2:0], 1'b1};
    end
    assign rst_n = rst_sr[3];

    logic mdio_o, mdio_oe, mdio_i;
    IOBUF u_mdio (.I (mdio_o), .T (!mdio_oe), .O (mdio_i), .IO (ETH_MDIO));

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
        .ICACHE_SETS (256),
        .DCACHE_SETS (256),
        .DC_WB       (1'b1),
        .MMU         (1'b1),
        .A_EXT       (1'b1),
        .SD          (1'b1),
        .SD_MODEL    (1'b0),
        .NIC         (1'b1),
        .DDR_MODEL   (1'b0),
        .MEM_WORDS   (MEM_WORDS),
        .CLK_HZ      (CLK_MHZ * 1_000_000),
        .UART_BAUD   (UART_BAUD)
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
        .vga_r        (),
        .vga_g        (),
        .vga_b        (),
        .vga_hs       (),
        .vga_vs       (),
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
        .sd_sck       (sd_sck),
        .sd_cs_n      (sd_cs_n),
        .sd_mosi      (sd_mosi),
        .sd_miso      (sd_miso),
        .sd_pwr_n     (sd_pwr_n),
        .sd_cd_n      (SD_CD_PIN ? sd_cd_n : 1'b0),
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

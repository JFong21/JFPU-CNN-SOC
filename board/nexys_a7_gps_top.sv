// Nexys A7-100T top for the GPS receiver build (guide 56): the MNIST-size SoC (soc_top, BIG = 0)
// with GPS = 1, i.e. gps_unit (gps/rtl/) in slot 8, and 64 KiB of CPU memory for fw/gps.c
// (MEM_WORDS 16384: the position solver uses soft-float doubles).
// The board has no GPS radio. A PC plays a recording (or a simulation) to it over the Ethernet
// port: python3 gps/host/gps_stream.py rec.bin sends UDP datagrams to 192.168.7.20:1575 at the
// real sample rate. The receiver prints what it does (acquisitions, subframes, position fixes)
// on the USB-UART at 1 Mbaud (soc_top default); LEDs: one per satellite in the last fix; display: satellites
// in the fix, then the number of fixes (hex). SW15..0 must be down (non-zero stops after that
// many fixes, for the simulation).
// Pins: constraints/nexys_a7.xdc + nexys_a7_eth.xdc (the LAN8720A on RMII) + nexys_a7_jtag.xdc
// (RISC-V JTAG debug on Pmod JA, guide 36).
//
// One MMCM, as nexys_a7_det_top: the 100 MHz system clock, the 50 MHz Ethernet clock, and the
// PHY's 50 MHz reference at 306 degrees, forwarded through an ODDR named u_ref_pin (the RMII
// timing in nexys_a7_eth.xdc is written against it).
// Reset: CPU_RESETN (active low) or MMCM not locked, asserted asynchronously, released
// synchronously after a few clocks.
module nexys_a7_gps_top #(
    parameter     FW_HEX      = "",
    parameter     WEIGHT_INIT = "",
    parameter     BIAS_INIT   = "",
    parameter     IMAGE_INIT  = "",
    parameter int CLK_MHZ     = 100      // scripts/build.tcl passes it; only 100 is built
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
    // Ethernet PHY (LAN8720A, RMII)
    output logic        ETH_REFCLK,
    output logic        ETH_RSTN,
    input  logic        ETH_CRSDV,
    input  logic [1:0]  ETH_RXD,
    output logic        ETH_TXEN,
    output logic [1:0]  ETH_TXD,
    output logic        ETH_MDC,
    inout  wire         ETH_MDIO,
    // RISC-V JTAG debug on Pmod JA (constraints/nexys_a7_jtag.xdc)
    input  logic        JA_TCK,
    input  logic        JA_TMS,
    input  logic        JA_TDI,
    output logic        JA_TDO
);
    if (CLK_MHZ != 100) begin : g_bad_clk
        $error("nexys_a7_gps_top: CLK_MHZ must be 100 (the MMCM makes the Ethernet clocks too)");
    end
    logic clkfb, clk_m, eth_m, ref_m, clk, eth_clk, locked;
    MMCME2_BASE #(
        .CLKIN1_PERIOD    (10.0),
        .CLKFBOUT_MULT_F  (10.0),
        .DIVCLK_DIVIDE    (1),
        .CLKOUT0_DIVIDE_F (10.0),
        .CLKOUT1_DIVIDE   (20),
        .CLKOUT2_DIVIDE   (20),
        .CLKOUT2_PHASE    (306.0)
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
        .CLKFBOUTB(), .CLKOUT0B(), .CLKOUT1B(), .CLKOUT2B(), .CLKOUT3(), .CLKOUT3B(),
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

    logic [7:0] seg_n;
    soc_top #(
        .FW_HEX      (FW_HEX),
        .WEIGHT_INIT (WEIGHT_INIT),
        .BIAS_INIT   (BIAS_INIT),
        .IMAGE_INIT  (IMAGE_INIT),
        .GPS         (1'b1),
        .MEM_WORDS   (16384)             // fw/gps.c links for 64 KiB (fw/link64.ld)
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
        .scratch_we   (),
        .console_we   (),
        .scratch      (),
        .console_data (),
        .accel_busy   ()
    );
    assign {DP, CG, CF, CE, CD, CC, CB, CA} = seg_n;
endmodule

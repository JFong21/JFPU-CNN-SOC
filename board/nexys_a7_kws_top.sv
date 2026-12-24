// Nexys A7-100T top for the keyword spotter: the MNIST-size SoC (soc_top, BIG = 0) with KWS = 1,
// i.e. kws_io in slot 8 listening to the board's own PDM microphone (docs/learn/29). Otherwise
// the same as nexys_a7_top: clock, reset, pins around soc_top.
//
// The mic: M_CLK out (3.125 MHz), M_DATA in, M_LRSEL driven 0 (the mic answers in the clock's
// low half, kws_io channel 1, unless the firmware's CTRL.CH0 says otherwise).
// The front end needs +define+BF_NMIC_OVERRIDE=2 (scripts/build.tcl -prog kws sets it).
//
// CLK_MHZ = 100 runs the SoC straight off the 100 MHz oscillator. Any other value
// (e.g. 50) puts an MMCM in between - the fallback while timing isn't closed.
// Reset: CPU_RESETN (active low) or MMCM not locked, asserted asynchronously,
// released synchronously after a few clocks, so the core never comes out of
// reset before the clock is stable (integration.md section 8).
module nexys_a7_kws_top #(
    parameter     FW_HEX      = "",
    parameter     WEIGHT_INIT = "",
    parameter     BIAS_INIT   = "",
    parameter     IMAGE_INIT  = "",
    parameter     SND_COEF    = "",       // beamformer/mem/fir_coef.hex
    parameter     KWS_HANN    = "",       // spectro/mem/sp_hann.hex
    parameter     KWS_TW      = "",       // spectro/mem/sp_twiddle.hex
    parameter     KWS_MEL     = "",       // kws/mem/kws_mel.hex
    parameter int CLK_MHZ     = 100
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
    output logic        M_CLK,
    input  logic        M_DATA,
    output logic        M_LRSEL,
    // RISC-V JTAG debug on Pmod JA, as nexys_a7_top (constraints/nexys_a7_jtag.xdc)
    input  logic        JA_TCK,
    input  logic        JA_TMS,
    input  logic        JA_TDI,
    output logic        JA_TDO
);
    assign M_LRSEL = 1'b0;
    logic clk, locked;

    if (CLK_MHZ == 100) begin : g_direct
        assign clk    = CLK100MHZ;
        assign locked = 1'b1;
    end else begin : g_mmcm
        // VCO = 100 * 10 = 1000 MHz, out = 1000 / (1000 / CLK_MHZ)
        logic clkfb, clk_mmcm;
        MMCME2_BASE #(
            .CLKIN1_PERIOD    (10.0),
            .CLKFBOUT_MULT_F  (10.0),
            .DIVCLK_DIVIDE    (1),
            .CLKOUT0_DIVIDE_F (1000.0 / CLK_MHZ)
        ) u_mmcm (
            .CLKIN1   (CLK100MHZ),
            .CLKFBIN  (clkfb),
            .CLKFBOUT (clkfb),
            .CLKOUT0  (clk_mmcm),
            .LOCKED   (locked),
            .RST      (1'b0),
            .PWRDWN   (1'b0),
            .CLKFBOUTB(), .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(),
            .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6()
        );
        BUFG u_bufg (.I(clk_mmcm), .O(clk));
    end

    // reset synchronizer: async assert, sync release
    logic [3:0] rst_sr;
    logic       rst_n;
    always_ff @(posedge clk or negedge CPU_RESETN or negedge locked) begin
        if (!CPU_RESETN || !locked) rst_sr <= '0;
        else                        rst_sr <= {rst_sr[2:0], 1'b1};
    end
    assign rst_n = rst_sr[3];

    logic [7:0] seg_n;
    logic       uart_rx_s;
    assign uart_rx_s = UART_TXD_IN;      // synchronized inside the UART
    soc_top #(
        .FW_HEX      (FW_HEX),
        .WEIGHT_INIT (WEIGHT_INIT),
        .BIAS_INIT   (BIAS_INIT),
        .IMAGE_INIT  (IMAGE_INIT),
        .SND_COEF    (SND_COEF),
        .KWS         (1'b1),
        .KWS_HANN    (KWS_HANN),
        .KWS_TW      (KWS_TW),
        .KWS_MEL     (KWS_MEL),
        .CLK_HZ      (CLK_MHZ * 1_000_000)
    ) u_soc (
        .clk          (clk),
        .jtag_tck     (JA_TCK),          // RISC-V JTAG debug on Pmod JA (guide 36)
        .jtag_tms     (JA_TMS),
        .jtag_tdi     (JA_TDI),
        .jtag_tdo     (JA_TDO),
        .rst_n        (rst_n),
        .leds         (LED),
        .sw           (SW),
        .btn          ({BTND, BTNR, BTNL, BTNU, BTNC}),
        .seg_n        (seg_n),
        .an_n         (AN),
        .uart_rxd     (uart_rx_s),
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
        .vga_r        (),
        .vga_g        (),
        .vga_b        (),
        .vga_hs       (),
        .vga_vs       (),
        .vga_sof      (),
        .pdm_clk      (M_CLK),
        .pdm_dat      ({3'b000, M_DATA}),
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

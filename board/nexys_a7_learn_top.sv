// Nexys A7-100T top for the learning build (guides 50 and 51): the MNIST-size SoC (soc_top,
// BIG = 0) with LEARN = 1, i.e. the on-device learning engine (learn/rtl/odl.sv) in slot 8, 32 KiB
// of CPU memory for fw/learn.c (MEM_WORDS 8192) and the bigger image ROM (IMAGE_WORDS 25480: the
// 100 test images, then the 30 rehearsal digits of mem/learn/images.hex). No DDR2: the samples
// and the trained layer live in the engine's block RAMs.
// The PC side is host/draw_digit.py (draw, teach, learn, save, restore) or host/learn_digits.py
// over the USB-UART at 1 Mbaud. What the board learned is lost at power-off, at reprogramming and
// at CPU_RESETN (the firmware starts from the shipped weights); the PC tools save it to a file
// and put it back (guide 51). Buttons and display: fw/learn.c (BTNU scores the 100 ROM images,
// BTNC forgets; 7-segment "C", images classified, digits kept, last guess). SW15 must be down
// (up runs the simulation self-test).
// Pins: constraints/nexys_a7.xdc + nexys_a7_jtag.xdc (RISC-V JTAG debug on Pmod JA, guide 36).
//
// CLK_MHZ = 100 runs the SoC straight off the 100 MHz oscillator. Any other value
// (e.g. 50) puts an MMCM in between - the fallback while timing isn't closed (the firmware's
// UART divider and timeouts follow CLK_HZ; its 100 ms / 20 ms timeouts are counted at 100 MHz,
// so they double at 50).
// Reset: CPU_RESETN (active low) or MMCM not locked, asserted asynchronously,
// released synchronously after a few clocks.
module nexys_a7_learn_top #(
    parameter     FW_HEX      = "",
    parameter     WEIGHT_INIT = "",
    parameter     BIAS_INIT   = "",
    parameter     IMAGE_INIT  = "",
    parameter int CLK_MHZ     = 100,
    parameter int UART_BAUD   = 1_000_000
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
    output logic        JA_TDO
);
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
        .LEARN       (1'b1),
        .MEM_WORDS   (8192),             // fw/learn.c links for 32 KiB (fw/link32.ld)
        .IMAGE_WORDS (25480),            // 130 images: mem/learn/images.hex
        .CLK_HZ      (CLK_MHZ * 1_000_000),
        .UART_BAUD   (UART_BAUD)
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

// The xv6 board top (board/nexys_a7_xv6_top.sv, guide 66) with what is soldered to its pins in
// the simulation: the microSD card model (sd/model/sd_card.sv, a raw card image +sd_image=) on
// the card slot's pins. Everything else on the pins is sim/tb_xv6_board.cpp's: the 100 MHz
// oscillator, the CPU reset button, the PC's USB-UART, the LAN8720A PHY (a Linux TAP device behind
// it, clocked by the REF_CLK the FPGA drives), the switches. The Xilinx primitives and the MIG are
// dv/tb/xilinx_stubs.sv (the MIG: the DDR2 model behind its user interface, empty at start).
module xv6_board_tb #(
    parameter int UART_BAUD = 115_200,
    parameter int CLK_MHZ   = 50,
    parameter bit SDHC      = 1'b1
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    input  logic        card_in,          // 0: the slot is empty
    output logic [15:0] LED,
    output logic [7:0]  SEG_N,            // {DP, CG..CA}
    output logic [7:0]  AN,
    input  logic        UART_TXD_IN,
    output logic        UART_RXD_OUT,
    output logic        ETH_REFCLK,
    output logic        ETH_RSTN,
    input  logic        ETH_CRSDV,
    input  logic [1:0]  ETH_RXD,
    output logic        ETH_TXEN,
    output logic [1:0]  ETH_TXD,
    output logic        ETH_MDC
);
    logic sd_sck, sd_cs_n, sd_mosi, sd_miso, sd_pwr_n, card_cd_n;
    wire  mdio;                                // MDIO: nobody reads the PHY's registers here
    pullup (mdio);

    nexys_a7_xv6_top #(
        .FW_HEX    (`FW_HEX),
        .CLK_MHZ   (CLK_MHZ),
        .UART_BAUD (UART_BAUD)
    ) dut (
        .CLK100MHZ, .CPU_RESETN, .SW,
        .BTNC (1'b0), .BTNU (1'b0), .BTNL (1'b0), .BTNR (1'b0), .BTND (1'b0),
        .LED,
        .CA (SEG_N[0]), .CB (SEG_N[1]), .CC (SEG_N[2]), .CD (SEG_N[3]), .CE (SEG_N[4]),
        .CF (SEG_N[5]), .CG (SEG_N[6]), .DP (SEG_N[7]), .AN,
        .UART_TXD_IN, .UART_RXD_OUT,
        .JA_TCK (1'b0), .JA_TMS (1'b1), .JA_TDI (1'b1), .JA_TDO (),
        .ETH_REFCLK, .ETH_RSTN, .ETH_CRSDV, .ETH_RXD, .ETH_TXEN, .ETH_TXD, .ETH_MDC, .ETH_MDIO (mdio),
        .sd_sck, .sd_cs_n, .sd_mosi, .sd_miso, .sd_pwr_n, .sd_cd_n (card_cd_n),
        .sd_dat1 (1'b1), .sd_dat2 (1'b1),
        .ddr2_dq (), .ddr2_dqs_p (), .ddr2_dqs_n (), .ddr2_addr (), .ddr2_ba (), .ddr2_ras_n (),
        .ddr2_cas_n (), .ddr2_we_n (), .ddr2_ck_p (), .ddr2_ck_n (), .ddr2_cke (), .ddr2_cs_n (),
        .ddr2_dm (), .ddr2_odt ()
    );

    // the card, timed by the board's oscillator (its own clock is only a time base)
    logic model_cd_n;
    sd_card #(.CLK_HZ (100_000_000), .SDHC (SDHC)) u_card (
        .clk (CLK100MHZ), .pwr_n (sd_pwr_n || !card_in), .sck (sd_sck), .cs_n (sd_cs_n),
        .mosi (sd_mosi), .miso (sd_miso), .cd_n (model_cd_n)
    );
    assign card_cd_n = card_in ? model_cd_n : 1'b1;   // the slot's switch; pulled up when empty
endmodule

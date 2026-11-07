// The SoC, board-independent: jfpu_riscv core + soc_fabric (Wishbone interconnect,
// GPIO/7-seg, UART, image ROM, CNN accelerator; spec 5). Board tops add clocking,
// reset and pins.
module soc_top
    import soc_pkg::*;
#(
    parameter        FW_HEX      = "",
    parameter        WEIGHT_INIT = "",
    parameter        BIAS_INIT   = "",
    parameter        IMAGE_INIT  = "",
    parameter bit    BIG         = 0,
    parameter int    COLS        = 8,
    parameter int    MEM_WORDS   = 4096,       // IMEM and DMEM each; fw/link.ld must match
    parameter int    CLK_HZ      = 100_000_000,
    parameter int    DEBOUNCE_CYCLES = CLK_HZ / 100,
    parameter int    REFRESH_CYCLES  = CLK_HZ / 8000,
    parameter int    UART_BAUD       = 1_000_000,
    parameter int    UART_DIV        = CLK_HZ / UART_BAUD
)(
    input  logic        clk,
    input  logic        rst_n,
    output logic [15:0] leds,
    input  logic [15:0] sw,
    input  logic [4:0]  btn,
    output logic [7:0]  seg_n,
    output logic [7:0]  an_n,
    input  logic        uart_rxd,
    output logic        uart_txd,
    // Ethernet, BIG only
    input  logic        eth_clk,
    input  logic        rmii_crs_dv,
    input  logic [1:0]  rmii_rxd,
    output logic        rmii_tx_en,
    output logic [1:0]  rmii_txd,
    output logic        phy_rst_n,
    output logic        mdc,
    output logic        mdio_o,
    output logic        mdio_oe,
    input  logic        mdio_i,
    // testbench hooks
    output logic        scratch_we,
    output logic        console_we,
    output logic [31:0] scratch,
    output logic [7:0]  console_data,
    output logic        accel_busy
);
    logic        cyc, stb, we, ack;
    logic [31:0] adr, dat_w, dat_r;
    logic [3:0]  sel;

    rv32i_core #(
        .IMEM_HEXFILE (FW_HEX),
        .DMEM_HEXFILE (FW_HEX),
        .IMEM_WORDS   (MEM_WORDS),
        .DMEM_WORDS   (MEM_WORDS),
        .IMEM_SYNC    (1),
        .DMEM_SYNC    (1),
        .IO_BASE      (32'h1000_0000),
        .IO_MASK      (32'hF000_0000)
    ) u_cpu (
        .clk        (clk),
        .rst_n      (rst_n),
        .wb_cyc_o   (cyc),
        .wb_stb_o   (stb),
        .wb_we_o    (we),
        .wb_adr_o   (adr),
        .wb_dat_o   (dat_w),
        .wb_sel_o   (sel),
        .wb_ack_i   (ack),
        .wb_dat_i   (dat_r),
        .wb_stall_i (1'b0)
    );

    soc_fabric #(
        .WEIGHT_INIT     (WEIGHT_INIT),
        .BIAS_INIT       (BIAS_INIT),
        .IMAGE_INIT      (IMAGE_INIT),
        .BIG             (BIG),
        .COLS            (COLS),
        .CLK_HZ          (CLK_HZ),
        .DEBOUNCE_CYCLES (DEBOUNCE_CYCLES),
        .REFRESH_CYCLES  (REFRESH_CYCLES),
        .UART_DIV        (UART_DIV)
    ) u_fabric (
        .clk (clk), .rst_n (rst_n),
        .cyc (cyc), .stb (stb), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
        .ack (ack), .dat_r (dat_r),
        .leds (leds), .sw (sw), .btn (btn), .seg_n (seg_n), .an_n (an_n),
        .uart_rxd (uart_rxd), .uart_txd (uart_txd),
        .eth_clk, .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd,
        .phy_rst_n, .mdc, .mdio_o, .mdio_oe, .mdio_i,
        .scratch_we (scratch_we), .console_we (console_we), .scratch (scratch),
        .console_data (console_data), .accel_busy (accel_busy)
    );
endmodule

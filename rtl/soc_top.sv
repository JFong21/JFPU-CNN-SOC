// The SoC, board-independent: jfpu_riscv core + Wishbone interconnect + GPIO/7-seg
// + image ROM + CNN accelerator (spec 5). Board tops add clocking, reset and pins.
module soc_top
    import soc_pkg::*;
#(
    parameter        FW_HEX      = "",
    parameter        WEIGHT_INIT = "",
    parameter        BIAS_INIT   = "",
    parameter        IMAGE_INIT  = "",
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
    // testbench hooks
    output logic        scratch_we,
    output logic        console_we,
    output logic [31:0] scratch,
    output logic [7:0]  console_data,
    output logic        accel_busy
);
    logic        cyc, stb, we, ack, stall;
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
        .wb_stall_i (stall)
    );
    assign stall = 1'b0;

    logic [N_SLAVES-1:0] s_stb, s_ack;
    logic [31:0]         s_dat [N_SLAVES];

    soc_bus u_bus (
        .clk     (clk),
        .rst_n   (rst_n),
        .m_cyc   (cyc),
        .m_stb   (stb),
        .m_adr   (adr),
        .m_ack   (ack),
        .m_dat_r (dat_r),
        .s_stb   (s_stb),
        .s_ack   (s_ack),
        .s_dat_r (s_dat)
    );

    gpio #(
        .CLK_HZ          (CLK_HZ),
        .DEBOUNCE_CYCLES (DEBOUNCE_CYCLES),
        .REFRESH_CYCLES  (REFRESH_CYCLES)
    ) u_gpio (
        .clk        (clk),
        .rst_n      (rst_n),
        .stb        (s_stb[S_GPIO]),
        .we         (we),
        .adr        (adr),
        .dat_w      (dat_w),
        .sel        (sel),
        .ack        (s_ack[S_GPIO]),
        .dat_r      (s_dat[S_GPIO]),
        .leds       (leds),
        .sw         (sw),
        .btn        (btn),
        .seg_n      (seg_n),
        .an_n       (an_n),
        .scratch_we (scratch_we),
        .console_we (console_we),
        .scratch    (scratch),
        .console_data (console_data)
    );

    uart #(.DIV(UART_DIV)) u_uart (
        .clk   (clk),
        .rst_n (rst_n),
        .stb   (s_stb[S_UART]),
        .we    (we),
        .adr   (adr),
        .dat_w (dat_w),
        .sel   (sel),
        .ack   (s_ack[S_UART]),
        .dat_r (s_dat[S_UART]),
        .rxd   (uart_rxd),
        .txd   (uart_txd)
    );

    image_rom #(.INIT(IMAGE_INIT)) u_rom (
        .clk   (clk),
        .rst_n (rst_n),
        .stb   (s_stb[S_ROM]),
        .adr   (adr),
        .ack   (s_ack[S_ROM]),
        .dat_r (s_dat[S_ROM])
    );

    accel_top #(.WEIGHT_INIT(WEIGHT_INIT), .BIAS_INIT(BIAS_INIT)) u_accel (
        .clk      (clk),
        .rst_n    (rst_n),
        .we       (we),
        .adr      (adr),
        .dat_w    (dat_w),
        .sel      (sel),
        .csr_stb  (s_stb[S_CSR]),  .csr_ack  (s_ack[S_CSR]),  .csr_dat  (s_dat[S_CSR]),
        .act0_stb (s_stb[S_ACT0]), .act0_ack (s_ack[S_ACT0]), .act0_dat (s_dat[S_ACT0]),
        .act1_stb (s_stb[S_ACT1]), .act1_ack (s_ack[S_ACT1]), .act1_dat (s_dat[S_ACT1]),
        .wbuf_stb (s_stb[S_WBUF]), .wbuf_ack (s_ack[S_WBUF]), .wbuf_dat (s_dat[S_WBUF]),
        .bias_stb (s_stb[S_BIAS]), .bias_ack (s_ack[S_BIAS]), .bias_dat (s_dat[S_BIAS]),
        .busy     (accel_busy)
    );

`ifndef SYNTHESIS
    wb_checker u_wb_chk (
        .clk (clk), .rst_n (rst_n),
        .cyc (cyc), .stb (stb), .ack (ack), .s_stb (s_stb), .s_ack (s_ack)
    );
`endif
endmodule

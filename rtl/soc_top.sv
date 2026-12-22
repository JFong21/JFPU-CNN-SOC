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
    parameter        SND_COEF    = "",
    parameter        SND_DELAY   = "",
    parameter int    SND_BLOCK_LOG2  = 11,
    parameter bit    SND_RING        = 1'b0,
    parameter int    STEP_UPD_HZ     = 1_000,
    parameter int    STEP_CLK_HZ     = 0,
    parameter int    SERVO_PERIOD_US = 20_000,
    parameter int    MAV_BAUD        = 115_200,  // the flight controller's MAVLink port (sar_io)
    parameter int    LEP_RESYNC      = 0,        // Lepton resync hold, clocks; 0 = 185 ms (tests: shorter)
    parameter int    SAR_TIME_DIV    = 1,        // tests: payload/beacon timers this many times faster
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
    // camera and VGA, BIG only (video_sys.sv)
    input  logic        cam_pclk,
    input  logic        cam_href,
    input  logic        cam_vsync,
    input  logic [7:0]  cam_d,
    output logic        cam_xclk,
    output logic        cam_rst_n,
    output logic        cam_pwdn,
    output logic        cam_sioc,
    output logic        cam_siod_oe,
    input  logic        cam_siod_i,
    output logic [3:0]  vga_r,
    output logic [3:0]  vga_g,
    output logic [3:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_sof,
    // microphone array and pan servo, BIG only
    output logic        pdm_clk,
    input  logic [3:0]  pdm_dat,
    output logic        servo,
    output logic        stp_step,
    output logic        stp_dir,
    output logic        stp_en_n,
    input  logic        stp_home,
    // search-and-rescue payload, BIG only (sar_io.sv)
    output logic        lep_sck,
    output logic        lep_cs_n,
    input  logic        lep_miso,
    input  logic        mav_rxd,
    output logic        mav_txd,
    input  logic        drop_safe,
    output logic        drop_pwm,
    output logic        strobe,
    output logic        siren,
    // testbench hooks
    output logic        scratch_we,
    output logic        console_we,
    output logic [31:0] scratch,
    output logic [7:0]  console_data,
    output logic        accel_busy
);
    logic        cyc, stb, we, ack;
    logic        uart_irq;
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
        .IO_MASK      (32'hF000_0000),
        // the core's timer (0x1F00_0000, CLINT layout) counts microseconds
        .TIMER_DIV    (CLK_HZ / 1_000_000)
    ) u_cpu (
        .clk        (clk),
        .rst_n      (rst_n),
        .irq_ext_i  (uart_irq),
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
        .SND_COEF        (SND_COEF),
        .SND_DELAY       (SND_DELAY),
        .SND_BLOCK_LOG2  (SND_BLOCK_LOG2),
        .SND_RING        (SND_RING),
        .STEP_UPD_HZ     (STEP_UPD_HZ),
        .STEP_CLK_HZ     (STEP_CLK_HZ),
        .SERVO_PERIOD_US (SERVO_PERIOD_US),
        .MAV_BAUD        (MAV_BAUD),
        .LEP_RESYNC      (LEP_RESYNC),
        .SAR_TIME_DIV    (SAR_TIME_DIV),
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
        .uart_rxd (uart_rxd), .uart_txd (uart_txd), .uart_irq (uart_irq),
        .eth_clk, .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd,
        .phy_rst_n, .mdc, .mdio_o, .mdio_oe, .mdio_i,
        .cam_pclk, .cam_href, .cam_vsync, .cam_d, .cam_xclk, .cam_rst_n, .cam_pwdn, .cam_sioc,
        .cam_siod_oe, .cam_siod_i, .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs, .vga_sof,
        .pdm_clk, .pdm_dat, .servo, .stp_step, .stp_dir, .stp_en_n, .stp_home,
        .lep_sck, .lep_cs_n, .lep_miso, .mav_rxd, .mav_txd, .drop_safe, .drop_pwm, .strobe, .siren,
        .scratch_we (scratch_we), .console_we (console_we), .scratch (scratch),
        .console_data (console_data), .accel_busy (accel_busy)
    );
endmodule

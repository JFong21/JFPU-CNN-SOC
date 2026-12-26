// The detector SoC (soc_top, BIG) running fw/detect.c with a model OV7670 (ov7670_model.sv,
// +WORLD) on its camera pins: the smart camera and the people counter, end to end
// (dv/tests/test_cam_soc.py). cocotb drives the switches, the buttons and the RMII receive
// pins, and reads the RMII transmit pins; the taps below show what the VGA overlay is drawing
// (its active rectangle registers, after the vertical-blank copy) without decoding the picture.
`timescale 1ns/1ps
module cam_soc_tb #(
    parameter     FW_HEX      = "",
    parameter     WEIGHT_INIT = "",
    parameter     BIAS_INIT   = "",
    parameter     IMAGE_INIT  = "",
    parameter     SND_COEF    = "",
    parameter     SND_DELAY   = "",
    parameter int COLS        = 16,
    parameter int MEM_WORDS   = 8192          // fw/detect.c links for 32 KiB (fw/link32.ld)
)(
    output logic        clk,
    output logic        eth_clk,
    input  logic        rst_n,
    input  logic [15:0] sw,
    input  logic [4:0]  btn,
    output logic [15:0] leds,
    output logic        phy_rst_n,
    input  logic        rmii_crs_dv,
    input  logic [1:0]  rmii_rxd,
    output logic        rmii_tx_en,
    output logic [1:0]  rmii_txd,
    output logic        accel_busy,
    output logic [31:0] scratch,
    output logic [8*32-1:0] rect_pos,      // vga_overlay's active rectangles: x0 y0 x1 y1 bytes
    output logic [8*14-1:0] rect_cfg,      // [11:0] colour, [12] enable, [13] fill
    output logic [2:0]  vga_ctrl,
    output int          vga_frames,        // VGA frames started
    output int          cam_frames,
    output int          cam_writes,
    output logic        cam_rst_n,
    output logic [4:0]  cam_ctrl,
    output logic [31:0] sp_min             // the lowest stack pointer the firmware has written
);
    initial clk = 1'b0;
    always #5 clk = !clk;
    initial eth_clk = 1'b0;
    always #10 eth_clk = !eth_clk;

    logic cam_pclk, cam_href, cam_vsync, cam_sioc, cam_siod_oe, cam_siod_i, vga_sof;
    logic [7:0] cam_d, an_n, seg_n;
    soc_top #(
        .DEBUG (1'b0),     // as nexys_a7_det_top
        .FW_HEX (FW_HEX), .WEIGHT_INIT (WEIGHT_INIT), .BIAS_INIT (BIAS_INIT), .IMAGE_INIT (IMAGE_INIT),
        .SND_COEF (SND_COEF), .SND_DELAY (SND_DELAY), .BIG (1'b1), .COLS (COLS),
        .MEM_WORDS (MEM_WORDS), .DEBOUNCE_CYCLES (4), .REFRESH_CYCLES (4), .UART_DIV (16)
    ) dut (
        .clk, .rst_n, .leds, .sw, .btn, .seg_n, .an_n, .uart_rxd (1'b1), .uart_txd (), .jtag_tck (1'b0), .jtag_tms (1'b0), .jtag_tdi (1'b0), .jtag_tdo (),
        .eth_clk, .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd, .phy_rst_n,
        .mdc (), .mdio_o (), .mdio_oe (), .mdio_i (1'b1),
        .cam_pclk, .cam_href, .cam_vsync, .cam_d, .cam_xclk (),
        .cam_rst_n, .cam_pwdn (), .cam_sioc, .cam_siod_oe, .cam_siod_i,
        .vga_r (), .vga_g (), .vga_b (), .vga_hs (), .vga_vs (), .vga_sof,
        .pdm_clk (), .pdm_dat (4'd0), .servo (), .stp_step (), .stp_dir (), .stp_en_n (), .stp_home (1'b1),
        .lep_sck (), .lep_cs_n (), .lep_miso (1'b0), .mav_rxd (1'b1), .mav_txd (), .drop_safe (1'b0),
        .drop_pwm (), .strobe (), .siren (),
        .scratch_we (), .console_we (), .scratch, .console_data (), .accel_busy);

    for (genvar i = 0; i < 8; i++) begin : g_rect
        assign rect_pos[32*i +: 32] = dut.u_fabric.g_video.u_video.u_vga.pos[i];
        assign rect_cfg[14*i +: 14] = dut.u_fabric.g_video.u_video.u_vga.cfg[i];
    end
    assign vga_ctrl = dut.u_fabric.g_video.u_video.u_vga.ctrl;
    assign cam_ctrl = dut.u_fabric.g_video.u_video.u_cam.ctrl;

    // frame starts of the VGA output: after one, the rectangles above are what it shows
    logic sof_q = 1'b0;
    initial vga_frames = 0;
    always @(posedge eth_clk) begin
        sof_q <= vga_sof;
        if (vga_sof && !sof_q) vga_frames <= vga_frames + 1;
    end

    // the stack's low-water mark: every write of x2 (the core's register file write port)
    initial sp_min = 32'hFFFF_FFFF;
    always @(posedge clk)
        if (dut.u_cpu.g_single.dp.u_regfile.we && dut.u_cpu.g_single.dp.u_regfile.rd == 5'd2 &&
            dut.u_cpu.g_single.dp.u_regfile.wd < sp_min && dut.u_cpu.g_single.dp.u_regfile.rst_n)
            sp_min <= dut.u_cpu.g_single.dp.u_regfile.wd;

    ov7670_model u_ov (
        .sioc (cam_sioc), .siod_oe (cam_siod_oe), .siod_i (cam_siod_i), .siod_drv (), .pan (0), .xclk_on (cam_rst_n),
        .pclk (cam_pclk), .href (cam_href), .vsync (cam_vsync), .d (cam_d),
        .frames (cam_frames), .sccb_writes (cam_writes), .cur_vga (), .cur_x (), .cur_y (),
        .cur_w (), .cur_h ());
endmodule

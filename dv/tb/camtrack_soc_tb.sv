// The detector SoC (soc_top, BIG) running fw/detect.c with the sound tracker AND the camera:
// dv/tests/test_camtrack_soc.py (make -C dv camtrack_soc). The mics hear a room (+PDM, as in
// track_soc_tb), the servo turns a model OV7670 (+WORLD, as in cam_soc_tb) across a panorama
// WORLD_W columns wide, so what the camera sees depends on where the firmware pointed it.
//
// The camera's mount: the servo pulse width (the last whole pulse on the servo pin, in us) is
// the pan, pan_tenths = (us - 1500) * 1024 / 1138 (fw/tracker.h's track_pulse_us, inverted).
// The camera's field of view is 50 degrees across 640 world columns, 12.8 columns a degree, and
// pan 0 looks at columns 0..639, so it looks at columns pan_px..pan_px + 639 with
// pan_px = round(pan_tenths * 1.28) - scene_dx, clamped to the world. scene_dx moves the whole
// scene right (a person walking), without moving the camera. The model takes pan_px at the start
// of each frame, as a sensor on a turning mount sees the picture of the moment it starts reading.
`timescale 1ns/1ps
module camtrack_soc_tb #(
    parameter     FW_HEX      = "",
    parameter     WEIGHT_INIT = "",
    parameter     BIAS_INIT   = "",
    parameter     IMAGE_INIT  = "",
    parameter     SND_COEF    = "",
    parameter     SND_DELAY   = "",
    parameter int COLS        = 16,
    parameter int MEM_WORDS   = 8192,
    parameter int SND_BLOCK_LOG2  = 8,
    parameter int SERVO_PERIOD_US = 3_000,
    parameter int WORLD_W         = 1408
)(
    output logic        clk,
    output logic        eth_clk,
    input  logic        rst_n,
    input  logic [15:0] sw,
    input  logic [4:0]  btn,
    output logic [15:0] leds,
    output logic        phy_rst_n,
    output logic [31:0] seg7,
    output int          last_us,           // the servo's last whole pulse, us
    output int          n_pulse,
    input  int          scene_dx,
    output int          pan_px,            // where the camera looks now
    output int          cam_pan,           // ... and where it looked for the frame being sent
    output int          cam_frames,        // frames the model has started
    output logic [15:0] cam_captured,      // frames cam_dvp has captured (the firmware arms each one)
    output logic [8*32-1:0] rect_pos,
    output logic [8*14-1:0] rect_cfg,
    output int          vga_frames,
    output logic [4:0]  cam_ctrl
);
    initial clk = 1'b0;
    always #5 clk = !clk;
    initial eth_clk = 1'b0;
    always #10 eth_clk = !eth_clk;

    logic       pdm_clk, servo, vga_sof;
    logic [3:0] pdm_dat = '0;
    logic       cam_pclk, cam_href, cam_vsync, cam_sioc, cam_siod_oe, cam_siod_i, cam_rst_n;
    logic [7:0] cam_d, an_n, seg_n;
    soc_top #(
        .DEBUG (1'b0),     // as nexys_a7_det_top
        .FW_HEX (FW_HEX), .WEIGHT_INIT (WEIGHT_INIT), .BIAS_INIT (BIAS_INIT), .IMAGE_INIT (IMAGE_INIT),
        .SND_COEF (SND_COEF), .SND_DELAY (SND_DELAY), .SND_BLOCK_LOG2 (SND_BLOCK_LOG2),
        .SERVO_PERIOD_US (SERVO_PERIOD_US), .BIG (1'b1), .COLS (COLS),
        .DEBOUNCE_CYCLES (4), .REFRESH_CYCLES (4), .UART_DIV (16), .MEM_WORDS (MEM_WORDS)
    ) dut (
        .clk, .rst_n, .leds, .sw, .btn, .seg_n, .an_n, .uart_rxd (1'b1), .uart_txd (), .jtag_tck (1'b0), .jtag_tms (1'b0), .jtag_tdi (1'b0), .jtag_tdo (),
        .eth_clk, .rmii_crs_dv (1'b0), .rmii_rxd (2'd0), .rmii_tx_en (), .rmii_txd (), .phy_rst_n,
        .mdc (), .mdio_o (), .mdio_oe (), .mdio_i (1'b1),
        .cam_pclk, .cam_href, .cam_vsync, .cam_d, .cam_xclk (),
        .cam_rst_n, .cam_pwdn (), .cam_sioc, .cam_siod_oe, .cam_siod_i,
        .vga_r (), .vga_g (), .vga_b (), .vga_hs (), .vga_vs (), .vga_sof,
        .pdm_clk, .pdm_dat, .servo, .stp_step (), .stp_dir (), .stp_en_n (), .stp_home (1'b1),
        .lep_sck (), .lep_cs_n (), .lep_miso (1'b0), .mav_rxd (1'b1), .mav_txd (), .drop_safe (1'b0),
        .drop_pwm (), .strobe (), .siren (),
        .scratch_we (), .console_we (), .scratch (), .console_data (), .accel_busy ());
    assign seg7 = dut.u_fabric.u_gpio.seg7_r;
    for (genvar i = 0; i < 8; i++) begin : g_rect
        assign rect_pos[32*i +: 32] = dut.u_fabric.g_video.u_video.u_vga.pos[i];
        assign rect_cfg[14*i +: 14] = dut.u_fabric.g_video.u_video.u_vga.cfg[i];
    end
    assign cam_ctrl = dut.u_fabric.g_video.u_video.u_cam.ctrl;
    assign cam_captured = dut.u_fabric.g_video.u_video.u_cam.frame_id;
    logic sof_q = 1'b0;
    initial vga_frames = 0;
    always @(posedge eth_clk) begin
        sof_q <= vga_sof;
        if (vga_sof && !sof_q) vga_frames <= vga_frames + 1;
    end

    // ---- the room's sound (+PDM, looping), as track_soc_tb ----------------------------------------
    localparam int MAXF = 1 << 21;
    logic [7:0] pdm_mem [MAXF];
    int nframes, fi;
    string pdm_file;
    initial begin
        nframes = 0;
        fi = 0;
        if ($value$plusargs("PDM=%s", pdm_file)) begin
            int fd, r;
            int unsigned v;
            fd = $fopen(pdm_file, "r");
            if (fd == 0) $fatal(1, "can't open %s", pdm_file);
            while (!$feof(fd) && nframes < MAXF) begin
                r = $fscanf(fd, "%h\n", v);
                if (r == 1) begin pdm_mem[nframes] = 8'(v); nframes++; end
            end
            $fclose(fd);
        end
    end
    always @(posedge pdm_clk) if (rst_n && nframes > 0) begin
        #20;
        for (int p = 0; p < 4; p++) pdm_dat[p] = pdm_mem[fi % nframes][2 * p];
    end
    always @(negedge pdm_clk) if (rst_n && nframes > 0) begin
        #20;
        for (int p = 0; p < 4; p++) pdm_dat[p] = pdm_mem[fi % nframes][2 * p + 1];
        fi = fi + 1;
    end

    // ---- the servo: the last whole pulse, and the camera's mount --------------------------------
    int   hi_cnt;
    logic servo_q;
    always @(posedge clk) begin
        if (!rst_n) begin
            hi_cnt <= 0; servo_q <= 1'b0; n_pulse <= 0;
        end else begin
            servo_q <= servo;
            if (servo) hi_cnt <= (servo_q ? hi_cnt : 0) + 1;
            if (!servo && servo_q) begin
                last_us <= hi_cnt / 100;
                n_pulse <= n_pulse + 1;
            end
        end
    end
    initial last_us = 1500;                // the servo powers up straight ahead
    always_comb begin
        int p;
        p = int'($rtoi(((real'(last_us) - 1500.0) * 1024.0 / 1138.0) * 1.28 + 1000.5)) - 1000 - scene_dx;
        pan_px = p < 0 ? 0 : p > WORLD_W - 640 ? WORLD_W - 640 : p;
    end

    ov7670_model #(.WORLD_W (WORLD_W)) u_ov (
        .sioc (cam_sioc), .siod_oe (cam_siod_oe), .siod_i (cam_siod_i), .siod_drv (), .pan (pan_px),
        .xclk_on (cam_rst_n), .pclk (cam_pclk), .href (cam_href), .vsync (cam_vsync), .d (cam_d),
        .frames (cam_frames), .sccb_writes (), .cur_vga (), .cur_x (), .cur_y (), .cur_w (), .cur_h ());
    assign cam_pan = u_ov.px0;
endmodule

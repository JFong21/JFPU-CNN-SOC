// The detector SoC (soc_top, BIG) running fw/detect.c with the microphones and the servo
// attached: dv/tests/test_track_soc.py. Clocks and the mics are driven here in SystemVerilog
// (+PDM=<file>, one hex byte per PDM frame as in snd_track_tb), so a few hundred milliseconds of
// audio cost Python nothing. The servo monitor gives the last pulse's width in clocks.
`timescale 1ns/1ps
module track_soc_tb #(
    parameter     FW_HEX      = "",
    parameter     WEIGHT_INIT = "",
    parameter     BIAS_INIT   = "",
    parameter     IMAGE_INIT  = "",
    parameter     SND_COEF    = "",
    parameter     SND_DELAY   = "",
    parameter int COLS        = 16,
    parameter int SND_BLOCK_LOG2  = 8,
    parameter int SERVO_PERIOD_US = 3_000
)(
    output logic        clk,
    input  logic        rst_n,
    input  logic [15:0] sw,
    output logic [15:0] leds,
    output logic [7:0]  an_n,
    output logic [7:0]  seg_n,
    output logic        phy_rst_n,
    output logic        servo,
    output int          fi,
    output int          last_width,
    output int          n_pulse,
    output logic [31:0] seg7
);
    initial clk = 1'b0;
    always #5 clk = !clk;
    logic eth_clk = 1'b0;
    always #10 eth_clk = !eth_clk;

    logic       pdm_clk;
    logic [3:0] pdm_dat = '0;
    soc_top #(
        .FW_HEX (FW_HEX), .WEIGHT_INIT (WEIGHT_INIT), .BIAS_INIT (BIAS_INIT), .IMAGE_INIT (IMAGE_INIT),
        .SND_COEF (SND_COEF), .SND_DELAY (SND_DELAY), .SND_BLOCK_LOG2 (SND_BLOCK_LOG2),
        .SERVO_PERIOD_US (SERVO_PERIOD_US), .BIG (1'b1), .COLS (COLS),
        .DEBOUNCE_CYCLES (4), .REFRESH_CYCLES (4), .UART_DIV (16)
    ) dut (
        .clk, .rst_n, .leds, .sw, .btn (5'd0), .seg_n, .an_n, .uart_rxd (1'b1), .uart_txd (),
        .eth_clk, .rmii_crs_dv (1'b0), .rmii_rxd (2'd0), .rmii_tx_en (), .rmii_txd (), .phy_rst_n,
        .mdc (), .mdio_o (), .mdio_oe (), .mdio_i (1'b1),
        .cam_pclk (1'b0), .cam_href (1'b0), .cam_vsync (1'b0), .cam_d (8'd0), .cam_xclk (),
        .cam_rst_n (), .cam_pwdn (), .cam_sioc (), .cam_siod_oe (), .cam_siod_i (1'b1),
        .vga_r (), .vga_g (), .vga_b (), .vga_hs (), .vga_vs (), .vga_sof (),
        .pdm_clk, .pdm_dat, .servo, .stp_step (), .stp_dir (), .stp_en_n (), .stp_home (1'b0),
        .scratch_we (), .console_we (), .scratch (), .console_data (), .accel_busy ());
    assign seg7 = dut.u_fabric.u_gpio.seg7_r;

    localparam int MAXF = 1 << 21;
    logic [7:0] pdm_mem [MAXF];
    int nframes;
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
    // the file loops, so the room keeps sounding however long the firmware takes to boot
    always @(posedge pdm_clk) if (rst_n && nframes > 0) begin
        #20;
        for (int p = 0; p < 4; p++) pdm_dat[p] = pdm_mem[fi % nframes][2 * p];
    end
    always @(negedge pdm_clk) if (rst_n && nframes > 0) begin
        #20;
        for (int p = 0; p < 4; p++) pdm_dat[p] = pdm_mem[fi % nframes][2 * p + 1];
        fi = fi + 1;
    end

    int hi_cnt;
    logic servo_q;
    always @(posedge clk) begin
        if (!rst_n) begin
            hi_cnt <= 0; servo_q <= 1'b0; last_width <= 0; n_pulse <= 0;
        end else begin
            servo_q <= servo;
            if (servo) hi_cnt <= (servo_q ? hi_cnt : 0) + 1;
            if (!servo && servo_q) begin
                last_width <= hi_cnt;
                n_pulse    <= n_pulse + 1;
            end
        end
    end
endmodule

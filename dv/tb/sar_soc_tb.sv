// The detector SoC (soc_top, BIG) running fw/sar.c, the search-and-rescue payload, with a model
// FLIR Lepton (lepton_model.sv, +LEP / +LEP_SYNC) on its SPI pins and a model OV7670
// (ov7670_model.sv, +WORLD) on its camera pins: dv/tests/test_sar_soc.py.
// cocotb plays the flight controller on the MAVLink serial pins, works the safety switch, and
// reads the release servo, strobe and siren through the monitors here.
//
// Faster than the board: MAVLink at 1 Mbaud, a short Lepton resync hold, payload timers
// SAR_TIME_DIV (100) times faster, a 3 ms servo period. The firmware's own clock is real
// (100 MHz), so its 1 s heartbeat is 1 s of simulated time.
`timescale 1ns/1ps
module sar_soc_tb #(
    parameter     FW_HEX      = "",
    parameter     WEIGHT_INIT = "",
    parameter     BIAS_INIT   = "",
    parameter     IMAGE_INIT  = "",
    parameter     SND_COEF    = "",
    parameter     SND_DELAY   = "",
    parameter int COLS        = 16,
    parameter int RESYNC      = 20_000,
    parameter int MAV_BAUD    = 1_000_000,
    parameter int MEM_WORDS   = 8192          // fw/sar.c links for 32 KiB (fw/link32.ld)
)(
    output logic        clk,
    input  logic        rst_n,
    input  logic [15:0] sw,
    output logic [15:0] leds,
    output logic [31:0] seg7,
    output logic        phy_rst_n,
    input  logic        mav_rxd,
    output logic        mav_txd,
    input  logic        drop_safe,
    output logic        drop_pwm,
    output logic        strobe,
    output logic        siren,
    output int          lep_pkt,
    output int          lep_resyncs,
    output int          pwm_width,      // the release servo's last pulse, clocks
    output int          pwm_n,
    output int          strobe_rises,
    output int          siren_edges,
    output logic [31:0] scratch,
    output logic [1:0]  sar_drop_state,     // taps into rtl/sar_io.sv
    output logic [15:0] sar_band_lo,
    output logic [15:0] sar_band_hi,
    output logic [15:0] sar_fire_thr,
    output int          cam_frames,         // the model OV7670: frames sent, SCCB writes,
    output int          cam_writes,         // the last frame's mode and window
    output logic        cam_vga,
    output int          cam_x, cam_y, cam_w, cam_h,
    output logic [4:0]  cam_ctrl,           // rtl/cam_dvp.sv CTRL (bit 2: DECIM)
    input  logic        mic_go,             // play +MIC into the voice detector
    output int          mic_n,              // mic samples played
    output logic [15:0] vd_en,              // taps into voice/rtl/vd_core.sv: notch enables,
    output logic [16*18-1:0] vd_nc,         // the 16 notch coefficients (notch k at [18k +: 18])
    output logic [127:0] vd_lmask,          // and the rotor lag mask
    // the MAVLink UART's receive FIFO, measured since mav_clr (test_link_flood): the most bytes
    // ever waiting, the longest a byte waited at the FIFO's head before the CPU took it, clocks
    input  logic        mav_clr,
    output int          mav_peak,
    output int          mav_wait_max,
    output int          mav_irqs,           // rising edges of the core's external interrupt
    output int          isr_cycles,         // clocks from taking an interrupt to its mret
    output logic [31:0] mav_wait_pc,        // the fetch address as the longest wait began: where
                                            // the CPU was while it wasn't looking (fw/build/sar*.elf)
    output int          accel_layers        // layers the accelerator finished (busy falling)
);
    initial clk = 1'b0;
    always #5 clk = !clk;
    logic eth_clk = 1'b0;
    always #10 eth_clk = !eth_clk;

    logic lep_sck, lep_cs_n, lep_miso;
    int   lep_nbytes;
    logic [7:0] an_n, seg_n;
    soc_top #(
        .DEBUG (1'b0),     // as nexys_a7_det_top
        .FW_HEX (FW_HEX), .WEIGHT_INIT (WEIGHT_INIT), .BIAS_INIT (BIAS_INIT), .IMAGE_INIT (IMAGE_INIT),
        .SND_COEF (SND_COEF), .SND_DELAY (SND_DELAY), .SERVO_PERIOD_US (3_000), .BIG (1'b1), .COLS (COLS),
        .MAV_BAUD (MAV_BAUD), .LEP_RESYNC (RESYNC), .SAR_TIME_DIV (100), .MEM_WORDS (MEM_WORDS),
        .DEBOUNCE_CYCLES (4), .REFRESH_CYCLES (4), .UART_DIV (16)
    ) dut (
        .clk, .rst_n, .leds, .sw, .btn (5'd0), .seg_n, .an_n, .uart_rxd (1'b1), .uart_txd (), .jtag_tck (1'b0), .jtag_tms (1'b0), .jtag_tdi (1'b0), .jtag_tdo (),
        .eth_clk, .rmii_crs_dv (1'b0), .rmii_rxd (2'd0), .rmii_tx_en (), .rmii_txd (), .phy_rst_n,
        .mdc (), .mdio_o (), .mdio_oe (), .mdio_i (1'b1),
        .cam_pclk, .cam_href, .cam_vsync, .cam_d, .cam_xclk (),
        .cam_rst_n, .cam_pwdn (), .cam_sioc, .cam_siod_oe, .cam_siod_i,
        .vga_r (), .vga_g (), .vga_b (), .vga_hs (), .vga_vs (), .vga_sof (),
        .pdm_clk (), .pdm_dat (4'd0), .servo (), .stp_step (), .stp_dir (), .stp_en_n (), .stp_home (1'b1),
        .lep_sck, .lep_cs_n, .lep_miso, .mav_rxd, .mav_txd, .drop_safe, .drop_pwm, .strobe, .siren,
        .scratch_we (), .console_we (), .scratch, .console_data (), .accel_busy (acc_busy));
    assign seg7 = dut.u_fabric.u_gpio.seg7_r;
    assign sar_drop_state = dut.u_fabric.g_sar.u_sar.drop_state;
    assign sar_band_lo    = dut.u_fabric.g_sar.u_sar.band_lo;
    assign sar_band_hi    = dut.u_fabric.g_sar.u_sar.band_hi;
    assign sar_fire_thr   = dut.u_fabric.g_sar.u_sar.fire_thr;
    assign vd_en          = dut.u_fabric.g_sar.u_sar.u_vd.nen;
    assign vd_lmask       = dut.u_fabric.g_sar.u_sar.u_vd.lmask;
    for (genvar k = 0; k < 16; k++) begin : g_nc
        assign vd_nc[18*k +: 18] = dut.u_fabric.g_sar.u_sar.u_vd.nc[k];
    end
    assign cam_ctrl       = dut.u_fabric.g_video.u_video.u_cam.ctrl;

    logic cam_pclk, cam_href, cam_vsync, cam_rst_n, cam_sioc, cam_siod_oe, cam_siod_i;
    logic [7:0] cam_d;
    ov7670_model u_ov (
        .sioc (cam_sioc), .siod_oe (cam_siod_oe), .siod_i (cam_siod_i), .siod_drv (), .pan (0), .xclk_on (cam_rst_n),
        .pclk (cam_pclk), .href (cam_href), .vsync (cam_vsync), .d (cam_d),
        .frames (cam_frames), .sccb_writes (cam_writes), .cur_vga (cam_vga),
        .cur_x (cam_x), .cur_y (cam_y), .cur_w (cam_w), .cur_h (cam_h));

    lepton_model #(.RESYNC_MIN (RESYNC)) u_cam (
        .clk, .sck (lep_sck), .cs_n (lep_cs_n), .miso (lep_miso), .pkt (lep_pkt),
        .n_bytes (lep_nbytes), .n_resync (lep_resyncs));

    // the mic ring: +MIC (8 x 16-bit hex per 48.8 kHz sample) goes straight into the voice
    // detector's input, in place of the sound tracker's front end (the PDM mics would take
    // minutes of simulation per second of sound). +MICGAP: clocks between samples (the board:
    // 2048; 1024 plays it twice as fast, which vd_core keeps up with)
    // (rtl/soc_fabric.sv's simulation-only tb_mic_* inputs: Verilator ignores a hierarchical
    // force on a wire driven from another module, so the fabric has a mux for this)
    initial begin
        string fn;
        int f, gap;
        logic signed [15:0] s [8];
        mic_n = 0;
        if ($value$plusargs("MIC=%s", fn)) begin
            if (!$value$plusargs("MICGAP=%d", gap)) gap = 1024;
            f = $fopen(fn, "r");
            dut.u_fabric.tb_mic_on = 1'b1;
            wait (mic_go === 1'b1);
            while ($fscanf(f, "%h %h %h %h %h %h %h %h\n", s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7]) == 8) begin
                for (int c = 0; c < 8; c++) begin
                    @(negedge clk);
                    dut.u_fabric.tb_mic_v = 1'b1; dut.u_fabric.tb_mic_ch = 3'(c); dut.u_fabric.tb_mic_y = s[c];
                end
                @(negedge clk); dut.u_fabric.tb_mic_v = 1'b0;
                mic_n++;
                repeat (gap - 9) @(negedge clk);
            end
        end
    end

    logic acc_busy, acc_q;
    always @(posedge clk) begin
        acc_q <= acc_busy;
        if (!rst_n) accel_layers <= 0;
        else if (acc_q && !acc_busy) accel_layers <= accel_layers + 1;
    end

    // (the receive FIFO's pointers: uart.sv, inside rtl/sar_io.sv)
    int   mav_used, mav_wait;
    logic irq_q;
    logic [31:0] wait_pc;
    logic in_isr;
    assign mav_used = int'(7'(dut.u_fabric.g_sar.u_sar.u_mav.rx_wp - dut.u_fabric.g_sar.u_sar.u_mav.rx_rp));
    always @(posedge clk) begin
        if (!rst_n || mav_clr) begin
            mav_peak <= 0; mav_wait <= 0; mav_wait_max <= 0; mav_irqs <= 0; irq_q <= 1'b0;
            mav_wait_pc <= '0; wait_pc <= '0; isr_cycles <= 0; in_isr <= 1'b0;
        end else begin
            irq_q <= dut.irq_ext;
            // (the core's CSR unit: a trap taken in EX, and mret leaving it)
            if (dut.u_cpu.g_single.dp.u_csr.trap && dut.u_cpu.g_single.dp.u_csr.trap_irq) in_isr <= 1'b1;
            else if (dut.u_cpu.g_single.dp.u_csr.mret) in_isr <= 1'b0;
            if (in_isr) isr_cycles <= isr_cycles + 1;
            if (dut.irq_ext && !irq_q) mav_irqs <= mav_irqs + 1;
            if (mav_used > mav_peak) mav_peak <= mav_used;
            // the head byte's age: restarts at each pop, idle while the FIFO is empty
            if (mav_used == 0 || dut.u_fabric.g_sar.u_sar.u_mav.pop_rx) mav_wait <= 0;
            else mav_wait <= mav_wait + 1;
            if (mav_wait == 0) wait_pc <= dut.u_cpu.g_single.dp.pc;
            if (mav_wait > mav_wait_max) begin
                mav_wait_max <= mav_wait;
                mav_wait_pc  <= wait_pc;
            end
        end
    end

    int w;
    logic pq, sq, hq;
    always @(posedge clk) begin
        if (!rst_n) begin
            w <= 0; pq <= 0; pwm_width <= 0; pwm_n <= 0; sq <= 0; hq <= 0; strobe_rises <= 0; siren_edges <= 0;
        end else begin
            pq <= drop_pwm;
            if (drop_pwm) w <= pq ? w + 1 : 1;
            if (!drop_pwm && pq) begin pwm_width <= w; pwm_n <= pwm_n + 1; end
            sq <= strobe;
            if (strobe && !sq) strobe_rises <= strobe_rises + 1;
            hq <= siren;
            if (siren != hq) siren_edges <= siren_edges + 1;
        end
    end
endmodule

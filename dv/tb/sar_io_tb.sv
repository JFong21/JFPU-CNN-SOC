// Testbench top for rtl/sar_io.sv (dv/tests/test_sar_io.py): the SAR payload slot with a model
// Lepton (lepton_model.sv) on its SPI pins. cocotb does the bus, the MAVLink serial line, the
// safety switch, and watches the release servo, strobe and siren.
//
// Clock 100 MHz. The resync hold is shortened (RESYNC) and the payload/beacon timers run
// faster (CLK_HZ for those is 1 MHz: 100x real time), so a test takes seconds.
`timescale 1ns/1ps
module sar_io_tb #(
    parameter int RESYNC   = 5000,
    parameter int MAV_BAUD = 1_000_000
)(
    output logic        clk,
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    input  logic [31:0] adr,
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    output logic        ack,
    output logic [31:0] dat_r,
    input  logic        mav_rxd,
    output logic        mav_txd,
    input  logic        drop_safe,
    output logic        drop_pwm,
    output logic        strobe,
    output logic        siren,
    output logic        lep_sck,
    output logic        lep_cs_n,
    output int          lep_pkt,
    output int          lep_resyncs,
    output int          cs_hi_max,      // the longest CS-high stretch so far (clocks)
    output int          pwm_width,      // the release servo's last pulse, clocks
    output int          pwm_n,
    output logic        irq             // the MAVLink UART's interrupt
);
    initial clk = 1'b0;
    always #5 clk = !clk;

    logic lep_miso;
    int   lep_nbytes;
    sar_io #(.CLK_HZ (100_000_000), .MAV_BAUD (MAV_BAUD), .LEP_SCK_HALF (4), .LEP_RESYNC (RESYNC),
             .DROP_ARM_MS (100), .DROP_OPEN_MS (40), .DROP_PERIOD_US (5_000),
             .BEACON_CLK_HZ (1_000_000)) dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r, .irq,
        .lep_sck, .lep_cs_n, .lep_miso, .mav_rxd, .mav_txd, .drop_safe, .drop_pwm, .strobe, .siren,
        .mic_v (1'b0), .mic_ch (3'd0), .mic_y (16'sd0));   // the voice detector: voice/dv

    lepton_model #(.RESYNC_MIN (RESYNC)) u_cam (
        .clk, .sck (lep_sck), .cs_n (lep_cs_n), .miso (lep_miso), .pkt (lep_pkt),
        .n_bytes (lep_nbytes), .n_resync (lep_resyncs));

    int hi, w;
    logic pq;
    always @(posedge clk) begin
        if (!rst_n) begin
            hi <= 0; cs_hi_max <= 0; w <= 0; pq <= 0; pwm_width <= 0; pwm_n <= 0;
        end else begin
            hi <= lep_cs_n ? hi + 1 : 0;
            if (lep_cs_n && hi + 1 > cs_hi_max) cs_hi_max <= hi + 1;
            pq <= drop_pwm;
            if (drop_pwm) w <= pq ? w + 1 : 1;
            if (!drop_pwm && pq) begin pwm_width <= w; pwm_n <= pwm_n + 1; end
        end
    end
endmodule

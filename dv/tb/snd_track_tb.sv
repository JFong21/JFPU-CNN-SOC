// Testbench top for rtl/snd_track.sv (dv/tests/test_snd_track.py).
//
// The clock and the microphones are driven here in SystemVerilog, so millions of clocks of
// audio cost Python nothing; cocotb only does the bus accesses and reads the monitors.
//
//   +PDM=<file>  one hex byte per PDM frame (bit m = mic m), as beamformer/dv/tb/bf_tb.sv.
//                The mics start once pdm_go is set (by the test), after reset
//
// Servo monitor: every pulse's width in clocks (last_width), the clocks between rising edges
// (last_period) and how many pulses so far (n_pulse). The block also logs every block's
// direction, power and all 37 powers as the beamformer computed them (blocks.txt), so the
// test can compare the registers with both the model and the RTL's own internals.
`timescale 1ns/1ps
module snd_track_tb #(
    parameter int BLOCK_LOG2 = 8,
    parameter int CLK_HZ     = 10_000_000,   // servo timebase only: 10 clocks per microsecond
    parameter int PERIOD_US  = 3_000,
    parameter     COEF_INIT  = "fir_coef.hex",
    parameter     DELAY_INIT = "delay_tab.hex",
    parameter bit RING       = 1'b0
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
    input  logic        pdm_go,
    input  logic        pdm_loop,      // start the file again when it runs out
    output logic        servo,
    output logic        pdm_clk,
    output int          n_frames,      // PDM frames in the file
    output int          fi,            // frames sent so far
    output int          last_width,
    output int          last_period,
    output int          n_pulse,
    // the stepper: a model motor counts STEP rises (shaft); a hall switch sees the magnet
    // while shaft is within home_w of home_at, and pulls low there if home_low
    input  int          home_at,
    input  int          home_w,
    input  logic        home_low,
    output logic        stp_step,
    output logic        stp_dir,
    output logic        stp_en_n,
    output int          shaft
);
    initial clk = 1'b0;
    always #5 clk = !clk;

    logic [3:0] pdm_dat = '0;
    snd_track #(.COEF_INIT (COEF_INIT), .DELAY_INIT (DELAY_INIT), .BLOCK_LOG2 (BLOCK_LOG2),
                .CLK_HZ (CLK_HZ), .PERIOD_US (PERIOD_US), .RING (RING)) dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r, .pdm_clk, .pdm_dat, .servo,
        .stp_step, .stp_dir, .stp_en_n, .stp_home);
    logic step_q, stp_home;
    assign stp_home = (shaft >= home_at - home_w && shaft <= home_at + home_w) ^ home_low;
    always @(posedge clk) begin
        step_q <= stp_step;
        if (!rst_n) shaft <= 0;
        else if (stp_step && !step_q) shaft <= stp_dir ? shaft + 1 : shaft - 1;
    end

    // ---- microphones ---------------------------------------------------------------------
    localparam int MAXF = 1 << 21;
    logic [7:0] pdm_mem [MAXF];
    string      pdm_file;
    initial begin
        n_frames = 0;
        fi = 0;
        if ($value$plusargs("PDM=%s", pdm_file)) begin
            int fd, r;
            int unsigned v;
            fd = $fopen(pdm_file, "r");
            if (fd == 0) $fatal(1, "can't open %s", pdm_file);
            while (!$feof(fd) && n_frames < MAXF) begin
                r = $fscanf(fd, "%h\n", v);
                if (r == 1) begin pdm_mem[n_frames] = 8'(v); n_frames++; end
            end
            $fclose(fd);
        end
    end
    always @(negedge rst_n) fi = 0;            // each test's reset starts the file again
    // pair p on line p: mic 2p while pdm_clk is high, 2p+1 while low, 20 ns after each edge
    always @(posedge pdm_clk) if (pdm_go) begin
        #20;
        for (int p = 0; p < 4; p++) pdm_dat[p] = fi < n_frames ? pdm_mem[fi][2 * p] : 1'b0;
    end
    always @(negedge pdm_clk) if (pdm_go) begin
        #20;
        for (int p = 0; p < 4; p++) pdm_dat[p] = fi < n_frames ? pdm_mem[fi][2 * p + 1] : 1'b0;
        if (fi < n_frames) fi = fi + 1;
        if (pdm_loop && fi >= n_frames) fi = 0;
    end

    // ---- block log: what the beamformer itself decided, for the register checks ------------
    int f_blk;
    string out_file;
    initial begin
        if (!$value$plusargs("BLOCKS=%s", out_file)) out_file = "blocks.txt";
        f_blk = $fopen(out_file, "w");
    end
    always @(posedge clk) if (rst_n && dut.blk_d) begin
        $fwrite(f_blk, "%0d %0d", dut.doa, dut.doa_pow);
        for (int b = 0; b < dut.NB; b++) $fwrite(f_blk, " %0d", dut.u_bf.pres[b]);
        $fwrite(f_blk, "\n");
        $fflush(f_blk);
    end

    // ---- servo monitor -------------------------------------------------------------------
    int  hi_cnt, since_rise;
    logic servo_q;
    always @(posedge clk) begin
        if (!rst_n) begin
            hi_cnt <= 0; since_rise <= 0; servo_q <= 1'b0;
            last_width <= 0; last_period <= 0; n_pulse <= 0;
        end else begin
            servo_q    <= servo;
            since_rise <= since_rise + 1;
            if (servo) hi_cnt <= hi_cnt + 1;
            if (servo && !servo_q) begin
                last_period <= since_rise;
                since_rise  <= 1;
                hi_cnt      <= 1;
            end
            if (!servo && servo_q) begin
                last_width <= hi_cnt;
                n_pulse    <= n_pulse + 1;
            end
        end
    end
    // the servo's inputs at each period start, for test_snd_track.py xs_servo (classified
    // against cur after that edge, so a bus write in the same clock can't confuse it)
    logic [11:0] w_tgt, w_step, w_lo, w_hi, w_tc;
    logic        w_en;
    always @(posedge clk) if (dut.u_servo.wrap) begin
        w_tgt <= dut.u_servo.tgt; w_step <= dut.u_servo.step; w_lo <= dut.u_servo.lo;
        w_hi <= dut.u_servo.hi; w_tc <= dut.u_servo.tgt_c; w_en <= dut.u_servo.en;
    end
endmodule

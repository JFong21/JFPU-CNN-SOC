// Formal harness for rtl/stepper_ctl.sv (the 360-degree pan drive). The solver drives every
// input freely, in any cycle: enable, target, speeds, ramp, limits, homing, set_pos and the
// home switch. A tiny timebase (CLK_HZ 40, UPD_HZ 8: an update every 5 clocks, top speed 10
// steps/s = a step every 4 clocks, DIR setup 6 clocks: longer than a step period, so it
// matters), so the proof reaches through whole pulses and updates; nothing in the logic
// depends on the sizes.
//
// Proved, after any history:
//   p_count     pos changes only by exactly +-1 on a STEP rising edge, the way DIR says
//               (or to 0 at the home switch while homing, or to set_val by set_pos)
//   p_setup     a STEP rises only DIR_SETUP clocks or more after DIR last changed, and DIR
//               doesn't change with it
//   p_high      STEP stays high exactly STEP_W clocks
//   p_low       and low at least STEP_W clocks between pulses
//   p_limit     outside homing, a step never leaves [lim_lo, lim_hi] (as they were)
//   p_on        a step only while the driver is enabled
//   p_vcap      the speed never exceeds what the pulse timing allows
//   p_vmax      the speed only rises to at most vmax (outside homing); the vmax input of two
//               clocks before, since stepper_ctl registers it (vlim) before the update reads it
//   p_acc       outside homing, the speed changes by at most acc, except straight to 0
//   p_upd       and only in the clock after an update's braking test (or to 0)
//   p_off       nothing moves while en is low
//   p_homed     homed rises only at the switch, with pos = 0
// Mutants that break each of p_count, p_setup, p_limit, p_high, p_on, p_vcap/p_vmax were
// checked to fail.
module stepper_formal (
    input logic               clk,
    input logic               rst_n,
    input logic               en,
    input logic signed [31:0] tgt,
    input logic        [19:0] vmax,
    input logic        [15:0] acc,
    input logic signed [31:0] lim_lo,
    input logic signed [31:0] lim_hi,
    input logic        [19:0] vhome,
    input logic        [31:0] home_max,
    input logic               home_go,
    input logic               home_dir,
    input logic               set_pos,
    input logic signed [31:0] set_val,
    input logic               home_in
);
    localparam int CLK = 40, UPD = 8, SW = 2, DS = 6;
    localparam int VCAP = CLK / (2 * SW);
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume(!rst_n);

    logic signed [31:0] pos;
    logic [19:0]        vel;
    logic               moving, homing, homed, home_fail, home_lvl, step, dir;
    stepper_ctl #(.CLK_HZ (CLK), .UPD_HZ (UPD), .STEP_W (SW), .DIR_SETUP (DS)) dut (
        .clk, .rst_n, .en, .tgt, .vmax, .acc, .lim_lo, .lim_hi, .vhome, .home_max, .home_go,
        .home_dir, .set_pos, .set_val, .home_in, .pos, .vel, .moving, .homing, .homed,
        .home_fail, .home_lvl, .step, .dir);

    // the harness's own view of the pins
    logic               past_ok, step_q, dir_q, homing_q, en_q, homed_q, set_q, t3_q, h2_q;
    logic signed [31:0] pos_q, lo_q, hi_q, setv_q;
    logic [19:0]        vel_q, vmax_q, vmax_qq;
    logic [15:0]        acc_q;
    logic [7:0]         since_dir, hi_cnt, lo_cnt;
    always @(posedge clk) begin
        past_ok  <= rst_n && !init;
        step_q   <= step;
        dir_q    <= dir;
        homing_q <= homing;
        en_q     <= en;
        homed_q  <= homed;
        set_q    <= set_pos && vel == 0 && !homing;
        setv_q   <= set_val;
        t3_q     <= dut.t3;
        h2_q     <= dut.h2;
        pos_q    <= pos;
        lo_q     <= lim_lo;
        hi_q     <= lim_hi;
        vel_q    <= vel;
        vmax_q   <= vmax;
        vmax_qq  <= vmax_q;
        acc_q    <= acc;
        if (!rst_n) begin
            since_dir <= 8'd255; hi_cnt <= 0; lo_cnt <= 8'd255;
        end else begin
            since_dir <= dir != dir_q ? 8'd1 : (since_dir == 8'd255 ? since_dir : since_dir + 1'b1);
            if (step) begin
                hi_cnt <= hi_cnt + 1'b1;
                lo_cnt <= 0;
            end else begin
                hi_cnt <= 0;
                lo_cnt <= lo_cnt == 8'd255 ? lo_cnt : lo_cnt + 1'b1;
            end
        end
    end

    always @(*) begin
        if (rst_n && !init) begin
            p_vcap: assert(vel <= 20'(VCAP));
            p_hold: assert(hi_cnt <= 8'(SW));
            if (past_ok) begin
                // ---- the count ----
                if (homing_q && h2_q) begin
                    p_home0: assert(pos == 0);
                end else if (set_q) begin
                    p_set: assert(pos == setv_q);
                end else if (step && !step_q) begin
                    p_count: assert(pos == (dir ? pos_q + 1 : pos_q - 1));
                end else begin
                    p_still: assert(pos == pos_q);
                end
                // ---- the pins ----
                if (step && !step_q) begin
                    p_setup: assert(since_dir >= 8'(DS) && dir == dir_q);
                    p_low:   assert(lo_cnt >= 8'(SW));
                    if (!homing_q) p_limit: assert(dir ? pos <= hi_q : pos >= lo_q);
                    p_on:    assert(en_q);
                end
                if (!step && step_q) p_high: assert(hi_cnt == 8'(SW));
                // ---- the speed ----
                if (!homing && !homing_q && vel > vel_q) p_vmax: assert(vel <= (vmax_qq > 20'(VCAP) ? 20'(VCAP) : vmax_qq));
                if (!homing && !homing_q && vel != 0 && vel_q != 0)
                    p_acc: assert((vel > vel_q ? vel - vel_q : vel_q - vel) <= 20'(acc_q));
                if (!homing && !homing_q && vel != 0 && vel != vel_q) p_upd: assert(t3_q);
                if (!en_q) p_off: assert(vel == 0 && !homing);
                if (homed && !homed_q) p_homed: assert(pos == 0 && h2_q);
            end
        end
    end

    // ---- not vacuous ----
    logic [2:0] phase_c;
    always @(posedge clk) begin
        if (!rst_n) phase_c <= 0;
        else begin
            if (phase_c == 0 && vel >= 3 && dir) phase_c <= 1;          // up to speed, going +
            if (phase_c == 1 && vel < vel_q && dir) phase_c <= 2;       // braking
            if (phase_c == 2 && step && !step_q && !dir) phase_c <= 3;  // turned round
        end
    end
    always @(*) if (rst_n) begin
        c_reverse: cover(phase_c == 3);
        c_homed:   cover(homed && !homed_q && pos_q > 2);
    end
endmodule

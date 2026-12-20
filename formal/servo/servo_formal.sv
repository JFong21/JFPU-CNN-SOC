// Formal harness for rtl/servo_pwm.sv (the sound tracker's pan servo). The solver drives the
// enable, target, step and end stops freely, changing them in any cycle. Small timebase:
// 3 clocks per microsecond and a 40 us period, so a whole period fits in the proof's reach;
// nothing in the logic depends on the sizes.
//
// Proved, after any history:
//   p_tick, p_us     the counters stay in range (the period is exactly PERIOD_US * TICK clocks)
//   p_hold           the pulse width changes only at a period start
//   p_step           and by at most `step` us when step is non-zero (no jerks)
//   p_toward         towards the clamped target, never past it (no overshoot, no oscillation)
//   p_reach          with step 0 it lands exactly on the clamped target
//   p_pwm_on, p_en   the pin is high only while us < cur and the output is on
//   p_rise           a pulse starts only at a period start (no runt in the middle)
//   p_moving         moving is exactly cur != the clamped target
module servo_formal (
    input logic        clk,
    input logic        rst_n,
    input logic        en,
    input logic [11:0] tgt,
    input logic [11:0] step,
    input logic [11:0] lo,
    input logic [11:0] hi
);
    localparam int TICK = 3, PER = 40;
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume(!rst_n);
    // pulses must fit the period: the real design has 600..2400 us in 20,000 us
    always @(*) assume(hi < 12'(PER) && lo < 12'(PER));

    logic [11:0] cur;
    logic        moving, tgl, pwm;
    servo_pwm #(.CLK_HZ (TICK * 1_000_000), .PERIOD_US (PER), .RESET_US (20)) dut (
        .clk, .rst_n, .en, .tgt, .step, .lo, .hi, .cur, .moving, .period_tgl (tgl), .pwm);

    logic [11:0] tc;
    always @(*) begin
        tc = tgt < lo ? lo : tgt;
        tc = tc > hi ? hi : tc;
    end

    logic        past_ok, wrap_q, pwm_q;
    logic [11:0] cur_q, tc_q, step_q;
    logic [5:0]  us_q;
    always @(posedge clk) begin
        past_ok <= rst_n && !init;
        wrap_q  <= dut.wrap;
        pwm_q   <= pwm;
        cur_q   <= cur;
        tc_q    <= tc;
        step_q  <= step;
        us_q    <= 6'(dut.us);
    end

    always @(*) begin
        if (rst_n && !init) begin
            p_tick: assert(dut.tick_cnt < TICK);
            p_us:   assert(dut.us < PER);
            p_moving: assert(moving == (cur != tc));
            if (past_ok) begin
                if (!wrap_q) p_hold: assert(cur == cur_q);
                if (wrap_q && step_q != 0) begin
                    p_step: assert((cur >= cur_q ? cur - cur_q : cur_q - cur) <= step_q);
                end
                if (wrap_q) begin
                    p_toward: assert(cur_q <= tc_q ? (cur >= cur_q && cur <= tc_q)
                                                   : (cur <= cur_q && cur >= tc_q));
                    if (step_q == 0) p_reach: assert(cur == tc_q);
                end
                // pwm is registered from last cycle's counter: high only for us < cur
                if (pwm) p_pwm_on: assert(us_q < 6'(cur) && !wrap_q);
                if (pwm && !pwm_q) p_rise: assert(us_q == 0);
            end
        end
    end

    // en is sampled at the period start: the pin is high only while that copy is on
    always @(*) if (rst_n && !init && past_ok && pwm) p_en: assert(dut.en_q);

    // not vacuous: a slew up and a slew down, and a pulse
    logic seen_up, seen_down;
    always @(posedge clk) begin
        if (!rst_n) begin seen_up <= 1'b0; seen_down <= 1'b0; end
        else if (dut.wrap) begin
            if (tc > cur && step != 0 && tc - cur > step) seen_up <= 1'b1;
            if (tc < cur && step != 0 && cur - tc > step && seen_up) seen_down <= 1'b1;
        end
    end
    always @(*) c_slew: cover(rst_n && seen_down);
    always @(*) c_pulse: cover(rst_n && pwm && cur > 3);
endmodule

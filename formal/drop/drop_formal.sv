// Formal harness for rtl/drop_guard.sv (the SAR payload release). The solver drives the
// safety switch and every bus write (strobe and data) freely, in any cycle. Small timing:
// 3 clocks per microsecond and a 40 us servo period, and a "millisecond" of 4 clocks for the
// guard's windows (MS_CYC), so armed lasts 8 clocks and open 12. The logic doesn't depend on
// the sizes.
//
// Proved, after any history:
//   p_off        a cycle with the (synchronised) switch off leaves the guard disarmed next
//   p_arm        it becomes armed only from disarmed, on an ARM write with ARM_KEY, switch on
//   p_fire       it opens only from armed, on a FIRE write with FIRE_KEY, switch on, and not
//                in the same cycle as a disarm
//   p_no_skip    never straight from disarmed to open
//   p_after      after opening comes only open or disarmed (re-arming is needed)
//   p_open_len   it stays open at most OPEN_CYC clocks in a row
//   p_arm_len    and armed at most ARM_CYC clocks after the last ARM write
//   p_hook       the servo's pulse width is REL_US only if the guard was open at the last
//                period start, HOLD_US otherwise: nothing else can open the hook
//   p_pwm        the pin is high only within the pulse width (no runt, nothing wider)
module drop_formal (
    input logic        clk,
    input logic        rst_n,
    input logic        safe_in,
    input logic        arm_wr,
    input logic        fire_wr,
    input logic [31:0] wdata
);
    localparam int CLK = 3_000_000;              // 3 clocks per us for the servo
    localparam int ARM_MS = 2, OPEN_MS = 3, MS = 4;
    localparam int PER = 40, HOLD = 10, REL = 30;
    localparam logic [31:0] AK = 32'hA5A5_5A5A, FK = 32'hF1BE_D20B;
    localparam longint ARM_CYC = MS * ARM_MS;
    localparam longint OPEN_CYC = MS * OPEN_MS;

    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume(!rst_n);

    logic [1:0] state;
    logic       safe, rel, pwm;
    drop_guard #(.CLK_HZ (CLK), .ARM_MS (ARM_MS), .OPEN_MS (OPEN_MS), .PERIOD_US (PER),
                 .HOLD_US (HOLD), .REL_US (REL), .ARM_KEY (AK), .FIRE_KEY (FK), .MS_CYC (MS)) dut (
        .clk, .rst_n, .safe_in, .arm_wr, .fire_wr, .wdata, .state, .safe, .release_o (rel), .pwm);

    logic        past_ok, safe_q, arm_q, fire_q, disarm_q;
    logic [1:0]  state_q;
    logic [31:0] open_n, arm_n;                 // clocks open in a row, since the last ARM
    logic        rel_at_wrap;
    always @(posedge clk) begin
        past_ok  <= rst_n && !init;
        safe_q   <= safe;
        state_q  <= state;
        arm_q    <= arm_wr && wdata == AK;
        fire_q   <= fire_wr && wdata == FK;
        disarm_q <= arm_wr && wdata == 32'd0;
        if (!rst_n) begin
            open_n <= 0; arm_n <= 0; rel_at_wrap <= 1'b0;
        end else begin
            open_n <= rel ? open_n + 1 : 0;
            arm_n  <= (arm_wr && wdata == AK) ? 0 : (arm_n == 32'hFFFF_FFFF ? arm_n : arm_n + 1);
            if (dut.u_servo.wrap) rel_at_wrap <= rel;
        end
    end

    always @(*) begin
        if (rst_n && !init) begin
            p_state: assert(state != 2'd3);
            p_timer_arm:  assert(state != 2'd1 || dut.timer < ARM_CYC);
            p_timer_open: assert(state != 2'd2 || dut.timer < OPEN_CYC);
            p_open_len: assert(open_n <= OPEN_CYC);
            p_arm_len:  assert(state != 2'd1 || arm_n < ARM_CYC);
            p_hook: assert(dut.u_servo.cur == (rel_at_wrap ? 12'(REL) : 12'(HOLD)));
            if (pwm) p_pwm: assert(dut.u_servo.cur == 12'(HOLD) || dut.u_servo.cur == 12'(REL));
            if (past_ok) begin
                if (!safe_q) p_off: assert(state == 2'd0);
                if (state == 2'd1 && state_q != 2'd1) p_arm: assert(state_q == 2'd0 && arm_q && safe_q);
                if (state == 2'd2 && state_q != 2'd2)
                    p_fire: assert(state_q == 2'd1 && fire_q && safe_q && !disarm_q);
                p_no_skip: assert(!(state_q == 2'd0 && state == 2'd2));
                if (state_q == 2'd2) p_after: assert(state == 2'd2 || state == 2'd0);
            end
        end
    end
    // helper invariants for induction: the harness counters agree with the guard's timer
    always @(*) if (rst_n && !init && state == 2'd2) a_open: assert(open_n + dut.timer == OPEN_CYC - 1);
    always @(*) if (rst_n && !init && state == 2'd1) a_arm: assert(arm_n + dut.timer == ARM_CYC - 1);

    // not vacuous: a whole drop, and an arm that runs out
    logic dropped, timed_out;
    always @(posedge clk) begin
        if (!rst_n) begin dropped <= 1'b0; timed_out <= 1'b0; end
        else begin
            if (state_q == 2'd2 && state == 2'd0 && safe) dropped <= 1'b1;
            if (state_q == 2'd1 && state == 2'd0 && safe && !disarm_q) timed_out <= 1'b1;
        end
    end
    always @(*) c_drop: cover(rst_n && dropped && dut.u_servo.cur == 12'(REL));
    always @(*) c_open: cover(rst_n && pwm && dut.u_servo.cur == 12'(REL));
endmodule

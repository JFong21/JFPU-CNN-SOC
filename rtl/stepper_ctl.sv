// Stepper motor pan drive: STEP/DIR pulses for a driver such as the TMC2209, with a trapezoid
// speed profile, homing on a switch, and hard soft-limits.
//
// Position, target and limits are in (micro)steps, signed. Speed is in steps per second and
// is exact: a phase accumulator adds `vel` every clock and a step falls due each time it
// passes CLK_HZ. Every 1/UPD_HZ seconds the speed changes by at most `acc`:
//
//   speed ^          ____________ vmax
//         |        /              \            accelerate while the stopping distance
//         |      /                  \          (v^2 / 2a) is shorter than the way left,
//         |    /                      \        then brake, arriving at ~acc steps/s and
//         +--/--------------------------\--->  stopping dead on the target step
//
// The stopping test is exact arithmetic, done over a few clocks after each update tick:
//   brake when (v + acc)^2 >= 2 * (acc * UPD_HZ) * |target - pos|
// A target change mid-move is fine: if it is now behind us, we brake to a stop, wait
// DIR_SETUP clocks with the new direction on the DIR pin, and start again the other way. If it
// is now closer than the stopping distance, we overshoot, brake, and come back: the motor only
// stops dead on the target at a crawl (at most twice the slowest speed, min(acc, vmax)), so it
// never has to stop from speed and lose steps. The one exception is a limit (or home_go, or en
// going low): a limit is a wall, and the step that would cross it is never sent.
// The braking test may want to stop short of the target at very low speeds; the speed never
// drops below that crawl while the target is still ahead, so a move always arrives.
//
// Guarantees (formal/stepper): pos moves by exactly one per step pulse, in the direction DIR
// showed for at least DIR_SETUP clocks; a step pulse is STEP_W clocks high and at least STEP_W
// low; outside homing no step ever takes pos outside [lim_lo, lim_hi]; the speed never
// exceeds what the pulse timing allows, only rises to at most vmax (as it was two clocks
// before), and never changes by more than acc per update.
//
// Homing (home_go): step towards home_dir at vhome, no ramp, until the home switch (2-FF
// synchronised) reads active; then stop, pos = 0, homed. After home_max steps without it:
// stop and set home_fail. The switch only says "pan angle 0, give or take whole turns", so
// fw/soundcam.h searches 100 degrees one way, then 187 the other. set_pos writes pos directly (when the speed is 0 and not homing; STAT moving may already be 1 for the new target), e.g. "this is 0". Afterwards it drives
// to tgt as usual: firmware sets tgt first.
module stepper_ctl #(
    parameter int CLK_HZ    = 100_000_000,
    parameter int UPD_HZ    = 1_000,
    parameter int STEP_W    = 200,           // clocks: 2 us at 100 MHz
    parameter int DIR_SETUP = 200
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               en,
    input  logic signed [31:0] tgt,
    input  logic        [19:0] vmax,          // steps/s
    input  logic        [15:0] acc,           // steps/s per update
    input  logic signed [31:0] lim_lo,
    input  logic signed [31:0] lim_hi,
    input  logic        [19:0] vhome,
    input  logic        [31:0] home_max,
    input  logic               home_go,       // one-clock pulse: start homing
    input  logic               home_dir,      // which way to search: 1 = towards +
    input  logic               set_pos,       // one-clock pulse: pos = set_val (ignored unless vel = 0 and not homing)
    input  logic signed [31:0] set_val,
    input  logic               home_in,       // the switch, active high, asynchronous
    output logic signed [31:0] pos,
    output logic        [19:0] vel,
    output logic               moving,
    output logic               homing,
    output logic               homed,
    output logic               home_fail,
    output logic               home_lvl,
    output logic               step,
    output logic               dir             // 1 = towards +
);
    localparam int VCAP = CLK_HZ / (2 * STEP_W);  // fastest step rate the pulse timing allows
    localparam int UPD  = CLK_HZ / UPD_HZ;
    localparam int PW   = $clog2(CLK_HZ) + 1;
    localparam int UW   = $clog2(UPD);

    // ---- inputs ----------------------------------------------------------------------------
    logic h1, h2;
    always_ff @(posedge clk) begin
        h1 <= home_in;
        h2 <= h1;
    end
    assign home_lvl = h2;

    // vmax, clamped to what the pulse timing allows. Registered, like tc below: it feeds the
    // speed update's compares and muxes. A new vmax counts a clock later: an update in that one
    // clock may still speed up to the old vmax, and the next update (1/UPD_HZ later) brakes, as
    // it would for any lowered vmax (formal p_vmax checks the vmax of two clocks before)
    logic [19:0] vlim;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) vlim <= '0;
        else        vlim <= vmax > 20'(VCAP) ? 20'(VCAP) : vmax;

    // the target, inside the limits. Registered: the clamp (two 32-bit compares) used to sit in
    // front of tc - pos, its absolute value and the braking multiply in one clock, the longest
    // path in the detector build (docs/learn/31-open-source-timing.md). A new target or limit
    // reaches tc a clock later; the step-limit check (ok, below) reads lim_lo/lim_hi directly,
    // so the walls are never late
    logic signed [31:0] tc;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)                tc <= '0;
        else if (tgt < lim_lo)     tc <= lim_lo;
        else if (tgt > lim_hi)     tc <= lim_hi;
        else                       tc <= tgt;
    end

    logic [31:0] hcnt;                        // steps taken while homing

    // ---- update tick and the braking test (3 clocks after each tick) -------------------------
    // tick: sample v + acc, |tc - pos| and acc; t1: (v + acc)^2 and acc * |tc - pos|;
    // t2: times 2 * UPD_HZ; t3: compare (below). One multiply per clock, none behind the subtract
    logic [UW-1:0] ucnt;
    logic          tick, t1, t2, t3;
    logic [20:0]   vn;                        // v + acc
    logic [41:0]   vv;
    logic [32:0]   arem_q;                    // |tc - pos| at the tick
    logic [15:0]   acc_q;                     // acc at the tick
    logic [49:0]   ar;
    logic [63:0]   rhs;
    logic signed [32:0] rem;                  // tc - pos, one bit wider
    logic [32:0]   arem;
    assign tick = ucnt == UW'(UPD - 1);
    assign rem  = 33'(tc) - 33'(pos);
    assign arem = rem[32] ? 33'(-rem) : 33'(rem);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ucnt <= '0; t1 <= 1'b0; t2 <= 1'b0; t3 <= 1'b0;
            vn <= '0; vv <= '0; arem_q <= '0; acc_q <= '0; ar <= '0; rhs <= '0;
        end else begin
            ucnt <= tick ? '0 : ucnt + 1'b1;
            t1 <= tick; t2 <= t1; t3 <= t2;
            if (tick) begin
                vn      <= 21'(vel) + 21'(acc);
                arem_q  <= arem;
                acc_q   <= acc;
            end
            if (t1) vv  <= 42'(vn) * 42'(vn);
            if (t1) ar  <= 50'(acc_q) * 50'(arem_q);
            if (t2) rhs <= 64'(ar) * 64'(2 * UPD_HZ);
        end
    end

    // ---- speed and direction ---------------------------------------------------------------
    logic [15:0] dhold;                       // clocks left before a step may follow a DIR change
    logic        stop_now;                    // a step just landed on the target / a limit
    logic        arrived, want_up;
    logic [19:0] vmin, vbrk;
    assign arrived = (tc == pos);
    assign want_up = !rem[32] && rem != 0;                  // the target is above us, now
    assign vmin    = 20'(acc) > vlim ? vlim : 20'(acc);     // the crawl
    assign vbrk    = vel > 20'(acc) ? vel - 20'(acc) : '0;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            vel <= '0; dir <= 1'b1; dhold <= '0; homing <= 1'b0; homed <= 1'b0; home_fail <= 1'b0;
        end else begin
            if (dhold != 0) dhold <= dhold - 1'b1;
            if (!en) begin
                vel <= '0;
                homing <= 1'b0;
            end else if (home_go) begin
                homing    <= 1'b1;
                homed     <= 1'b0;
                home_fail <= 1'b0;
                vel       <= '0;
                if (dir != home_dir) dhold <= 16'(DIR_SETUP);
                dir       <= home_dir;
            end else if (homing) begin
                if (h2 || hcnt >= home_max) begin
                    homing    <= 1'b0;
                    vel       <= '0;
                    homed     <= h2;
                    home_fail <= !h2;
                end else begin
                    vel <= vhome > 20'(VCAP) ? 20'(VCAP) : vhome;
                end
            end else if (stop_now) begin
                vel <= '0;
            end else if (t3) begin
                if (vel == '0) begin
                    if (!arrived) begin
                        if (dir != want_up) begin
                            dir   <= want_up;
                            dhold <= 16'(DIR_SETUP);
                        end
                        vel <= vmin;
                    end
                end else if (dir != want_up || arrived) begin
                    vel <= vbrk;                                      // brake to a stop
                end else if (64'(vv) >= rhs || vel > vlim) begin
                    vel <= vbrk < vmin ? vmin : vbrk;                 // brake, but keep coming
                end else begin
                    vel <= 21'(vel) + 21'(acc) > 21'(vlim) ? vlim : vel + 20'(acc);
                end
            end
        end
    end
    // moving also covers the update period a reversal (or a short creep) spends at speed 0
    // before setting off again
    assign moving = vel != '0 || homing || (en && !arrived);

    // ---- step pulses -----------------------------------------------------------------------
    logic [PW-1:0]   phase;
    logic [15:0]     wcnt;                    // pulse high / low timer
    logic            due, ok;
    logic signed [31:0] npos;
    assign due  = 33'(phase) + 33'(vel) >= 33'(CLK_HZ);
    assign npos = dir ? pos + 1 : pos - 1;
    // a step is allowed when the driver is on, the pin has been low long enough, DIR has settled (and isn't
    // about to change: home_go may turn it), and (outside homing) it doesn't leave the limits
    assign ok = en && wcnt == 0 && dhold == 0 && !step && !home_go &&
                (homing || (dir ? pos < lim_hi : pos > lim_lo));
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            phase <= '0; wcnt <= '0; step <= 1'b0; pos <= '0; hcnt <= '0; stop_now <= 1'b0;
        end else begin
            stop_now <= 1'b0;
            if (wcnt != 0) wcnt <= wcnt - 1'b1;
            if (step && wcnt == 0) begin              // end of the high time
                step <= 1'b0;
                wcnt <= 16'(STEP_W - 1);
            end
            if (vel == '0) begin
                phase <= '0;
            end else if (due) begin
                if (ok) begin
                    phase <= PW'(33'(phase) + 33'(vel) - 33'(CLK_HZ));
                    step  <= 1'b1;
                    wcnt  <= 16'(STEP_W - 1);
                    pos   <= npos;
                    if (homing) hcnt <= hcnt + 1'b1;
                    // landed on the target at a crawl, or on a limit: stop dead
                    if (!homing && ((npos == tc && 21'(vel) <= 21'(vmin) + 21'(vmin)) ||
                                    npos == (dir ? lim_hi : lim_lo))) stop_now <= 1'b1;
                end
                // not ok: hold the phase, the step goes out as soon as it is allowed
            end else begin
                phase <= phase + PW'(vel);
            end
            if (home_go) hcnt <= '0;
            if (homing && h2) pos <= '0;
            if (set_pos && vel == '0 && !homing) pos <= set_val;
        end
    end
endmodule

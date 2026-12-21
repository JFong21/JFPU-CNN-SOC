// Testbench top for rtl/stepper_ctl.sv (dv/tests/test_stepper.py).
//
// The clock is made here, and so is a model of the motor on the other end of STEP/DIR:
// `shaft` is where the motor really is (it starts wherever the test puts it, so homing has
// something to find) and moves one per rising STEP edge in the direction DIR showed. The
// home switch closes while shaft is within home_w of home_at (a hall sensor sees the magnet
// over a small arc). The monitors count protocol errors, which the
// test checks are zero:
//   e_setup   a STEP rise less than DIR_SETUP clocks after DIR changed
//   e_high    a STEP high time other than STEP_W clocks
//   e_low     a STEP low time shorter than STEP_W clocks (between pulses)
//   e_track   pos and shaft disagree (outside homing, after the shaft was lined up)
//   e_dv      the speed changed by more than acc between two update ticks
//   e_vmax    the speed rose to above vmax outside homing (a lower vmax mid-move brakes)
`timescale 1ns/1ps
module stepper_tb #(
    parameter int CLK_HZ    = 1_000_000,
    parameter int UPD_HZ    = 1_000,
    parameter int STEP_W    = 5,
    parameter int DIR_SETUP = 8
)(
    output logic               clk,
    input  logic               rst_n,
    input  logic               en,
    input  logic signed [31:0] tgt,
    input  logic        [19:0] vmax,
    input  logic        [15:0] acc,
    input  logic signed [31:0] lim_lo,
    input  logic signed [31:0] lim_hi,
    input  logic        [19:0] vhome,
    input  logic        [31:0] home_max,
    input  logic               home_go,
    input  logic               home_dir,
    input  logic               set_pos,
    input  logic signed [31:0] set_val,
    input  logic signed [31:0] shaft_set,      // shaft_load: put the motor here
    input  logic               shaft_load,
    input  logic signed [31:0] home_at,
    input  logic signed [31:0] home_w,
    input  logic               track_on,       // compare pos with shaft
    output logic signed [31:0] pos,
    output logic        [19:0] vel,
    output logic               moving,
    output logic               homing,
    output logic               homed,
    output logic               home_fail,
    output logic               home_lvl,
    output logic               step,
    output logic               dir,
    output logic signed [31:0] shaft,
    output int                 n_steps,
    output int                 e_setup,
    output int                 e_high,
    output int                 e_low,
    output int                 e_track,
    output int                 e_dv,
    output int                 e_vmax,
    output int                 vpeak           // the highest speed seen since the last load
);
    initial clk = 1'b0;
    always #5 clk = !clk;

    logic home_in;
    assign home_in = shaft >= home_at - home_w && shaft <= home_at + home_w;

    stepper_ctl #(.CLK_HZ(CLK_HZ), .UPD_HZ(UPD_HZ), .STEP_W(STEP_W), .DIR_SETUP(DIR_SETUP)) dut (.*);

    localparam int VCAP = CLK_HZ / (2 * STEP_W);
    logic step_q, dir_q;
    int   since_dir, hi_cnt, lo_cnt, first;
    logic [19:0] v_last;
    logic        t3_q;
    always_ff @(posedge clk) begin
      if (!rst_n) begin                       // each test starts with a reset: clean counters
        step_q <= 1'b0; dir_q <= 1'b1; since_dir <= 1000; hi_cnt <= 0; lo_cnt <= 0; first <= 1;
        n_steps <= 0; e_setup <= 0; e_high <= 0; e_low <= 0; e_track <= 0; e_dv <= 0;
        e_vmax <= 0; vpeak <= 0; v_last <= '0; t3_q <= 1'b0;
      end else begin
        step_q <= step;
        dir_q  <= dir;
        since_dir <= dir != dir_q ? 1 : since_dir + 1;
        if (step) hi_cnt <= hi_cnt + 1; else lo_cnt <= lo_cnt + 1;
        if (step && !step_q) begin
            n_steps <= n_steps + 1;
            shaft   <= dir ? shaft + 1 : shaft - 1;
            if (since_dir < DIR_SETUP) e_setup <= e_setup + 1;
            if (!first && lo_cnt < STEP_W) e_low <= e_low + 1;
            first  <= 0;
            hi_cnt <= 1;
        end
        if (!step && step_q) begin
            if (hi_cnt != STEP_W) e_high <= e_high + 1;
            lo_cnt <= 1;
        end
        if (shaft_load) begin
            shaft <= shaft_set;
            vpeak <= 0;
        end else if (32'(vel) > vpeak) vpeak <= 32'(vel);
        if (track_on && !homing && !step && !step_q && pos != shaft) e_track <= e_track + 1;
        if (!homing && vel > vmax && vel > v_last) e_vmax <= e_vmax + 1;
        // the speed may only change in the clocks after an update tick (or drop to 0)
        t3_q <= dut.t3;
        if (homing || t3_q || vel == 0 || v_last == 0) ;
        else if (vel != v_last) e_dv <= e_dv + 1;
        if (!homing && vel != 0 && v_last != 0 && (vel > v_last ? vel - v_last : v_last - vel) > 20'(acc))
            e_dv <= e_dv + 1;
        v_last <= vel;
      end
    end
    initial begin
        shaft = 0; n_steps = 0; e_setup = 0; e_high = 0; e_low = 0; e_track = 0; e_dv = 0;
        e_vmax = 0; vpeak = 0; first = 1; hi_cnt = 0; lo_cnt = 0; since_dir = 1000; v_last = 0;
    end
    // ---- crossed functional coverage (test_stepper.py xsampler -> dv/tb/fcov.py xstp:*) ------
    // Classified here from the RTL. Two channels, each toggling its strobe once per sample and
    // holding the sample in its code, {kind, a, b, c} in 4-bit fields:
    //   x_stb / x_code, kind 1, an input changed: a = event, b = the phase the drive was in on
    //                  the clock before the change (so the change can't classify itself)
    //   x_stb2 / x_code2, kind 2, a move that took at least one step ended:
    //                  a = why (0 on the target, 1 stopped at a limit short of it, 2 en went
    //                  low), b = DIR, c = {settings changed mid-move (no profile), vmax above
    //                  the pulse cap, reached vlim, no ramp (acc >= vlim)}
    //   x_stb2 / x_code2, kind 3, homing ended: a = 0 switch already closed, 1 found, 2
    //                  home_max ran out, 3 en went low; b = home_dir; c = started while moving
    //   phase: 0 IDLE, 1 TURN (stopped but moving: DIR setup or about to set off), 2 ACCEL,
    //          3 CRUISE (at vlim), 4 BRAKE, 5 CRAWL (at vmin, below vlim), 6 HOME
    //   event: 1 tgt ahead, beyond the stopping distance (or ahead of a stopped motor), 2 tgt
    //          behind, 3 tgt ahead but inside the stopping distance, 4 a limit moved, 5 en low,
    //          6 home_go, 7 set_pos, 8 vmax/acc changed
    logic        x_stb = 1'b0, x_stb2 = 1'b0;
    logic [15:0] x_code = '0, x_code2 = '0;
    logic        dhold_zero;
    assign dhold_zero = dut.dhold == 0;
    logic [19:0] x_vp;
    logic [1:0]  x_trend;                     // the last speed change: 1 up, 2 down
    logic signed [31:0] x_tgt, x_lo, x_hi, x_pos;
    logic        x_en, x_mv, x_hm, x_hgo_mv, x_reached, x_dir, x_vel0, x_step;
    logic        x_stepped, x_cap, x_flat, x_mixed;
    logic [19:0] x_vmax;
    logic [15:0] x_acc;
    logic [3:0]  x_ph, x_ph_q, x_ev;
    logic signed [33:0] x_rem;
    logic [33:0] x_arem;
    logic [63:0] x_dstop, x_dstop_q;
    logic signed [31:0] x_tc;
    always_comb begin
        // the phase now (test_stepper.py polls it); events use x_ph_q, the clock before's
        x_ph = homing ? 4'd6 : vel == 0 ? (moving ? 4'd1 : 4'd0) : vel == dut.vlim ? 4'd3 :
               vel == dut.vmin ? 4'd5 : x_trend == 2'd2 ? 4'd4 : 4'd2;
        x_tc = tgt < lim_lo ? lim_lo : tgt > lim_hi ? lim_hi : tgt;
        x_rem = 34'(x_tc) - 34'(x_pos);
        x_arem = x_rem < 0 ? 34'(-x_rem) : 34'(x_rem);
        x_dstop = acc == 0 ? '1 : (64'(vel) * 64'(vel)) / (64'(acc) * 64'(2 * UPD_HZ));
        x_ev = (x_rem > 0) != x_dir ? 4'd2 :
               (x_ph_q inside {4'd2, 4'd3, 4'd4, 4'd5} && 64'(x_arem) <= x_dstop_q) ? 4'd3 : 4'd1;
    end
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            x_vp <= '0; x_trend <= '0; x_mv <= 1'b0; x_hm <= 1'b0; x_reached <= 1'b0;
            x_hgo_mv <= 1'b0; x_ph_q <= '0; x_stepped <= 1'b0; x_mixed <= 1'b0; x_step <= 1'b0;
        end else begin
            x_vp <= vel;
            if (vel != x_vp) x_trend <= vel > x_vp ? 2'd1 : 2'd2;
            x_mv <= moving; x_hm <= homing; x_ph_q <= x_ph; x_step <= step;
            // what a move did, from the clock it started
            if (!x_mv && moving) begin
                x_reached <= 1'b0; x_stepped <= 1'b0; x_mixed <= 1'b0;
                x_cap <= vmax > 20'(VCAP); x_flat <= 20'(acc) >= dut.vlim;
            end else begin
                if (vel != 0 && vel == dut.vlim) x_reached <= 1'b1;
                if (step && !x_step) x_stepped <= 1'b1;
                if ((vmax > 20'(VCAP)) != x_cap || (20'(acc) >= dut.vlim) != x_flat) x_mixed <= 1'b1;
            end
            if (home_go) x_hgo_mv <= moving && !homing;
            // channel 1: input events, most important first (the tests change one at a time)
            if (home_go) begin
                x_code <= {4'd1, 4'd6, x_ph_q, 4'd0}; x_stb <= !x_stb;
            end else if (!en && x_en) begin
                x_code <= {4'd1, 4'd5, x_ph_q, 4'd0}; x_stb <= !x_stb;
            end else if (set_pos) begin
                x_code <= {4'd1, 4'd7, x_ph_q, 4'd0}; x_stb <= !x_stb;
            end else if (tgt != x_tgt && x_tc != x_pos) begin
                x_code <= {4'd1, x_ev, x_ph_q, 4'd0}; x_stb <= !x_stb;
            end else if (lim_lo != x_lo || lim_hi != x_hi) begin
                x_code <= {4'd1, 4'd4, x_ph_q, 4'd0}; x_stb <= !x_stb;
            end else if (vmax != x_vmax || acc != x_acc) begin
                x_code <= {4'd1, 4'd8, x_ph_q, 4'd0}; x_stb <= !x_stb;
            end
            // channel 2: the end of a homing search, or of a move that stepped
            if (x_hm && !homing) begin
                x_code2 <= {4'd3, !en ? 4'd3 : homed ? (dut.hcnt == 0 ? 4'd0 : 4'd1) : 4'd2,
                            3'd0, dir, 3'd0, x_hgo_mv};
                x_stb2 <= !x_stb2;
            end else if (x_mv && !moving && !x_hm && x_stepped) begin
                x_code2 <= {4'd2, !en ? 4'd2 : pos == tgt ? 4'd0 : 4'd1, 3'd0, dir,
                            x_mixed, x_cap, x_reached, x_flat};
                x_stb2 <= !x_stb2;
            end
        end
        x_tgt <= tgt; x_lo <= lim_lo; x_hi <= lim_hi; x_en <= en; x_vmax <= vmax; x_acc <= acc;
        x_pos <= pos; x_dir <= dir; x_dstop_q <= x_dstop;
    end
endmodule

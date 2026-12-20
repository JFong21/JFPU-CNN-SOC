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
endmodule

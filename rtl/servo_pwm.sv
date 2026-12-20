// Hobby-servo PWM with a hardware slew limit and end stops.
//
// A hobby servo (SG90, MG90S, ...) reads the width of a pulse repeated every 20 ms: about
// 1500 us is the middle, 500..2500 us the ends (about -90..+90 degrees for a 180-degree servo).
//
// Every period, at the moment the pulse would start, the output width `cur` takes one step
// towards the target `tgt`: at most `step` us (0 = jump straight there). So firmware can write
// any target at any time and the camera still swings smoothly, and the width never changes
// in the middle of a pulse. The target is clamped to [lo, hi] first, which keeps the horn off
// the mechanical stops whatever firmware writes (if lo > hi, hi wins).
//
//   period:   |<--------------------------- PERIOD_US ------------------------->|
//   pwm:      ‾‾‾‾‾‾‾‾\_______________________________________________________/‾‾‾‾
//             |<-cur->|                                                       ^ cur steps here
//
// `en` is also sampled at the period start, so turning the output on or off never makes a
// runt pulse. With en low the line stays low: the servo stops holding its position.
module servo_pwm #(
    parameter int CLK_HZ    = 100_000_000,
    parameter int PERIOD_US = 20_000,
    parameter int RESET_US  = 1_500
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        en,
    input  logic [11:0] tgt,          // target pulse width, us
    input  logic [11:0] step,         // max change per period, us; 0 = no limit
    input  logic [11:0] lo,           // clamp, us
    input  logic [11:0] hi,
    output logic [11:0] cur,          // the width being sent, us
    output logic        moving,       // cur hasn't reached the clamped target yet
    output logic        period_tgl,   // toggles at every period start
    output logic        pwm
);
    localparam int TICK = CLK_HZ / 1_000_000;        // clocks per microsecond
    localparam int TW   = $clog2(TICK + 1);
    localparam int UW   = $clog2(PERIOD_US + 1);

    logic [TW-1:0] tick_cnt;
    logic [UW-1:0] us;
    logic          tick, wrap, en_q;
    assign tick = tick_cnt == TW'(TICK - 1);
    assign wrap = tick && us == UW'(PERIOD_US - 1);

    logic [11:0] tgt_c;
    always_comb begin
        tgt_c = tgt < lo ? lo : tgt;
        tgt_c = tgt_c > hi ? hi : tgt_c;
    end
    assign moving = cur != tgt_c;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tick_cnt   <= '0;
            us         <= '0;
            cur        <= 12'(RESET_US);
            en_q       <= 1'b0;
            period_tgl <= 1'b0;
            pwm        <= 1'b0;
        end else begin
            tick_cnt <= tick ? '0 : tick_cnt + 1'b1;
            if (tick) us <= wrap ? '0 : us + 1'b1;
            if (wrap) begin
                en_q       <= en;
                period_tgl <= !period_tgl;
                if (step == '0)              cur <= tgt_c;
                else if (cur < tgt_c)        cur <= (tgt_c - cur > step) ? cur + step : tgt_c;
                else if (cur > tgt_c)        cur <= (cur - tgt_c > step) ? cur - step : tgt_c;
            end
            // high for microseconds 0 .. cur-1 of the period
            pwm <= en_q && (UW'(us) < UW'(cur)) && !wrap;
        end
    end
endmodule

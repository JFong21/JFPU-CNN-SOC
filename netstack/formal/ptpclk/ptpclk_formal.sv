// Formal harness for ptp_clock, the board's PTP time. For any rate, any step and any start:
//   p_ns      ns stays below 1e9 (the fold is always enough)
//   p_total   seconds x 1e9 + ns.frac goes up by exactly the increment (20 ns + rate) plus the
//             step: the fold never loses or invents time, and the seconds only move with it
//   p_pps     pps is high exactly the clock t_now the seconds went up by themselves (no step)
// Covers: a plain second wrap, a step that borrows a second, one that carries.
module ptpclk_formal (
    input logic               clk,
    input logic               rst_n,
    input logic signed [31:0] rate,
    input logic               step,
    input logic        [47:0] step_sec,
    input logic signed [31:0] step_ns
);
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume (!rst_n);
    always @(*) assume (step_ns <= 32'sd500_000_000 && step_ns >= -32'sd500_000_000);

    logic [47:0] time_sec;
    logic [31:0] time_ns, time_frac;
    logic        pps;
    ptp_clock dut (.clk, .rst_n, .rate, .step, .step_sec, .step_ns, .time_sec, .time_ns,
                   .time_frac, .pps);

    // last clock's state and inputs
    logic        q_v, q_step;
    logic [47:0] q_sec, q_ssec;
    logic [31:0] q_ns, q_frac;
    logic signed [31:0] q_rate, q_sns;
    always_ff @(posedge clk) begin
        q_v <= rst_n;
        q_sec <= time_sec; q_ns <= time_ns; q_frac <= time_frac;
        q_rate <= rate; q_step <= step; q_ssec <= step_sec; q_sns <= step_ns;
    end

    localparam logic signed [67:0] SEC = 68'sd1_000_000_000 <<< 32;
    logic [47:0]        dsec;            // seconds moved, beyond the step's own
    logic signed [67:0] t_was, t_now, want;
    assign dsec   = time_sec - q_sec - (q_step ? q_ssec : 48'd0);
    assign t_was = $signed({4'd0, q_ns, q_frac});
    assign t_now  = $signed({4'd0, time_ns, time_frac});
    assign want   = t_was + (68'sd20 <<< 32) + 68'(q_rate) + (q_step ? (68'(q_sns) <<< 32) : 68'sd0);

    always @(*) if (!init && rst_n) begin
        p_ns: assert (time_ns < 32'd1_000_000_000);
        if (q_v) begin
            p_total: assert ((dsec == 48'd0 && t_now == want) ||
                             (dsec == 48'd1 && t_now + SEC == want) ||
                             (dsec == 48'hFFFF_FFFF_FFFF && t_now - SEC == want));
            p_pps: assert (pps == (!q_step && dsec == 48'd1));
        end
    end
    always @(*) if (!init && rst_n && q_v) begin
        c_wrap:   cover (pps);
        c_borrow: cover (q_step && dsec == 48'hFFFF_FFFF_FFFF);
        c_carry:  cover (q_step && dsec == 48'd1);
    end
endmodule

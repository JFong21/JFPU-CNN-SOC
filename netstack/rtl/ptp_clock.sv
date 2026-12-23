// The board's PTP hardware clock (a "PHC"): seconds and nanoseconds, the same format PTP sends
// (48-bit seconds, 32-bit nanoseconds below 10^9), counted on the 50 MHz RMII clock.
//
// Every clock the time goes up by NOMINAL_NS plus a signed rate correction, rate, in units of
// 2^-32 ns per clock. One part per billion of 50 MHz is 20 ns x 1e-9 = 2e-8 ns per clock, so
// 1 ppb = 2e-8 x 2^32 = 85.9 units: the servo (ptp_slave) works directly in these units. The
// fraction below 1 ns is kept, so a rate of +0.5 ppb is not lost to rounding.
//
// step adds a signed amount on top (once, at the clock it's high): step_sec seconds (any
// 48-bit two's complement value) and step_ns nanoseconds, |step_ns| <= 5 x 10^8. That is
// how the servo jumps the clock to the master's time at the start, and how it removes a big
// offset later. The result is folded back into 0 <= ns < 10^9 with one borrow or carry,
// which is always enough (formal/ptpclk proves it).
//
// time_* is the time at the last rising edge: sample it on a clock edge and you get the time
// of the edge before, 20 ns earlier. rmii_rx and rmii_tx account for that (see sfd/sfd_tx).
module ptp_clock #(
    parameter int NOMINAL_NS = 20                // ns per clock at rate 0: 50 MHz
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic signed [31:0] rate,             // 2^-32 ns per clock (85.9 = 1 ppb)
    input  logic               step,
    input  logic        [47:0] step_sec,         // two's complement
    input  logic signed [31:0] step_ns,          // -5e8 <= step_ns <= 5e8
    output logic        [47:0] time_sec,
    output logic        [31:0] time_ns,          // 0 .. 999_999_999
    output logic        [31:0] time_frac,        // 2^-32 ns
    output logic               pps               // pulse: the second just went up
);
    localparam logic signed [33:0] BILLION = 34'sd1_000_000_000;

    // ns + fraction as one signed fixed-point number: 34 integer bits hold -5e8 .. 1.5e9 + 21,
    // so one carry or borrow brings it back to 0 .. 1e9
    logic signed [65:0] acc, inc;
    /* verilator lint_off UNUSEDSIGNAL */
    logic signed [65:0] nsf;             // 0 .. 1e9 after the fold: the top bits are 0
    /* verilator lint_on UNUSEDSIGNAL */
    logic signed [33:0] ns_new;
    logic        [47:0] sec_new;
    logic               carry, borrow;

    assign inc    = (66'(NOMINAL_NS) <<< 32) + 66'(rate);
    assign acc    = $signed({2'b00, time_ns, time_frac}) + inc +
                    (step ? (66'(step_ns) <<< 32) : 66'sd0);
    assign ns_new = acc[65:32];
    assign carry  = ns_new >= BILLION;
    assign borrow = ns_new < 0;
    always_comb begin
        nsf     = acc;
        sec_new = time_sec + (step ? step_sec : 48'd0);
        if (carry) begin
            nsf     = acc - (66'(BILLION) <<< 32);
            sec_new = sec_new + 48'd1;
        end else if (borrow) begin
            nsf     = acc + (66'(BILLION) <<< 32);
            sec_new = sec_new - 48'd1;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            time_sec <= '0; time_ns <= '0; time_frac <= '0; pps <= 1'b0;
        end else begin
            time_sec  <= sec_new;
            time_ns   <= nsf[63:32];
            time_frac <= nsf[31:0];
            pps       <= carry && !step;
        end
    end
endmodule

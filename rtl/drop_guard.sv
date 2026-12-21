// Payload release (a flotation ring, a radio, a water bottle) with a hardware interlock, so no
// single firmware bug, stray bus write or radio glitch can drop something on a person.
//
// The release servo is driven only from here, at one of two fixed pulse widths (HOLD_US,
// REL_US: parameters, not registers, so software can't move the "hold" position to "open").
// Opening takes three things, in order:
//   1. the safety switch closed (`safe`, a physical switch the crew flips before flight;
//      opening it at any moment closes the hook and disarms)
//   2. an ARM write carrying ARM_KEY; the guard stays armed for ARM_MS
//   3. a FIRE write carrying FIRE_KEY while armed
// The hook then opens for OPEN_MS and closes again, and the guard is disarmed: the next drop
// needs a new ARM. Writing 0 to ARM disarms (and closes the hook if it's open). Anything else
// written is ignored. formal/drop/ proves these rules.
//
//   state: 0 safe/disarmed, 1 armed, 2 releasing
module drop_guard #(
    parameter int          CLK_HZ    = 100_000_000,
    parameter int          ARM_MS    = 10_000,
    parameter int          OPEN_MS   = 1_500,
    parameter int          PERIOD_US = 20_000,
    parameter int          HOLD_US   = 1_000,
    parameter int          REL_US    = 2_000,
    parameter logic [31:0] ARM_KEY   = 32'hA5A5_5A5A,
    parameter logic [31:0] FIRE_KEY  = 32'hF1BE_D20B,
    parameter longint      MS_CYC    = longint'(CLK_HZ) / 1000   // clocks per ms (formal: fewer)
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        safe_in,          // asynchronous: 1 = the safety switch allows a drop
    input  logic        arm_wr,
    input  logic        fire_wr,
    input  logic [31:0] wdata,
    output logic [1:0]  state,
    output logic        safe,             // safe_in after two flops
    output logic        release_o,        // the hook is commanded open
    output logic        pwm
);
    localparam longint ARM_CYC  = MS_CYC * ARM_MS;
    localparam longint OPEN_CYC = MS_CYC * OPEN_MS;
    localparam int     TW = $clog2((ARM_CYC > OPEN_CYC ? ARM_CYC : OPEN_CYC) + 1);

    logic s1;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin s1 <= 1'b0; safe <= 1'b0; end
        else begin s1 <= safe_in; safe <= s1; end
    end

    logic [TW-1:0] timer;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= 2'd0;
            timer <= '0;
        end else if (!safe || (arm_wr && wdata == 32'd0)) begin
            state <= 2'd0;
            timer <= '0;
        end else begin
            case (state)
            2'd0: if (arm_wr && wdata == ARM_KEY) begin
                state <= 2'd1;
                timer <= TW'(ARM_CYC - 1);
            end
            2'd1: if (fire_wr && wdata == FIRE_KEY) begin
                state <= 2'd2;
                timer <= TW'(OPEN_CYC - 1);
            end else if (timer == '0) begin
                state <= 2'd0;
            end else begin
                timer <= timer - 1'b1;
                if (arm_wr && wdata == ARM_KEY) timer <= TW'(ARM_CYC - 1);   // re-arm: a fresh window
            end
            2'd2: if (timer == '0) state <= 2'd0;
                  else timer <= timer - 1'b1;
            default: state <= 2'd0;
            endcase
        end
    end

    assign release_o = state == 2'd2;

    servo_pwm #(.CLK_HZ (CLK_HZ), .PERIOD_US (PERIOD_US), .RESET_US (HOLD_US)) u_servo (
        .clk, .rst_n, .en (1'b1),
        .tgt  (release_o ? 12'(REL_US) : 12'(HOLD_US)),
        .step (12'd0),
        .lo   (12'(HOLD_US < REL_US ? HOLD_US : REL_US)),
        .hi   (12'(HOLD_US < REL_US ? REL_US : HOLD_US)),
        .cur (), .moving (), .period_tgl (), .pwm
    );
endmodule

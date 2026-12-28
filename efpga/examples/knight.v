// A light that runs back and forth along the 16 LEDs. SW3..0 set the speed (higher = slower),
// BTNC freezes it.
module knight (
    input  wire        clk,
    input  wire [3:0]  speed,
    input  wire        hold,
    output reg  [15:0] led = 16'h0001
);
    reg [15:0] tick = 16'd0;
    reg        left = 1'b1;
    wire       step = tick[speed];     // a step every 2^(speed+1) clocks
    reg        step_q = 1'b0;
    always @(posedge clk) begin
        tick   <= tick + 16'd1;
        step_q <= step;
        if (step && !step_q && !hold) begin
            if (left) begin
                led <= led << 1;
                if (led[14]) left <= 1'b0;
            end else begin
                led <= led >> 1;
                if (led[1]) left <= 1'b1;
            end
        end
    end
endmodule

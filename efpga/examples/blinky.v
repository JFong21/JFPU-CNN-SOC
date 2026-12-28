// Blinky: a counter on the LEDs. SW0 pauses it, BTNC clears it.
module blinky #(parameter WIDTH = 20) (
    input  wire       clk,
    input  wire       pause,
    input  wire       clear,
    output wire [7:0] led
);
    reg [WIDTH-1:0] cnt = 0;
    always @(posedge clk)
        if (clear)       cnt <= 0;
        else if (!pause) cnt <= cnt + 1'b1;
    assign led = cnt[WIDTH-1:WIDTH-8];
endmodule

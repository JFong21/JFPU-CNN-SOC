// A combination lock. Set the switches to a digit and press BTNC to enter it; the right four
// digits in a row (3, 1, 4, 1) open it (LED15). A wrong digit starts over and shows on LED14;
// three wrong codes lock it out until BTNU. LED3..0 show how many digits are right so far.
module lock (
    input  wire       clk,
    input  wire [3:0] digit,
    input  wire       enter,
    input  wire       reset,
    output wire [3:0] progress,
    output wire       wrong,
    output wire       open,
    output wire       locked
);
    localparam [15:0] CODE = 16'h3141;
    reg [2:0] pos = 3'd0;       // digits matched
    reg [1:0] fails = 2'd0;
    reg       wrong_r = 1'b0, enter_q = 1'b0;
    wire      press = enter && !enter_q;
    wire [3:0] want = CODE[15 - 4 * pos -: 4];
    always @(posedge clk) begin
        enter_q <= enter;
        if (reset) begin
            pos <= 3'd0; fails <= 2'd0; wrong_r <= 1'b0;
        end else if (press && fails != 2'd3 && pos != 3'd4) begin
            if (digit == want) begin
                pos <= pos + 3'd1; wrong_r <= 1'b0;
            end else begin
                pos <= 3'd0; wrong_r <= 1'b1; fails <= fails + 2'd1;
            end
        end
    end
    assign progress = (4'b1 << pos) - 4'd1;
    assign wrong    = wrong_r;
    assign open     = pos == 3'd4;
    assign locked   = fails == 2'd3;
endmodule

// A 16-bit hex counter on four digits of the 7-segment display. Each press of BTNU adds one,
// BTND subtracts one, BTNC clears; with SW0 up it counts by itself. The digits share the segment
// pins: one digit's anode is on at a time and they take turns fast enough to look steady.
module hexcount #(parameter REFRESH = 10, parameter AUTO = 16) (
    input  wire       clk,
    input  wire       up, down, clear, run,
    output reg  [3:0] an  = 4'b1110,          // active low
    output reg  [6:0] seg = 7'b1111111        // CG..CA, active low
);
    reg [15:0] count = 16'd0;
    reg [REFRESH-1:0] ref_cnt = 0;
    reg [AUTO-1:0] auto_cnt = 0;
    reg up_q = 1'b0, down_q = 1'b0;
    always @(posedge clk) begin
        up_q <= up; down_q <= down;
        auto_cnt <= auto_cnt + 1'b1;
        if (clear)                                   count <= 16'd0;
        else if ((up && !up_q) || (run && &auto_cnt)) count <= count + 16'd1;
        else if (down && !down_q)                    count <= count - 16'd1;
    end
    // digit scan
    wire [1:0] digit = ref_cnt[REFRESH-1:REFRESH-2];
    wire [3:0] nib = count >> {digit, 2'b00};     // the digit's 4 bits of the count
    reg [6:0] g;
    always_comb
        case (nib)       // gfedcba, 1 = lit
            4'h0: g = 7'b0111111; 4'h1: g = 7'b0000110; 4'h2: g = 7'b1011011; 4'h3: g = 7'b1001111;
            4'h4: g = 7'b1100110; 4'h5: g = 7'b1101101; 4'h6: g = 7'b1111101; 4'h7: g = 7'b0000111;
            4'h8: g = 7'b1111111; 4'h9: g = 7'b1101111; 4'hA: g = 7'b1110111; 4'hB: g = 7'b1111100;
            4'hC: g = 7'b0111001; 4'hD: g = 7'b1011110; 4'hE: g = 7'b1111001; default: g = 7'b1110001;
        endcase
    always @(posedge clk) begin
        ref_cnt <= ref_cnt + 1'b1;
        an  <= ~(4'b0001 << digit);
        seg <= ~g;
    end
endmodule

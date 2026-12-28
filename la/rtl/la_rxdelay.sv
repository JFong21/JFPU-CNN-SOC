// The design's receive line, delayed by 10 bit times with serial breaks taken out.
//
// A UART byte holds the line low for at most 9 bit times (start bit + eight 0 bits); a break,
// which la_link uses to take the line, holds it low for 20 or more. With the line delayed by
// D = 10 bit times, every low stretch is already known to be shorter or longer than D when its
// start comes out: a longer one is a break and the output stays high through it, so the
// design's receiver never sees the break at all. Bytes come out unchanged, 10 bit times late.
// Edges are kept as time stamps in a 16-entry FIFO (a UART line has at most 11 edges in D).
module la_rxdelay #(parameter int DIV = 100) (
    input  logic clk,
    input  logic rst_n,
    input  logic rxd,            // synchronized by the caller
    output logic rxd_d
);
    localparam int D  = 10 * DIV;
    localparam int TW = $clog2(D + 1) + 1;
    logic [TW-1:0] t;
    logic [TW-1:0] q [16];
    logic [4:0]    wp, rp;
    logic          last, sup;
    wire  [4:0]    used = wp - rp;
    wire           due  = used != 5'd0 && (t - q[rp[3:0]]) == TW'(D);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            t <= '0; wp <= '0; rp <= '0; last <= 1'b1; sup <= 1'b0; rxd_d <= 1'b1;
        end else begin
            t <= t + 1'b1;
            if (rxd != last && used != 5'd16) begin q[wp[3:0]] <= t; wp <= wp + 1'b1; last <= rxd; end
            if (due) begin
                rp <= rp + 1'b1;
                if (sup) sup <= 1'b0;                        // the break's end: stay high
                else if (rxd_d && used == 5'd1 && !last) sup <= 1'b1;   // still low after D: a break
                else rxd_d <= !rxd_d;
            end
        end
    end
endmodule

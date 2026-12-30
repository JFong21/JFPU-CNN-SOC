// 7-segment display: the inflow speed on the left four digits and tau on the right four, both
// with three decimals ("0.100 0.540"). Segments and anodes active low; each digit is lit for
// 2^(REF-3) clocks in turn.
module wt_seg #(parameter int REF = 17) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [15:0] left_bcd,
    input  logic [15:0] right_bcd,
    output logic [6:0]  seg,               // {g, f, e, d, c, b, a}
    output logic        dp,
    output logic [7:0]  an
);
    function automatic logic [6:0] hex7(input logic [3:0] v);
        case (v)
            4'd0: return 7'h3F; 4'd1: return 7'h06; 4'd2: return 7'h5B; 4'd3: return 7'h4F;
            4'd4: return 7'h66; 4'd5: return 7'h6D; 4'd6: return 7'h7D; 4'd7: return 7'h07;
            4'd8: return 7'h7F; 4'd9: return 7'h6F;
            default: return 7'h00;
        endcase
    endfunction
    logic [REF-1:0] cnt;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) cnt <= '0; else cnt <= cnt + 1'b1;
    wire [2:0] dsel = cnt[REF-1 -: 3];
    wire [31:0] digits = {left_bcd, right_bcd};
    always_comb begin
        seg = ~hex7(digits[4 * dsel +: 4]);
        dp  = !(dsel == 3'd3 || dsel == 3'd7);
        an  = ~(8'd1 << dsel);
    end
endmodule

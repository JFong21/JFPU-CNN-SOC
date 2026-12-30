// 7-segment display: an 8-digit decimal number (BCD in), leading zeros blank. Segments and anodes
// active low; each digit is lit for 2^(REF-3) clocks in turn.
module sat_seg #(parameter int REF = 17) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [31:0] bcd,
    output logic [6:0]  seg,               // {g, f, e, d, c, b, a}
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
    wire [3:0] v = bcd[4 * dsel +: 4];
    wire blank = dsel != '0 && (bcd >> (4 * dsel)) == '0;
    assign seg = blank ? 7'h7F : ~hex7(v);
    assign an  = ~(8'd1 << dsel);
endmodule

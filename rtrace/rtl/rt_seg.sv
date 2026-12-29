// 7-segment display: frames per second on the left two digits, the last frame's render time
// in milliseconds (one decimal) on the right four, e.g. "30    23.4". Both come in as BCD.
// Segments and anodes active low; each digit is lit for 2^(REF-3) clocks in turn.
module rt_seg #(parameter int REF = 17) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [7:0]  fps_bcd,
    input  logic [15:0] ms_bcd,            // tenths of a millisecond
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
    always_comb begin
        logic [3:0] v;
        logic blank;
        v = 4'd0;
        blank = 1'b1;
        dp = 1'b1;
        case (dsel)
            3'd0: begin v = ms_bcd[3:0];   blank = 1'b0; end
            3'd1: begin v = ms_bcd[7:4];   blank = 1'b0; dp = 1'b0; end
            3'd2: begin v = ms_bcd[11:8];  blank = ms_bcd[15:8] == 8'd0; end
            3'd3: begin v = ms_bcd[15:12]; blank = ms_bcd[15:12] == 4'd0; end
            3'd6: begin v = fps_bcd[3:0];  blank = 1'b0; end
            3'd7: begin v = fps_bcd[7:4];  blank = fps_bcd[7:4] == 4'd0; end
            default: ;
        endcase
        seg = blank ? 7'h7F : ~hex7(v);
        an  = ~(8'd1 << dsel);
    end
endmodule

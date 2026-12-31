// 7-segment display: two numbers in decimal, four digits each (left: a, right: b; 9999 at most),
// or one 32-bit number in hex (hex = 1). The decimal digits come from a shift-and-add-3
// converter that redoes both numbers over and over (16 clocks each). Segments and anodes active low;
// each digit is lit for 2^(REF-3) clocks in turn.
module gx_seg #(parameter int REF = 17) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [13:0] a,
    input  logic [13:0] b,
    input  logic        hex,
    input  logic [31:0] hv,
    output logic [6:0]  seg,               // {g, f, e, d, c, b, a}, active low
    output logic [7:0]  an
);
    // binary -> BCD, one number at a time
    logic        which;
    logic [4:0]  k;
    logic [13:0] sh;
    logic [15:0] bcd, da, db;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            which <= 1'b0; k <= '0; sh <= '0; bcd <= '0; da <= '0; db <= '0;
        end else if (k == 5'd0) begin
            sh <= which ? ((b > 14'd9999) ? 14'd9999 : b) : ((a > 14'd9999) ? 14'd9999 : a);
            bcd <= '0; k <= 5'd1;
        end else if (k <= 5'd14) begin
            automatic logic [15:0] t = bcd;
            for (int d = 0; d < 4; d++) if (t[4*d +: 4] >= 4'd5) t[4*d +: 4] = t[4*d +: 4] + 4'd3;
            bcd <= {t[14:0], sh[13]};
            sh <= {sh[12:0], 1'b0};
            k <= k + 1'b1;
        end else begin
            if (which) db <= bcd; else da <= bcd;
            which <= !which; k <= '0;
        end
    end
    function automatic logic [6:0] hex7(input logic [3:0] v);
        case (v)
            4'h0: return 7'h3F; 4'h1: return 7'h06; 4'h2: return 7'h5B; 4'h3: return 7'h4F;
            4'h4: return 7'h66; 4'h5: return 7'h6D; 4'h6: return 7'h7D; 4'h7: return 7'h07;
            4'h8: return 7'h7F; 4'h9: return 7'h6F; 4'hA: return 7'h77; 4'hB: return 7'h7C;
            4'hC: return 7'h39; 4'hD: return 7'h5E; 4'hE: return 7'h79; default: return 7'h71;
        endcase
    endfunction
    logic [REF-1:0] cnt;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) cnt <= '0; else cnt <= cnt + 1'b1;
    wire [2:0] dsel = cnt[REF-1 -: 3];
    wire [31:0] shown = hex ? hv : {da, db};
    always_ff @(posedge clk) begin
        seg <= ~hex7(shown[4*dsel +: 4]);
        an  <= ~(8'd1 << dsel);
    end
endmodule

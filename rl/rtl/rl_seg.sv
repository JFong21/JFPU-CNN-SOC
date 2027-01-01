// 7-segment display: eight digits (d[31:28] leftmost), blank[i] turns digit i (0 = rightmost) off.
// Segments and anodes active low; each digit is lit for 2^(REF-3) clocks in turn. 0..F shapes.
module rl_seg #(parameter int REF = 17) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [31:0] d,
    input  logic [7:0]  blank,
    output logic [6:0]  seg,               // {g, f, e, d, c, b, a}
    output logic [7:0]  an
);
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
    wire [2:0] i = cnt[REF-1 -: 3];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin seg <= 7'h7F; an <= 8'hFF; end
        else begin
            seg <= blank[i] ? 7'h7F : ~hex7(d[4 * i +: 4]);
            an  <= ~(8'd1 << i);
        end
    end
endmodule

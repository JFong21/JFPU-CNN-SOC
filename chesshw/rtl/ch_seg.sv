// 7-segment display: search depth on the left two digits, kilo-nodes per second of the last
// search on the right five (leading zeros blank). Segments and anodes active low; each digit
// is lit for 2^(REF-3) clocks in turn.
module ch_seg #(parameter int REF = 17) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [7:0]  depth_bcd,
    input  logic [19:0] knps_bcd,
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
    always_comb begin
        logic [3:0] v;
        logic blank;
        v = 4'd0;
        blank = 1'b1;
        case (dsel)
            3'd0: begin v = knps_bcd[3:0];   blank = 1'b0; end
            3'd1: begin v = knps_bcd[7:4];   blank = knps_bcd[19:4] == 16'd0; end
            3'd2: begin v = knps_bcd[11:8];  blank = knps_bcd[19:8] == 12'd0; end
            3'd3: begin v = knps_bcd[15:12]; blank = knps_bcd[19:12] == 8'd0; end
            3'd4: begin v = knps_bcd[19:16]; blank = knps_bcd[19:16] == 4'd0; end
            3'd6: begin v = depth_bcd[3:0];  blank = 1'b0; end
            3'd7: begin v = depth_bcd[7:4];  blank = depth_bcd[7:4] == 4'd0; end
            default: ;
        endcase
        seg = blank ? 7'h7F : ~hex7(v);
        an  = ~(8'd1 << dsel);
    end
endmodule

// VGA 640 x 480 at 60 Hz (a pixel every other 50 MHz clock), all text: 80 x 30 cells of 8 x 16 (the
// 8 x 8 font, lines doubled). A cell shows the text memory's character (written by mk_text) if it
// has one, else the fixed text (mk_static); its class picks the colour (mk_col).
// model/mk_screen.py screen() draws the same.
module mk_vga (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        pix_en,
    input  logic        tw_we,
    input  logic [11:0] tw_addr,
    input  logic [8:0]  tw_data,
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs
);
`include "ch_art.svh"
`include "mk_tables.svh"
    logic [9:0] hc, vc;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin hc <= '0; vc <= '0; end
        else if (pix_en) begin
            if (hc == 10'd799) begin
                hc <= '0;
                vc <= (vc == 10'd524) ? 10'd0 : vc + 1'b1;
            end else hc <= hc + 1'b1;
        end
    end
    wire de = hc < 10'd640 && vc < 10'd480;
    wire [4:0] trow = vc[8:4];
    wire [6:0] tcol = hc[9:3];

    // the text memory: read every clock at the current cell, so its answer is there by the next
    // pixel clock (the cell only changes on pixel clocks)
    (* ram_style = "block" *) logic [8:0] dyn [2400];
    initial for (int i = 0; i < 2400; i++) dyn[i] = '0;
    always_ff @(posedge clk) if (tw_we) dyn[tw_addr] <= tw_data;
    logic [8:0] dq;
    wire [11:0] ra = 12'(trow) * 12'd80 + 12'(tcol);
    always_ff @(posedge clk) dq <= dyn[(trow < 5'd30 && tcol < 7'd80) ? ra : 12'd0];

    // stage 0 the cell's character, stage 1 the pixel, stage 2 the pins
    logic        de_0, hs_0, vs_0, de_1, hs_1, vs_1;
    logic [5:0]  t_ch;
    logic [2:0]  t_cl;
    logic [2:0]  t_x, t_y;
    logic [11:0] rgb;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            de_0 <= 1'b0; hs_0 <= 1'b1; vs_0 <= 1'b1; de_1 <= 1'b0; hs_1 <= 1'b1; vs_1 <= 1'b1;
            t_ch <= '0; t_cl <= '0; t_x <= '0; t_y <= '0; rgb <= '0;
            vga_hs <= 1'b1; vga_vs <= 1'b1; vga_r <= '0; vga_g <= '0; vga_b <= '0;
        end else if (pix_en) begin
            automatic logic [8:0] st = mk_static(trow, tcol);
            automatic logic       inr = trow < 5'd30 && tcol < 7'd80;
            de_0 <= de; hs_0 <= !(hc >= 10'd656 && hc < 10'd752); vs_0 <= !(vc >= 10'd490 && vc < 10'd492);
            t_ch <= !inr ? 6'd0 : (dq[5:0] != 6'd0) ? dq[5:0] : st[5:0];
            t_cl <= (dq[5:0] != 6'd0) ? dq[8:6] : st[8:6];
            t_x <= hc[2:0]; t_y <= vc[3:1];
            // stage 1
            de_1 <= de_0; hs_1 <= hs_0; vs_1 <= vs_0;
            begin
                automatic logic [7:0] frow = ch_font(t_ch, t_y);
                rgb <= (t_ch != 6'd0 && frow[3'd7 - t_x]) ? mk_col(t_cl) : 12'h000;
            end
            // stage 2
            vga_hs <= hs_1; vga_vs <= vs_1;
            {vga_r, vga_g, vga_b} <= de_1 ? rgb : 12'h000;
        end
    end
endmodule

// VGA 640 x 480 at 60 Hz (a pixel every other 50 MHz clock): the range-Doppler map from the log
// map memory, range across (2 pixels a metre, x = 64..575), speed up (3 lines a 0.5 m/s bin,
// y = 16..399, +31.5 m/s at the top); text in 80 x 30 cells of 8 x 16 (the 8 x 8 font, lines
// doubled): the fixed text from rd_static() and rows 26..29 from the dynamic text memory.
// rd_model.screen() draws the same. A map cell's colour: bit 15 (a target) white, bit 14 (round a
// target) green, else rd_pal(min(255, max(0, L - dfloor) >> dshift)).
module rd_vga (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        pix_en,
    input  logic [15:0] dfloor,
    input  logic [2:0]  dshift,
    output logic [14:0] lm_addr,         // the log map's port B
    input  logic [15:0] lm_rd,           // a clock later
    input  logic        tw_we,           // the dynamic text memory's write port (rd_text)
    input  logic [8:0]  tw_addr,
    input  logic [5:0]  tw_code,
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs
);
`include "ch_art.svh"
`include "rd_tables.svh"
    // ---- timing --------------------------------------------------------------------------------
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
    // the map row: d = 127 - (vc - 16) / 3, counted down every third line
    logic [6:0] mrow;
    logic [1:0] msub;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin mrow <= 7'd127; msub <= '0; end
        else if (pix_en && hc == 10'd799) begin
            if (vc == 10'd15) begin mrow <= 7'd127; msub <= '0; end
            else if (msub == 2'd2) begin msub <= '0; mrow <= mrow - 1'b1; end
            else msub <= msub + 1'b1;
        end
    end
    wire inmap = hc >= 10'd64 && hc < 10'd576 && vc >= 10'd16 && vc < 10'd400;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [9:0] mx = hc - 10'd64;
    /* verilator lint_on UNUSEDSIGNAL */
    // registered with the pixel's stage 0, so the memory answers in time for its stage 1
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)      lm_addr <= '0;
        else if (pix_en) lm_addr <= {mrow, mx[8:1]};

    // ---- text -------------------------------------------------------------------------------------
    logic [5:0] dyn [320];
    initial for (int i = 0; i < 320; i++) dyn[i] = '0;
    always_ff @(posedge clk) if (tw_we) dyn[tw_addr] <= tw_code;
    wire [4:0] trow = vc[8:4];
    wire [6:0] tcol = hc[9:3];
    logic [7:0] stat;
    logic [5:0] dchr;
    always_comb begin
        stat = rd_static(trow, tcol);
        dchr = (trow >= 5'd26 && trow <= 5'd29 && tcol < 7'd80) ?
               dyn[9'(trow - 5'd26) * 9'd80 + 9'(tcol)] : 6'd0;
    end

    // ---- pixels: stage 0 registers the lookups (the log map answers meanwhile), stage 1 the
    // colour, stage 2 the pins
    logic        de_0, hs_0, vs_0, map_0, de_1, hs_1, vs_1;
    logic [5:0]  t_ch;
    logic [1:0]  t_cl;
    logic [2:0]  t_x, t_y;
    logic [11:0] rgb;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            de_0 <= 1'b0; hs_0 <= 1'b1; vs_0 <= 1'b1; map_0 <= 1'b0; de_1 <= 1'b0; hs_1 <= 1'b1; vs_1 <= 1'b1;
            t_ch <= '0; t_cl <= '0; t_x <= '0; t_y <= '0; rgb <= '0;
            vga_hs <= 1'b1; vga_vs <= 1'b1; vga_r <= '0; vga_g <= '0; vga_b <= '0;
        end else if (pix_en) begin
            de_0 <= de; hs_0 <= !(hc >= 10'd656 && hc < 10'd752); vs_0 <= !(vc >= 10'd490 && vc < 10'd492);
            map_0 <= inmap;
            t_ch <= (dchr != 6'd0) ? dchr : stat[5:0];
            t_cl <= (dchr != 6'd0) ? 2'd2 : stat[7:6];
            t_x <= hc[2:0]; t_y <= vc[3:1];
            // stage 1
            de_1 <= de_0; hs_1 <= hs_0; vs_1 <= vs_0;
            begin
                automatic logic [7:0]  frow = ch_font(t_ch, t_y);
                automatic logic        on = t_ch != '0 && frow[3'd7 - t_x];
                automatic logic [14:0] l = lm_rd[13:0];
                automatic logic [15:0] over = ({2'b0, l} > dfloor) ? 16'({2'b0, l} - dfloor) : 16'd0;
                automatic logic [15:0] lv = over >> dshift;
                automatic logic [11:0] heat = rd_pal((lv > 16'd255) ? 8'd255 : lv[7:0]);
                if (map_0)   rgb <= lm_rd[15] ? 12'hFFF : lm_rd[14] ? 12'h0F0 : heat;
                else if (on) rgb <= (t_cl == 2'd0) ? 12'hEE2 : (t_cl == 2'd1) ? 12'hCCC : 12'hFFF;
                else         rgb <= 12'h000;
            end
            // stage 2
            vga_hs <= hs_1; vga_vs <= vs_1;
            {vga_r, vga_g, vga_b} <= de_1 ? rgb : 12'h000;
        end
    end
endmodule

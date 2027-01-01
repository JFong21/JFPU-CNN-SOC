// The screen, 640 x 480 at 60 Hz (a pixel every CE_DIV clocks):
//   the game (160 x 120, drawn 2x) on the left; below it the network's Q value for each move of
//   the shown game state (bars); on the right the learning curve, the exam hit rate (green) and
//   the training hit rate (orange), one point every 2048 decisions, the last 256 points; the text
//   panel (rl_tables.svh: fixed text from rl/model/gen.py; numbers here).
module rl_vga import rl_pkg::*; #(
    parameter int CE_DIV = 2                  // clocks a pixel: 2 at 50 MHz, 4 at 100 MHz
)(
    input  logic        clk,
    input  logic        rst_n,
    input  st_t         show_st,            // the game shown
    input  logic        human,              // you have the paddle
    input  logic signed [15:0] q [3],       // the network's Q values for show_st's state
    output logic [7:0]  cv_addr,            // the curve memory ({train, exam}), a clock later
    input  logic [13:0] cv_rd,
    input  logic [8:0]  npts,               // points in the curve memory (0..256)
    input  logic [7:0]  wp,                 // the next point's address (the oldest when full)
    // text panel
    input  logic [15:0] seed,
    input  logic [31:0] dec_bcd,            // decisions, 8 BCD digits
    input  logic [27:0] rate_bcd,           // decisions in the last second, 7 digits
    input  logic [6:0]  exam, best, train, epsp,
    input  logic [2:0]  lr,
    input  logic [3:0]  w_speed, w_state, w_screen,   // rl_word indices
    input  logic [15:0] ai_hit_bcd, ai_miss_bcd, you_hit_bcd, you_miss_bcd,
    output logic        frame,              // a pulse at the start of the vertical blank
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs
);
`include "ch_art.svh"
`include "rl_tables.svh"
    logic [1:0] div;                        // a pixel every CE_DIV clocks (25 MHz pixels)
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) div <= '0; else div <= (div == 2'(CE_DIV - 1)) ? 2'd0 : div + 2'd1;
    wire pix_en = div == 2'(CE_DIV - 1);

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
    assign frame = pix_en && hc == 10'd0 && vc == 10'd480;
    wire de = hc < 10'd640 && vc < 10'd480;

    // ---- numbers -> characters ----------------------------------------------------------------
    function automatic logic [11:0] bcd3(input logic [7:0] v);      // 0..199
        logic       h;
        logic [7:0] r, t;
        h = v >= 8'd100;
        r = h ? v - 8'd100 : v;
        t = 8'((16'(r) * 16'd205) >> 11);
        return {3'd0, h, t[3:0], 4'(r - t * 8'd10)};
    endfunction
    // digit p (0 = leftmost) of an n-digit BCD number; leading zeros blank
    function automatic logic [5:0] num(input logic [31:0] b, input logic [3:0] n, input logic [3:0] p);
        logic [3:0]  i;
        logic [31:0] hi;
        i = n - 4'd1 - p;
        hi = b >> (6'(i) * 6'd4 + 6'd4);  // 6 bits: 32 for the leftmost of 8 digits
        if (i != 4'd0 && hi == 32'd0 && b[4 * i +: 4] == 4'd0) return 6'd0;
        return 6'(b[4 * i +: 4]) + 6'd1;
    endfunction
    function automatic logic [5:0] hexc(input logic [3:0] d);
        return 6'(d) + 6'd1;                // 0..9 -> 1..10, A..F -> 11..16
    endfunction

    wire [4:0] trow = vc[8:4];
    wire [6:0] tcol = hc[9:3];
    logic [5:0] dyn_c, dyn;
    // the percentages in decimal, registered (a multiply each: kept off the pixel path)
    logic [11:0] e3, b3, t3, p3, l3;
    always_ff @(posedge clk) begin
        e3 <= bcd3({1'b0, exam}); b3 <= bcd3({1'b0, best}); t3 <= bcd3({1'b0, train});
        p3 <= bcd3({1'b0, epsp}); l3 <= bcd3(8'd1 << lr);
    end
    always_comb begin
        dyn_c = 6'd0;
        case (trow)
            5'd21: begin
                if (tcol >= 7'd6 && tcol < 7'd10)  dyn_c = hexc(seed[4'(4'd3 - 4'(tcol - 7'd6)) * 4 +: 4]);
                if (tcol >= 7'd22 && tcol < 7'd30) dyn_c = num(dec_bcd, 4'd8, 4'(tcol - 7'd22));
                if (tcol >= 7'd43 && tcol < 7'd50) dyn_c = num({4'd0, rate_bcd}, 4'd7, 4'(tcol - 7'd43));
                if (tcol >= 7'd60 && tcol < 7'd72) dyn_c = rl_word(w_speed, 4'(tcol - 7'd60));
            end
            5'd22: begin
                if (tcol >= 7'd6 && tcol < 7'd9)   dyn_c = num({20'd0, e3}, 4'd3, 4'(tcol - 7'd6));
                if (tcol >= 7'd15 && tcol < 7'd18) dyn_c = num({20'd0, b3}, 4'd3, 4'(tcol - 7'd15));
                if (tcol >= 7'd28 && tcol < 7'd31) dyn_c = num({20'd0, t3}, 4'd3, 4'(tcol - 7'd28));
                if (tcol >= 7'd40 && tcol < 7'd43) dyn_c = num({20'd0, p3}, 4'd3, 4'(tcol - 7'd40));
                if (tcol >= 7'd60 && tcol < 7'd63) dyn_c = num({20'd0, l3}, 4'd3, 4'(tcol - 7'd60));
                if (tcol >= 7'd66 && tcol < 7'd78) dyn_c = rl_word(w_state, 4'(tcol - 7'd66));
            end
            5'd24: begin
                if (tcol >= 7'd24 && tcol < 7'd28) dyn_c = num({16'd0, ai_hit_bcd}, 4'd4, 4'(tcol - 7'd24));
                if (tcol >= 7'd37 && tcol < 7'd41) dyn_c = num({16'd0, ai_miss_bcd}, 4'd4, 4'(tcol - 7'd37));
                if (tcol >= 7'd52 && tcol < 7'd66) dyn_c = rl_word(w_screen, 4'(tcol - 7'd52));
            end
            5'd25: begin
                if (tcol >= 7'd24 && tcol < 7'd28) dyn_c = num({16'd0, you_hit_bcd}, 4'd4, 4'(tcol - 7'd24));
                if (tcol >= 7'd37 && tcol < 7'd41) dyn_c = num({16'd0, you_miss_bcd}, 4'd4, 4'(tcol - 7'd37));
            end
            default: ;
        endcase
    end

    // registered: a character cell lasts 8 pixels and a pixel CE_DIV >= 2 clocks, so dyn follows hc
    // a clock later and is ready at the next pixel enable (keeps the text lookup off the pixel path)
    logic [8:0] stat;                       // the fixed text, registered the same way
    always_ff @(posedge clk) begin dyn <= dyn_c; stat <= rl_static(trow, tcol); end

    // ---- pixels: stage 0 registers what the pixel is (the curve memory answers meanwhile),
    // stage 1 its colour, stage 2 the pins
    logic        de_0, hs_0, vs_0, de_1, hs_1, vs_1;
    logic [5:0]  t_ch;
    logic [2:0]  t_cl, t_x, t_y;
    logic        fld_0, brd_0, ball_0, pad_0, cur_0, cax_0, cgrid_0, cfol_0, first_0, cvalid_0;
    logic [1:0]  bar_0;                     // which Q bar row (0 none, 1..3)
    logic [8:0]  bx_0;                      // x - 176 of a bar pixel, signed
    logic [8:0]  py_0;                      // y of the curve pixel, as a percentage row (240 - y)
    logic [7:0]  pe, pt;                    // the previous column's points (rows)
    logic [11:0] rgb;
    wire  [9:0]  fx = hc - 10'd8, fy = vc - 10'd24;
    wire  [7:0]  gx = fx[8:1];
    wire  [6:0]  gy = fy[7:1];
    wire  [9:0]  cc = hc - 10'd360;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cv_addr <= '0; de_0 <= 1'b0; hs_0 <= 1'b1; vs_0 <= 1'b1; de_1 <= 1'b0; hs_1 <= 1'b1; vs_1 <= 1'b1;
            t_ch <= '0; t_cl <= '0; t_x <= '0; t_y <= '0; fld_0 <= 1'b0; brd_0 <= 1'b0; ball_0 <= 1'b0;
            pad_0 <= 1'b0; cur_0 <= 1'b0; cax_0 <= 1'b0; cgrid_0 <= 1'b0; cfol_0 <= 1'b0; first_0 <= 1'b0;
            cvalid_0 <= 1'b0; bar_0 <= '0; bx_0 <= '0; py_0 <= '0; pe <= '0; pt <= '0; rgb <= '0;
            vga_hs <= 1'b1; vga_vs <= 1'b1; vga_r <= '0; vga_g <= '0; vga_b <= '0;
        end else if (pix_en) begin
            de_0 <= de; hs_0 <= !(hc >= 10'd656 && hc < 10'd752); vs_0 <= !(vc >= 10'd490 && vc < 10'd492);
            t_ch <= (dyn != 6'd0) ? dyn : stat[5:0];
            t_cl <= (dyn != 6'd0) ? 3'd7 : stat[8:6];
            t_x <= hc[2:0]; t_y <= vc[3:1];
            // the game
            fld_0 <= hc >= 10'd8 && hc < 10'd328 && vc >= 10'd24 && vc < 10'd264;
            brd_0 <= ((hc == 10'd7 || hc == 10'd328) && vc >= 10'd23 && vc <= 10'd264) ||
                     ((vc == 10'd23 || vc == 10'd264) && hc >= 10'd7 && hc <= 10'd328);
            ball_0 <= ((gx >= show_st[7:0]) ? gx - show_st[7:0] : show_st[7:0] - gx) <= 8'd1 &&
                      ((gy >= show_st[14:8]) ? gy - show_st[14:8] : show_st[14:8] - gy) <= 7'd1;
            pad_0 <= ((gx >= show_st[27:20]) ? gx - show_st[27:20] : show_st[27:20] - gx) <= 8'd8 &&
                     gy >= 7'd113 && gy <= 7'd115;
            // Q bars: rows 17..19, 8 pixels tall
            bar_0 <= (vc[9:4] >= 6'd17 && vc[9:4] <= 6'd19 && vc[3:0] >= 4'd4 && vc[3:0] < 4'd12 &&
                      hc >= 10'd56 && hc < 10'd297) ? 2'(vc[9:4] - 6'd16) : 2'd0;
            bx_0 <= 9'(hc - 10'd176);
            // the curve: columns 360..615, rows 40 (100 %) .. 240 (0 %)
            cur_0 <= hc >= 10'd360 && hc < 10'd616 && vc >= 10'd38 && vc <= 10'd242;
            cax_0 <= (hc == 10'd358 && vc >= 10'd38 && vc <= 10'd242) || (vc == 10'd242 && hc >= 10'd358 && hc < 10'd616);
            cgrid_0 <= (vc == 10'd40 || vc == 10'd140) && hc[1];
            cfol_0 <= vc == 10'd94 && hc[3];           // follow the ball: 73 %
            first_0 <= cc == 10'd0;
            cvalid_0 <= cc < 10'(npts);
            py_0 <= 9'(10'd240 - vc);
            cv_addr <= (npts == 9'd256) ? wp + cc[7:0] : cc[7:0];
            // stage 1
            de_1 <= de_0; hs_1 <= hs_0; vs_1 <= vs_0;
            begin
                automatic logic [7:0]  frow = ch_font(t_ch, t_y);
                automatic logic        on = t_ch != '0 && frow[3'd7 - t_x];
                automatic logic [7:0]  ce = {cv_rd[6:0], 1'b0}, ct = {cv_rd[13:7], 1'b0};   // rows: 2 per percent
                automatic logic [7:0]  pe2 = first_0 ? ce : pe, pt2 = first_0 ? ct : pt;
                automatic logic [8:0]  y = py_0;
                automatic logic [7:0]  ehi = (ce > pe2) ? ce : pe2, elo = (ce < pe2) ? ce : pe2;
                automatic logic [7:0]  thi = (ct > pt2) ? ct : pt2, tlo = (ct < pt2) ? ct : pt2;
                automatic logic        le = y <= {1'b0, ehi} + 9'd1 && y >= {1'b0, elo};
                automatic logic        lt = y <= {1'b0, thi} + 9'd1 && y >= {1'b0, tlo};
                automatic logic signed [15:0] qq = (bar_0 == 2'd1) ? q[0] : (bar_0 == 2'd2) ? q[1] : q[2];
                automatic logic signed [9:0]  len = 10'(qq >>> 5);
                automatic logic signed [9:0]  bx = $signed({bx_0[8], bx_0});
                automatic logic               inbar;
                if (len > 10'sd118) len = 10'sd118;
                if (len < -10'sd118) len = -10'sd118;
                inbar = (len >= 0) ? (bx >= 0 && bx <= len) : (bx <= 0 && bx >= len);
                if (cur_0) begin pe <= ce; pt <= ct; end
                if (on) begin
                    case (t_cl)
                        3'd0: rgb <= 12'hEE2;
                        3'd1: rgb <= 12'hCCC;
                        3'd2: rgb <= 12'h0E0;
                        3'd3: rgb <= 12'hF80;
                        3'd4: rgb <= 12'h888;
                        3'd5: rgb <= 12'h48F;
                        default: rgb <= 12'hFFF;
                    endcase
                end else if (fld_0) begin
                    if (ball_0)     rgb <= 12'hFFF;
                    else if (pad_0) rgb <= human ? 12'hEE2 : 12'h4CF;
                    else            rgb <= 12'h013;
                end else if (brd_0) rgb <= 12'h888;
                else if (bar_0 != 2'd0) begin
                    if (bx == 10'sd0)  rgb <= 12'h888;
                    else if (inbar)    rgb <= (len >= 0) ? 12'h0B0 : 12'hB00;
                    else               rgb <= 12'h111;
                end else if (cur_0 && cvalid_0 && le) rgb <= 12'h0E0;
                else if (cur_0 && cvalid_0 && lt) rgb <= 12'hF80;
                else if (cax_0) rgb <= 12'h888;
                else if (cur_0 && (cgrid_0 || cfol_0)) rgb <= 12'h555;
                else rgb <= 12'h000;
            end
            // stage 2
            vga_hs <= hs_1; vga_vs <= vs_1;
            {vga_r, vga_g, vga_b} <= de_1 ? rgb : 12'h000;
        end
    end
endmodule

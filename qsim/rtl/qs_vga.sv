// VGA 640 x 480 at 60 Hz (a pixel every 4 clocks at 100 MHz): the quantum state as a heat map, the
// probability of each qubit being 1 as bars, the phase colours, the classical bits (qs_model.screen).
//   heat map  x 16..463, y 16..463: every amplitude as a cell, index = row << cb | col, cb =
//             ceil(nq/2) column bits, rb = floor(nq/2) row bits, cell edges by a DDA (448 / 2^cb
//             pixels a cell, not a whole number: 1.75 for 16 qubits); colour = palette(display byte):
//             hue = phase, brightness = size; dark grid lines while cells are 14 pixels or more
//   bars      x 480..623, qubit q at y 24 + 26q .. +17: P(q = 1) x 144 pixels (qs_core's division)
//   legend    y 448..459: the 16 hues at full brightness, 9 pixels each
//   cbits     y 464..473: classical bits 0..15, 8-pixel squares 9 apart, green when 1
//   h: 640 visible, 16 front porch, 96 sync, 48 back porch (800); v: 480, 10, 2, 33 (525)
// The display byte of the pixel's amplitude is asked of qs_engine at the pixel's first clock and
// comes back three clocks later; the pixel goes out at the next pixel's first clock.
module qs_vga import qs_pkg::*; (
    input  logic          clk,
    input  logic          rst_n,
    input  logic [4:0]    nq,
    input  logic [7:0]    bars [NQ],
    input  logic [15:0]   creg,
    output logic [BA-1:0] vd_loc,
    output logic [3:0]    vd_bank,
    input  logic [7:0]    vd_q,
    output logic          vblank,
    output logic [3:0]    vga_r, vga_g, vga_b,
    output logic          vga_hs, vga_vs
);
`include "qs_tables.svh"
    localparam int HX = 16, HY = 16, HS = 448;
    localparam int BX = 480, BW = 144, BY = 24, BSTEP = 26, BH = 18;
    localparam int LGY = 448, LGH = 12, CBY = 464, CBH = 10;
    localparam logic [11:0] C_GRID = 12'h222, C_BAR = 12'hFA0, C_BARBG = 12'h333, C_CB0 = 12'h222, C_CB1 = 12'h0F0;

    logic [1:0] cd;
    logic [9:0] hc, vc;
    wire ce = cd == 2'd0;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cd <= '0; hc <= '0; vc <= '0;
        end else begin
            cd <= cd + 1'b1;
            if (ce) begin
                if (hc == 10'd799) begin
                    hc <= '0;
                    vc <= (vc == 10'd524) ? 10'd0 : vc + 10'd1;
                end else hc <= hc + 10'd1;
            end
        end
    end
    assign vblank = ce && hc == 10'd0 && vc == 10'd480;

    // the heat map's layout
    logic [3:0] cb, rb;
    always_ff @(posedge clk) begin
        cb <= 4'((nq + 5'd1) >> 1);
        rb <= 4'(nq - 5'((nq + 5'd1) >> 1));
    end

    // per line (updated at the end of the line before): the heat map row, the bar row
    wire [9:0] nv = (vc == 10'd524) ? 10'd0 : vc + 10'd1;
    logic [8:0] yacc;
    logic [7:0] row;
    logic       gy;
    logic [3:0] bq;
    logic [4:0] boff;
    logic       brow;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            yacc <= '0; row <= '0; gy <= 1'b0; bq <= '0; boff <= '0;
        end else if (ce && hc == 10'd799) begin
            if (nv <= 10'(HY)) begin yacc <= '0; row <= '0; gy <= 1'b0; end
            else begin
                automatic logic [9:0] a = 10'(yacc) + (10'd1 << rb);
                if (a >= 10'(HS)) begin yacc <= 9'(a - 10'(HS)); row <= row + 1'b1; gy <= 1'b1; end
                else begin yacc <= 9'(a); gy <= 1'b0; end
            end
            if (nv <= 10'(BY)) begin bq <= '0; boff <= '0; end
            else if (boff == 5'(BSTEP - 1)) begin bq <= bq + 1'b1; boff <= '0; end
            else boff <= boff + 1'b1;
        end
    end
    // this line is in qubit bq's bar
    assign brow = vc >= 10'(BY) && vc < 10'(BY + BSTEP * NQ) && boff < 5'(BH);

    // per pixel: the heat map column, the legend / cbit swatch
    logic [8:0] xacc;
    logic [7:0] col;
    logic       gx;
    logic [3:0] sw, sx;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xacc <= '0; col <= '0; gx <= 1'b0; sw <= '0; sx <= '0;
        end else if (ce) begin
            if (hc < 10'(HX) || hc >= 10'(HX + HS)) begin xacc <= '0; col <= '0; gx <= 1'b0; end
            else begin
                automatic logic [9:0] a = 10'(xacc) + (10'd1 << cb);
                if (a >= 10'(HS)) begin xacc <= 9'(a - 10'(HS)); col <= col + 1'b1; gx <= 1'b1; end
                else begin xacc <= 9'(a); gx <= 1'b0; end
            end
            if (hc < 10'(BX)) begin sw <= '0; sx <= '0; end
            else if (sx == 4'd8) begin sw <= sw + 1'b1; sx <= '0; end
            else sx <= sx + 1'b1;
        end
    end
    // (col, gx, sw, sx are the current pixel's: they were set at the previous pixel's clock)

    // ---- the pixel: kinds, the display byte's address ----
    typedef enum logic [2:0] {K_BLACK, K_HEAT, K_FLAT} kind_t;
    kind_t       k1;
    logic [11:0] f1;                       // a flat colour
    logic        g1;                       // grid
    logic        vis1, hs1, vs1;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            k1 <= K_BLACK; f1 <= '0; g1 <= 1'b0; vis1 <= 1'b0; hs1 <= 1'b1; vs1 <= 1'b1; vd_loc <= '0; vd_bank <= '0;
        end else if (ce) begin
            automatic logic [15:0] idx = (16'(row) << cb) | 16'(col);
            automatic logic        inh = hc >= 10'(HX) && hc < 10'(HX + HS) && vc >= 10'(HY) && vc < 10'(HY + HS);
            automatic logic        inb = hc >= 10'(BX) && hc < 10'(BX + BW);
            vd_loc  <= idx[15:4];
            vd_bank <= idx[3:0] ^ idx[7:4] ^ idx[11:8] ^ idx[15:12];
            g1 <= (cb <= 4'd5 && gx) || (rb <= 4'd5 && gy && vc != 10'(HY));
            vis1 <= hc < 10'd640 && vc < 10'd480;
            hs1 <= !((hc >= 10'd656) && (hc < 10'd752));
            vs1 <= !((vc >= 10'd490) && (vc < 10'd492));
            k1 <= K_BLACK; f1 <= '0;
            if (inh) k1 <= K_HEAT;
            else if (inb && brow && 5'(bq) < nq) begin
                k1 <= K_FLAT;
                f1 <= (10'(hc - 10'(BX)) < 10'(bars[bq])) ? C_BAR : C_BARBG;
            end else if (inb && vc >= 10'(LGY) && vc < 10'(LGY + LGH)) begin
                k1 <= K_FLAT; f1 <= qs_pal({sw, 4'hF});
            end else if (inb && vc >= 10'(CBY) && vc < 10'(CBY + CBH) && sx != 4'd8) begin
                k1 <= K_FLAT; f1 <= creg[sw] ? C_CB1 : C_CB0;
            end
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            {vga_r, vga_g, vga_b} <= '0; vga_hs <= 1'b1; vga_vs <= 1'b1;
        end else if (ce) begin
            {vga_r, vga_g, vga_b} <= !vis1 ? 12'h000 : (k1 == K_HEAT) ? (g1 ? C_GRID : qs_pal(vd_q)) :
                                     (k1 == K_FLAT) ? f1 : 12'h000;
            vga_hs <= hs1;
            vga_vs <= vs1;
        end
    end
endmodule

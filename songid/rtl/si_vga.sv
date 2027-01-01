// VGA 640 x 480 at 60 Hz (a pixel every other 50 MHz clock) for the song recognizer
// (si_model.screen draws the same):
//   y  32..287  the spectrogram memory (320 columns x 256 bins x 4 bits, written by si_engine):
//               x = 2 pixels a column, oldest (column dcol) at the left, bin 255 at the top,
//               colour si_heat(value), 15 = a peak (white)
//   y 320..447  32 vote bars, song s at x 64 + 16 s .. + 11, min(votes, 127) high, green for the
//               last clip's match, else blue
//   text        80 x 30 cells of 8 x 16 (chesshw's 8 x 8 font, lines doubled): the fixed text from
//               si_static(), rows 0, 1 and 29 from the text memory (si_text) where it isn't blank
module si_vga import si_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        pix_en,
    input  logic        sp_we,           // the spectrogram memory's write port
    input  logic [16:0] sp_wa,
    input  logic [3:0]  sp_wd,
    input  logic [8:0]  dcol,
    input  logic [7:0]  bars [SI_SONGS],
    input  logic        ok_v,            // the last clip matched song ok_s
    input  logic [4:0]  ok_s,
    input  logic        tw_we,           // the text memory's write port (si_text)
    input  logic [7:0]  tw_addr,
    input  logic [7:0]  tw_data,
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs
);
`include "ch_art.svh"
`include "si_tables.svh"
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

    // ---- spectrogram memory ---------------------------------------------------------------------
    logic [16:0] sp_ra;
    logic [3:0]  sp_q;
    si_vram u_sp (.clk, .we (sp_we), .wa (sp_wa), .wd (sp_wd), .ra (sp_ra), .rq (sp_q));
    wire        inspec = vc >= 10'd32 && vc < 10'd288;
    wire [9:0]  colsum = 10'(dcol) + 10'(hc[9:1]);
    wire [8:0]  col    = (colsum >= 10'(SI_NCOL)) ? 9'(colsum - 10'(SI_NCOL)) : colsum[8:0];
    wire [9:0]  binv   = 10'd287 - vc;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)      sp_ra <= '0;
        else if (pix_en) sp_ra <= {col, binv[7:0]};

    // ---- bars -----------------------------------------------------------------------------------------
    wire        inbar = vc >= 10'd320 && vc < 10'd448;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [9:0]  bx    = hc - 10'd64;
    /* verilator lint_on UNUSEDSIGNAL */
    wire        inbx  = hc >= 10'd64 && hc < 10'd576 && bx[3:0] < 4'd12;
    wire [4:0]  bs    = bx[8:4];
    wire [7:0]  bv    = bars[bs];
    wire [6:0]  bh    = (bv > 8'd127) ? 7'd127 : bv[6:0];
    wire [9:0]  up    = 10'd447 - vc;
    wire        blit  = inbx && up < 10'(bh);

    // ---- text -------------------------------------------------------------------------------------
    logic [7:0] dyn [241];
    initial for (int i = 0; i < 241; i++) dyn[i] = '0;
    always_ff @(posedge clk) if (tw_we) dyn[tw_addr] <= tw_data;
    wire [4:0] trow = vc[8:4];
    wire [6:0] tcol = hc[9:3];
    // the text memory's address (rows 0, 1, 29 only; 240 = nothing there) and its registered read
    logic [7:0] stat;
    wire  [7:0] a    = 8'(tcol);
    wire  [7:0] taddr = (tcol >= 7'd80) ? 8'd240 : (trow == 5'd0) ? a : (trow == 5'd1) ? a + 8'd80 :
                        (trow == 5'd29) ? a + 8'd160 : 8'd240;
    assign stat = si_static(trow, tcol);

    // ---- pixels: stage 0 registers the lookups (the memory answers meanwhile), stage 1 the
    // colour, stage 2 the pins
    logic        de_0, hs_0, vs_0, sp_0, bar_0, blit_0, bok_0, de_1, hs_1, vs_1;
    logic [7:0]  t_st, t_dy;             // the fixed text's cell, the text memory's cell
    wire  [5:0]  t_ch = (t_dy[5:0] != 6'd0) ? t_dy[5:0] : t_st[5:0];
    wire  [1:0]  t_cl = (t_dy[5:0] != 6'd0) ? t_dy[7:6] : t_st[7:6];
    always_ff @(posedge clk) if (pix_en) t_dy <= dyn[taddr];
    logic [2:0]  t_x, t_y;
    logic [11:0] rgb;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            de_0 <= 1'b0; hs_0 <= 1'b1; vs_0 <= 1'b1; sp_0 <= 1'b0; bar_0 <= 1'b0; blit_0 <= 1'b0; bok_0 <= 1'b0;
            de_1 <= 1'b0; hs_1 <= 1'b1; vs_1 <= 1'b1;
            t_st <= '0; t_x <= '0; t_y <= '0; rgb <= '0;
            vga_hs <= 1'b1; vga_vs <= 1'b1; vga_r <= '0; vga_g <= '0; vga_b <= '0;
        end else if (pix_en) begin
            de_0 <= de; hs_0 <= !(hc >= 10'd656 && hc < 10'd752); vs_0 <= !(vc >= 10'd490 && vc < 10'd492);
            sp_0 <= inspec; bar_0 <= inbar; blit_0 <= blit; bok_0 <= ok_v && ok_s == bs;
            t_st <= stat;
            t_x <= hc[2:0]; t_y <= vc[3:1];
            // stage 1
            de_1 <= de_0; hs_1 <= hs_0; vs_1 <= vs_0;
            begin
                automatic logic [7:0] frow = ch_font(t_ch, t_y);
                automatic logic       on = t_ch != '0 && frow[3'd7 - t_x];
                if (sp_0)       rgb <= si_heat(sp_q);
                else if (bar_0) rgb <= blit_0 ? (bok_0 ? 12'h0F0 : 12'h48F) : 12'h000;
                else if (on)    rgb <= (t_cl == 2'd0) ? 12'hEE2 : (t_cl == 2'd1) ? 12'hCCC :
                                       (t_cl == 2'd2) ? 12'hFFF : 12'h0F0;
                else            rgb <= 12'h000;
            end
            // stage 2
            vga_hs <= hs_1; vga_vs <= vs_1;
            {vga_r, vga_g, vga_b} <= de_1 ? rgb : 12'h000;
        end
    end
endmodule

// The spectrogram memory: 320 x 256 x 4 bits (81,920 words; address {column, bin}), one write
// port and one registered read port, its own level of hierarchy (see spectro's sp_ram).
/* verilator lint_off DECLFILENAME */
(* keep_hierarchy = "yes" *)
module si_vram (
    input  logic        clk,
    input  logic        we,
    input  logic [16:0] wa,
    input  logic [3:0]  wd,
    input  logic [16:0] ra,
    output logic [3:0]  rq
);
    logic [3:0] mem [81920];
    initial for (int i = 0; i < 81920; i++) mem[i] = '0;
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        rq <= mem[ra];
    end
endmodule
/* verilator lint_on DECLFILENAME */

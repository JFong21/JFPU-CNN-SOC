// The screen, 640x480 at 60 Hz (a pixel every other clock at 50 MHz): fm_screen.render, pixel for
// pixel.
//
//   y  24..151  the band spectrum (x 64..575 = -1.024..+1.020 MHz, 4 kHz a column): green bars,
//               the tuned channel (+-96 kHz) yellow on a lighter ground, its centre a red line
//   y 168..263  the multiplex spectrum (0..128 kHz, 250 Hz a column): cyan bars, grey lines at 19,
//               38 and 57 kHz
//   y 280..295  the programme service name, 2x (16 x 16 a character)
//   elsewhere   the text panel: 80 x 60 cells of the template fm_tmpl; a cell is a fixed character,
//               a radiotext or PS character (fm_rdsdec's read ports) or a slot of fm_text
//
// Pipeline (a stage per pixel): 0 counters -> 1 template, level RAM -> 2 character, bar height ->
// 3 font row, bars lit -> 4 the pixel on the pins. hs/vs (negative) and px_* (the test's view of
// which pixel is on the pins) go through the same stages.
module fm_disp (
    input  logic               clk,
    input  logic               rst_n,
    input  logic signed [11:0] tune,            // kHz: the marker
    output logic [9:0]         lv_a,            // fm_spec's level RAM (data a clock later)
    input  logic [12:0]        lv_d,
    output logic [7:0]         sl_a,            // fm_text's slots (data a clock later)
    input  logic [7:0]         sl_d,
    output logic [2:0]         ps_a,            // fm_rdsdec (combinational)
    input  logic [7:0]         ps_c,
    output logic [5:0]         rt_a,
    input  logic [7:0]         rt_c,
    output logic [3:0]         vga_r,
    output logic [3:0]         vga_g,
    output logic [3:0]         vga_b,
    output logic               vga_hs,
    output logic               vga_vs,
    output logic               px_de,
    output logic [9:0]         px_x,
    output logic [9:0]         px_y
);
    `include "fm_tables.svh"
    localparam logic [11:0] C_BG = 12'h000, C_PLOT = 12'h112, C_CHAN = 12'h223, C_BAND = 12'h0C4, C_TUNED = 12'hFD0,
                            C_MARK = 12'hF22, C_MPX = 12'h0BE, C_GRID = 12'h444, C_PS = 12'hFD0;
    function automatic logic [11:0] c_text(input logic [1:0] k);
        case (k)
            2'd0: return 12'hDDD;
            2'd1: return 12'hFD0;
            2'd2: return 12'h6CF;
            default: return 12'h777;
        endcase
    endfunction

    // ---- stage 0: counters ----------------------------------------------------------------------
    logic       pe;                          // pixel enable, every other clock
    logic [9:0] hc, vc;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin pe <= 1'b0; hc <= '0; vc <= '0; end
        else begin
            pe <= !pe;
            if (pe) begin
                if (hc == 10'd799) begin
                    hc <= '0;
                    vc <= (vc == 10'd524) ? 10'd0 : vc + 1'b1;
                end else hc <= hc + 1'b1;
            end
        end
    end
    wire        de0  = hc < 10'd640 && vc < 10'd480;
    wire        hs0  = !(hc >= 10'd656 && hc < 10'd752);
    wire        vs0  = !(vc >= 10'd490 && vc < 10'd492);
    wire        inx0 = hc >= 10'd64 && hc < 10'd576;
    wire        inb0 = inx0 && vc >= 10'd24 && vc < 10'd152;
    wire        inm0 = inx0 && vc >= 10'd168 && vc < 10'd264;
    wire        inp0 = hc >= 10'd64 && hc < 10'd192 && vc >= 10'd280 && vc < 10'd296;
    wire [12:0] ta0  = 13'(vc[9:3]) * 13'd80 + 13'(hc[9:3]);

    // ---- stage 1: template cell, level --------------------------------------------------------------
    logic       de1, hs1, vs1, inb1, inm1, inp1;
    logic [9:0] x1, y1;
    logic [10:0] tc1;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            de1 <= 1'b0; hs1 <= 1'b1; vs1 <= 1'b1; inb1 <= 1'b0; inm1 <= 1'b0; inp1 <= 1'b0; x1 <= '0; y1 <= '0;
        end else if (pe) begin
            de1 <= de0; hs1 <= hs0; vs1 <= vs0; inb1 <= inb0; inm1 <= inm0; inp1 <= inp0; x1 <= hc; y1 <= vc;
        end
    end
    always_ff @(posedge clk) if (pe) tc1 <= fm_tmpl(ta0 < 13'd4800 ? ta0 : 13'd0);
    wire [7:0] code1 = tc1[7:0];
    wire       dyn1  = tc1[8];
    wire [9:0] pxo1  = x1 - 10'd64;
    // a registered RAM answers the stage that put out the address at the next stage's clock
    assign lv_a = inm1 ? {2'b10, pxo1[8:1]} : {1'b0, 9'(pxo1[8:0] + 9'd256)};
    assign sl_a = code1;
    assign rt_a = code1[5:0];
    assign ps_a = inp1 ? 3'(pxo1[9:4]) : code1[2:0];

    // ---- stage 2: character, bar height -------------------------------------------------------------------
    logic       de2, hs2, vs2, inb2, inm2, inp2;
    logic [9:0] x2, y2;
    logic [1:0] cc2;
    logic [7:0] ch2;
    logic [7:0] hb2;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            de2 <= 1'b0; hs2 <= 1'b1; vs2 <= 1'b1; inb2 <= 1'b0; inm2 <= 1'b0; inp2 <= 1'b0;
            x2 <= '0; y2 <= '0; cc2 <= '0; ch2 <= '0; hb2 <= '0;
        end else if (pe) begin
            automatic logic signed [13:0] v = $signed({1'b0, lv_d[12:3]}) - (inm1 ? 14'sd330 : 14'sd270);
            automatic logic signed [13:0] h = inm1 ? (v >>> FM_SC_SH_M) : (v >>> FM_SC_SH_B);
            automatic logic signed [13:0] hmax = inm1 ? 14'sd96 : 14'sd128;
            de2 <= de1; hs2 <= hs1; vs2 <= vs1; inb2 <= inb1; inm2 <= inm1; inp2 <= inp1; x2 <= x1; y2 <= y1;
            cc2 <= tc1[10:9];
            ch2 <= inp1 ? ps_c : !dyn1 ? code1 : code1 < 8'd64 ? rt_c : code1 < 8'd72 ? ps_c : sl_d;
            hb2 <= (h < 0) ? 8'd0 : (h > hmax) ? 8'(hmax) : 8'(h);
        end
    end

    // ---- stage 3: font row, bars ------------------------------------------------------------------------------
    logic       de3, hs3, vs3, inb3, inm3, inp3, lit3, inch3, mark3, grid3;
    logic [9:0] x3, y3;
    logic [1:0] cc3;
    logic [7:0] fr3;
    wire  signed [11:0] tx = 12'sd256 + (tune >>> 2);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            de3 <= 1'b0; hs3 <= 1'b1; vs3 <= 1'b1; inb3 <= 1'b0; inm3 <= 1'b0; inp3 <= 1'b0; lit3 <= 1'b0; inch3 <= 1'b0;
            mark3 <= 1'b0; grid3 <= 1'b0; x3 <= '0; y3 <= '0; cc3 <= '0; fr3 <= '0;
        end else if (pe) begin
            automatic logic [9:0] pxo = x2 - 10'd64;
            automatic logic signed [11:0] dx = $signed({2'b0, pxo}) - tx;
            automatic logic [2:0] row = inp2 ? 3'((y2 - 10'd280) >> 1) : y2[2:0];
            de3 <= de2; hs3 <= hs2; vs3 <= vs2; inb3 <= inb2; inm3 <= inm2; inp3 <= inp2; x3 <= x2; y3 <= y2; cc3 <= cc2;
            fr3   <= (ch2 >= 8'h20 && ch2 <= 8'h7F) ? fm_font({7'(ch2 - 8'h20), row}) : 8'd0;
            lit3  <= inb2 ? (10'd151 - y2) < 10'(hb2) : (10'd263 - y2) < 10'(hb2);
            mark3 <= dx == 12'sd0;
            inch3 <= dx >= -12'sd24 && dx <= 12'sd24;
            grid3 <= pxo[9:1] == 9'd38 || pxo[9:1] == 9'd76 || pxo[9:1] == 9'd114;
        end
    end

    // ---- stage 4: the pixel -------------------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            {vga_r, vga_g, vga_b} <= '0; vga_hs <= 1'b1; vga_vs <= 1'b1; px_de <= 1'b0; px_x <= '0; px_y <= '0;
        end else if (pe) begin
            automatic logic [9:0] pxo = x3 - 10'd64;
            automatic logic [2:0] bit_i = inp3 ? 3'd7 - 3'(pxo[3:1]) : 3'd7 - x3[2:0];
            automatic logic [11:0] c;
            if (!de3)      c = C_BG;
            else if (inb3) c = mark3 ? C_MARK : lit3 ? (inch3 ? C_TUNED : C_BAND) : (inch3 ? C_CHAN : C_PLOT);
            else if (inm3) c = lit3 ? C_MPX : grid3 ? C_GRID : C_PLOT;
            else if (inp3) c = fr3[bit_i] ? C_PS : C_BG;
            else           c = fr3[bit_i] ? c_text(cc3) : C_BG;
            {vga_r, vga_g, vga_b} <= c;
            vga_hs <= hs3; vga_vs <= vs3; px_de <= de3; px_x <= x3; px_y <= y3;
        end
    end
endmodule

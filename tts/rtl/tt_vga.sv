// The picture, 640x480 at 60 Hz (a pixel every 4th clock at 100 MHz, 800 x 525): text cells from
// tt_con's RAM (the 8x8 font, each row twice), the phoneme being spoken inverted, and below them the
// pitch and formant chart, a column a frame from the chart RAM, newest at the right. Bit exact with
// ui.render (frame for frame, from the pins).
//
// Pipeline (clocks after the pixel's enable): 0 counters -> text RAM and chart RAM addresses;
// 1 RAM data -> font ROM address; 2 font row -> 3 colour; the pins change at the next enable, so the
// picture and both syncs come out exactly one pixel late.
module tt_vga #(
    parameter FONT_INIT = "tt_font.hex"
)(
    input  logic        clk,
    input  logic        rst_n,
    output logic [10:0] va,
    input  logic [9:0]  vq,             // {attr, char}, a clock after va
    input  logic [10:0] hl_lo,
    input  logic [10:0] hl_hi,
    // the chart RAM's write side
    input  logic        cw_en,
    input  logic [27:0] cw_d,
    output logic [3:0]  vga_r,
    output logic [3:0]  vga_g,
    output logic [3:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        px_de,          // (tests) the pixel now on the pins is visible, at (px_x, px_y)
    output logic [9:0]  px_x,
    output logic [9:0]  px_y
);
    localparam int H_VIS = 640, H_FP = 16, H_SY = 96, H_TOT = 800;
    localparam int V_VIS = 480, V_FP = 10, V_SY = 2,  V_TOT = 525;
    localparam logic [11:0] C_BG = 12'h000, C_CHART = 12'h011, C_GRID = 12'h133, C_F0 = 12'hFE0;

    logic [7:0] font [1024];
    initial $readmemh(FONT_INIT, font);

    // chart RAM: 640 columns
    logic [27:0] chart [640];
    logic [9:0]  wptr, cra;
    logic [27:0] cq;
    initial for (int k = 0; k < 640; k++) chart[k] = '0;      // (the bitstream's BRAM contents)
    always_ff @(posedge clk) begin
        if (cw_en) chart[wptr == 10'd639 ? 10'd0 : wptr + 10'd1] <= cw_d;
        cq <= chart[cra];
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)     wptr <= 10'd639;
        else if (cw_en) wptr <= (wptr == 10'd639) ? 10'd0 : wptr + 10'd1;
    end

    logic [1:0] div;
    logic       ce;
    logic [9:0] hc, vc;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            div <= '0; hc <= '0; vc <= '0;
        end else begin
            div <= div + 1'b1;
            if (ce) begin
                if (hc == 10'(H_TOT - 1)) begin
                    hc <= '0;
                    vc <= vc == 10'(V_TOT - 1) ? '0 : vc + 10'd1;
                end else hc <= hc + 10'd1;
            end
        end
    end
    assign ce = &div;

    // stage 0: addresses (at ce)
    logic       vis, txt, hs, vs;
    always_comb begin
        vis = hc < 10'(H_VIS) && vc < 10'(V_VIS);
        txt = vc < 10'd288;
        hs  = !(hc >= 10'(H_VIS + H_FP) && hc < 10'(H_VIS + H_FP + H_SY));
        vs  = !(vc >= 10'(V_VIS + V_FP) && vc < 10'(V_VIS + V_FP + V_SY));
    end
    logic        txt1, txt2, inv2;
    // the sync and blanking pipeline starts idle (the bitstream's INIT values): without this the pins
    // showed three pixels of whatever the stages held, a spurious VS/HS pulse, right after power-up
    logic        vis1 = 1'b0, vis2 = 1'b0, vis3 = 1'b0;
    logic        hs1 = 1'b1, hs2 = 1'b1, hs3 = 1'b1, vs1 = 1'b1, vs2 = 1'b1, vs3 = 1'b1;
    logic [9:0]  x1, y1, x2, y2, x3, y3;
    logic [10:0] cell1;
    logic [2:0]  attr2;
    logic [27:0] cq2;
    logic [7:0]  frow;
    logic [11:0] col3;
    always_ff @(posedge clk) begin
        if (ce) begin
            va   <= 11'(vc[9:4]) * 11'd80 + 11'(hc[9:3]);
            cra  <= (10'(wptr) + 10'd1 + hc >= 10'd640) ? wptr + 10'd1 + hc - 10'd640 : wptr + 10'd1 + hc;
            cell1 <= 11'(vc[9:4]) * 11'd80 + 11'(hc[9:3]);
            vis1 <= vis; txt1 <= txt; hs1 <= hs; vs1 <= vs; x1 <= hc; y1 <= vc;
        end
    end
    // clock 1 after ce: vq / cq valid at clock 2 (address registered at ce, RAM read on the next edge)
    logic ce1, ce2, ce3;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin ce1 <= 1'b0; ce2 <= 1'b0; ce3 <= 1'b0; end
        else begin ce1 <= ce; ce2 <= ce1; ce3 <= ce2; end
    end
    always_ff @(posedge clk) begin
        if (ce2) begin                  // vq, cq hold the pixel's cell and column
            frow  <= font[{vq[6:0], y1[3:1]}];
            attr2 <= vq[9:7];
            inv2  <= cell1 >= hl_lo && cell1 < hl_hi;
            cq2   <= cq;
            vis2 <= vis1; txt2 <= txt1; hs2 <= hs1; vs2 <= vs1; x2 <= x1; y2 <= y1;
        end
        if (ce3) begin
            logic        bit_;
            logic [11:0] fg;
            logic [6:0]  f1, f2, f3, h;
            logic [4:0]  p;
            logic        v, snd;
            bit_ = frow[3'd7 - x2[2:0]];
            case (attr2)
                3'd0: fg = 12'h888;
                3'd1: fg = 12'hEEE;
                3'd2: fg = 12'h4E6;
                3'd3: fg = 12'h4DF;
                3'd4: fg = 12'hFD2;
                default: fg = 12'h69F;
            endcase
            {snd, v, f1, f2, f3, p} = cq2;
            h = 7'(10'd479 - y2);
            if (txt2)
                col3 <= inv2 ? (bit_ ? C_BG : fg) : (bit_ ? fg : C_BG);
            else if (y2 < 10'd320)
                col3 <= (v && 10'd319 - y2 == 10'(p)) ? C_F0 : C_CHART;
            else if (10'd479 - y2 == 10'(f1)) col3 <= snd ? 12'hF44 : 12'h822;
            else if (10'd479 - y2 == 10'(f2)) col3 <= snd ? 12'h4F4 : 12'h282;
            else if (10'd479 - y2 == 10'(f3)) col3 <= snd ? 12'h48F : 12'h248;
            else if ((10'd479 - y2) == 10'd31 || (10'd479 - y2) == 10'd62 || (10'd479 - y2) == 10'd93 || (10'd479 - y2) == 10'd125 || (10'd479 - y2) == 10'd156)
                col3 <= C_GRID;
            else col3 <= C_CHART;
            vis3 <= vis2; hs3 <= hs2; vs3 <= vs2; x3 <= x2; y3 <= y2;
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            {vga_r, vga_g, vga_b} <= '0; vga_hs <= 1'b1; vga_vs <= 1'b1; px_de <= 1'b0; px_x <= '0; px_y <= '0;
        end else if (ce) begin
            {vga_r, vga_g, vga_b} <= vis3 ? col3 : 12'd0;
            vga_hs <= hs3;
            vga_vs <= vs3;
            px_de  <= vis3;
            px_x   <= x3;
            px_y   <= y3;
        end
    end
endmodule

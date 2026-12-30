// The display: 640x480 at 60 Hz (a pixel every other 50 MHz clock), and the WARP that cancels
// the shake (vs_model.warp / screen).
//
// Each output line is made just before it is shown, into one of two line buffers (RGB, 8 bits
// a colour): for every output pixel (u, v) the frame on the screen is sampled at
//     sx = A00 (u-160) - A10 (v-120) + tx + 160,   sy = A10 (u-160) + A00 (v-120) + ty + 120
// (Q16; A00 = zoom (1 + z), A10 = zoom r, from the frame's correction), bilinear in 1/16 pixels
// on luma and on chroma, then YCbCr -> RGB. A pixel takes 2 clocks: the first reads the luma
// word holding x and the chroma sample at x (two rows each, ports A and B), the second the word
// holding x+1 and the chroma sample at x+1. Outside the frame: black.
//
// Layouts (SW[15:14], taken at each vsync):
//   0  stabilized, each pixel doubled (640x480): a line is made every 2 display lines
//   1  the original frame, doubled
//   2, 3  side by side at 1x: original on the left, stabilized on the right, rows 120..359;
//      both halves of a line (640 pixels, 1280 clocks) are made in the display line before
// The sampling map is worked out at each vsync from the correction of the frame on the screen
// (shown_corr), the crop zoom (zoom = 1: 7/8, a 1.14x crop) and bypass (no correction).
module vs_disp import vs_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [1:0]  layout_sw,
    input  logic        zoom_sw,
    input  logic        bypass_sw,
    input  corr_t       shown_corr,
    input  logic        shown_ok,     // a frame is on the screen
    output logic        vsync_pulse,  // to the buffer controller: swap now
    // the frame on the screen (vs_fbuf, FB_LAT)
    output logic [13:0] dy_a,
    output logic [13:0] dy_b,
    input  logic [63:0] dy_qa,
    input  logic [63:0] dy_qb,
    output logic [14:0] dc_a,
    output logic [14:0] dc_b,
    input  logic [15:0] dc_qa,
    input  logic [15:0] dc_qb,
    output logic [3:0]  vga_r,
    output logic [3:0]  vga_g,
    output logic [3:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs
);
    localparam int HA = 640, HFP = 16, HSY = 96, HBP = 48, HT = HA + HFP + HSY + HBP;   // 800
    localparam int VA = 480, VFP = 10, VSY = 2, VBP = 33, VT = VA + VFP + VSY + VBP;    // 525

    logic       pe;
    logic [9:0] hx, vy;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin pe <= 1'b0; hx <= '0; vy <= '0; end
        else begin
            pe <= !pe;
            if (pe) begin
                if (hx == 10'(HT - 1)) begin
                    hx <= '0;
                    vy <= (vy == 10'(VT - 1)) ? '0 : vy + 1'b1;
                end else hx <= hx + 1'b1;
            end
        end
    end
    assign vsync_pulse = pe && hx == 0 && vy == 10'(VA);

    // ---- the frame's settings, a clock after vsync (the swap has happened) ---------------------------
    logic        vs_d1;
    logic [1:0]  lay;
    logic        on;
    logic signed [31:0] a00, a10, ttx, tty;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            vs_d1 <= 1'b0; lay <= '0; on <= 1'b0; a00 <= 32'sd65536; a10 <= '0; ttx <= '0; tty <= '0;
        end else begin
            vs_d1 <= vsync_pulse;
            if (vs_d1) begin
                automatic corr_t c = bypass_sw ? '0 : shown_corr;
                automatic logic signed [17:0] zf = zoom_sw ? 18'sd57344 : 18'sd65536;
                automatic logic signed [35:0] p0 = zf * (18'sd65536 + 18'(c.z));
                automatic logic signed [35:0] p1 = zf * 18'(c.r);
                lay <= layout_sw;
                on  <= shown_ok;
                a00 <= 32'(p0 >>> 16);
                a10 <= 32'(p1 >>> 16);
                ttx <= 32'(c.tx) <<< 12;
                tty <= 32'(c.ty) <<< 12;
            end
        end
    end

    // ---- line jobs ----------------------------------------------------------------------------------
    typedef enum logic [1:0] {J_IDLE, J_SET, J_RUN} jst_t;
    jst_t        js;
    logic        j_two, j_stab, j_slot;    // a second job follows; this one's map; its line buffer
    logic [8:0]  j_v;
    logic [9:0]  j_off;
    logic [8:0]  j_u;
    logic        ph;
    logic signed [31:0] sx, sy, ma00, ma10;
    // a line job starts at the start of a display line: the line shown two display lines later
    // (doubled layouts) or on the next display line (side by side)
    logic       trig2, trig1;
    logic [8:0] tv2, tv1;
    assign trig2 = pe && hx == 0 && !lay[1] && (vy == 10'(VT - 2) || (!vy[0] && vy <= 10'(VA - 4)));
    assign tv2   = (vy == 10'(VT - 2)) ? 9'd0 : 9'(vy >> 1) + 9'd1;
    assign trig1 = pe && hx == 0 && lay[1] && vy >= 10'd119 && vy <= 10'd358;
    assign tv1   = 9'(vy - 10'd119);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            js <= J_IDLE; j_two <= 1'b0; j_stab <= 1'b0; j_slot <= 1'b0; j_v <= '0; j_off <= '0; j_u <= '0;
            ph <= 1'b0; sx <= '0; sy <= '0; ma00 <= '0; ma10 <= '0;
        end else begin
            if (trig2) begin
                js <= J_SET; j_two <= 1'b0; j_stab <= lay == 2'd0; j_slot <= tv2[0]; j_v <= tv2; j_off <= '0;
            end else if (trig1) begin
                js <= J_SET; j_two <= 1'b1; j_stab <= 1'b0; j_slot <= tv1[0]; j_v <= tv1; j_off <= '0;
            end else case (js)
                J_SET: begin
                    // the line's first sample point
                    automatic logic signed [31:0] A0 = j_stab ? a00 : 32'sd65536;
                    automatic logic signed [31:0] A1 = j_stab ? a10 : 32'sd0;
                    automatic logic signed [31:0] T0 = j_stab ? ttx : 32'sd0;
                    automatic logic signed [31:0] T1 = j_stab ? tty : 32'sd0;
                    automatic logic signed [31:0] dv = 32'(j_v) - 32'sd120;
                    ma00 <= A0; ma10 <= A1;
                    sx <= -(A0 <<< 7) - (A0 <<< 5) - A1 * dv + T0 + (32'sd160 <<< 16);
                    sy <= -(A1 <<< 7) - (A1 <<< 5) + A0 * dv + T1 + (32'sd120 <<< 16);
                    j_u <= '0; ph <= 1'b0;
                    js <= J_RUN;
                end
                J_RUN: begin
                    ph <= !ph;
                    if (!ph) begin
                        sx <= sx + ma00; sy <= sy + ma10;
                    end else begin
                        if (j_u == 9'd319) begin
                            if (j_two) begin j_two <= 1'b0; j_stab <= 1'b1; j_off <= 10'd320; js <= J_SET; end
                            else js <= J_IDLE;
                        end
                        j_u <= j_u + 1'b1;
                    end
                end
                default: ;
            endcase
        end
    end

    // ---- a pixel's reads: derived on ph = 0, phase-0 reads on ph = 1, phase-1 reads on ph = 0 ---------
    logic        d_v, d_ok;
    logic [13:0] d_y0b, d_y1b;      // row bases (y * 40)
    logic [5:0]  d_x0w, d_x1w;
    logic [2:0]  d_o0, d_o1;
    logic [14:0] d_c0b, d_c1b;      // chroma row bases (cy * 160)
    logic [7:0]  d_cx0, d_cx1;
    logic [3:0]  d_fx, d_fy, d_cfx, d_cfy;
    logic [10:0] d_lb;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            d_v <= 1'b0; d_ok <= 1'b0; d_y0b <= '0; d_y1b <= '0; d_x0w <= '0; d_x1w <= '0; d_o0 <= '0; d_o1 <= '0;
            d_c0b <= '0; d_c1b <= '0; d_cx0 <= '0; d_cx1 <= '0; d_fx <= '0; d_fy <= '0; d_cfx <= '0; d_cfy <= '0; d_lb <= '0;
        end else if (!ph) begin
            automatic logic signed [15:0] ix = 16'(sx >>> 16);
            automatic logic signed [15:0] iy = 16'(sy >>> 16);
            automatic logic signed [14:0] icx = 15'(sx >>> 17);
            automatic logic signed [14:0] icy = 15'(sy >>> 17);
            automatic logic [8:0] x0 = (ix < 0) ? 9'd0 : (ix > 16'sd319) ? 9'd319 : 9'(ix);
            automatic logic [7:0] y0 = (iy < 0) ? 8'd0 : (iy > 16'sd239) ? 8'd239 : 8'(iy);
            automatic logic [8:0] x1 = (x0 == 9'd319) ? x0 : x0 + 1'b1;
            automatic logic [7:0] y1 = (y0 == 8'd239) ? y0 : y0 + 1'b1;
            automatic logic [7:0] cx0 = (icx < 0) ? 8'd0 : (icx > 15'sd159) ? 8'd159 : 8'(icx);
            automatic logic [6:0] cy0 = (icy < 0) ? 7'd0 : (icy > 15'sd119) ? 7'd119 : 7'(icy);
            automatic logic [7:0] cx1 = (cx0 == 8'd159) ? cx0 : cx0 + 1'b1;
            automatic logic [6:0] cy1 = (cy0 == 7'd119) ? cy0 : cy0 + 1'b1;
            d_v   <= js == J_RUN;
            d_ok  <= ix >= 0 && ix <= 16'sd319 && iy >= 0 && iy <= 16'sd239;
            d_y0b <= 14'(y0) * 14'(YWPR);
            d_y1b <= 14'(y1) * 14'(YWPR);
            d_x0w <= 6'(x0 >> 3); d_x1w <= 6'(x1 >> 3);
            d_o0  <= x0[2:0];     d_o1  <= x1[2:0];
            d_c0b <= 15'(cy0) * 15'd160;
            d_c1b <= 15'(cy1) * 15'd160;
            d_cx0 <= cx0; d_cx1 <= cx1;
            d_fx  <= sx[15:12]; d_fy <= sy[15:12];
            d_cfx <= sx[16:13]; d_cfy <= sy[16:13];
            d_lb  <= {j_slot, 10'(j_off + 10'(j_u))};
        end else d_v <= d_v;
    end
    // ph = 1: phase-0 words; ph = 0: phase-1 words (of the pixel in d_*)
    logic rd0, rd1;
    assign rd0 = ph && d_v;
    assign rd1 = !ph && d_v;
    assign dy_a = d_y0b + 14'(rd0 ? d_x0w : d_x1w);
    assign dy_b = d_y1b + 14'(rd0 ? d_x0w : d_x1w);
    assign dc_a = d_c0b + 15'(rd0 ? d_cx0 : d_cx1);
    assign dc_b = d_c1b + 15'(rd0 ? d_cx0 : d_cx1);
    // the reads' tags, FB_LAT clocks
    typedef struct packed {
        logic        v0, v1;
        logic        ok;
        logic [2:0]  o0, o1;
        logic [3:0]  fx, fy, cfx, cfy;
        logic [10:0] lb;
    } tag_t;
    tag_t tg [FB_LAT];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) for (int k = 0; k < FB_LAT; k++) tg[k] <= '0;
        else begin
            tg[0] <= '{v0: rd0, v1: rd1, ok: d_ok, o0: d_o0, o1: d_o1, fx: d_fx, fy: d_fy, cfx: d_cfx, cfy: d_cfy, lb: d_lb};
            for (int k = 1; k < FB_LAT; k++) tg[k] <= tg[k-1];
        end
    end
    // ---- collect, bilinear, RGB -----------------------------------------------------------------------
    tag_t        ct;
    assign ct = tg[FB_LAT - 1];
    logic [7:0]  y00, y10, cb00, cr00, cb10, cr10;
    logic        c1v, c1ok;
    logic [10:0] c1lb;
    logic [3:0]  c1fy, c1cfy;
    logic [11:0] h0, h1, hb0, hb1, hr0, hr1;
    function automatic logic [7:0] byte_of(input logic [63:0] w, input logic [2:0] o);
        return w[{o, 3'b000} +: 8];
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            y00 <= '0; y10 <= '0; cb00 <= '0; cr00 <= '0; cb10 <= '0; cr10 <= '0; c1v <= 1'b0; c1ok <= 1'b0;
            c1lb <= '0; c1fy <= '0; c1cfy <= '0; h0 <= '0; h1 <= '0; hb0 <= '0; hb1 <= '0; hr0 <= '0; hr1 <= '0;
        end else begin
            c1v <= 1'b0;
            if (ct.v0) begin
                y00 <= byte_of(dy_qa, ct.o0); y10 <= byte_of(dy_qb, ct.o0);
                cb00 <= dc_qa[7:0]; cr00 <= dc_qa[15:8]; cb10 <= dc_qb[7:0]; cr10 <= dc_qb[15:8];
            end
            if (ct.v1) begin
                automatic logic [4:0] wx = 5'd16 - 5'(ct.fx);
                automatic logic [4:0] wc = 5'd16 - 5'(ct.cfx);
                automatic logic [7:0] y01 = byte_of(dy_qa, ct.o1);
                automatic logic [7:0] y11 = byte_of(dy_qb, ct.o1);
                c1v <= 1'b1; c1ok <= ct.ok; c1lb <= ct.lb; c1fy <= ct.fy; c1cfy <= ct.cfy;
                h0  <= 12'(y00) * 12'(wx) + 12'(y01) * 12'(ct.fx);
                h1  <= 12'(y10) * 12'(wx) + 12'(y11) * 12'(ct.fx);
                hb0 <= 12'(cb00) * 12'(wc) + 12'(dc_qa[7:0]) * 12'(ct.cfx);
                hb1 <= 12'(cb10) * 12'(wc) + 12'(dc_qb[7:0]) * 12'(ct.cfx);
                hr0 <= 12'(cr00) * 12'(wc) + 12'(dc_qa[15:8]) * 12'(ct.cfx);
                hr1 <= 12'(cr10) * 12'(wc) + 12'(dc_qb[15:8]) * 12'(ct.cfx);
            end
        end
    end
    logic        c2v, c2ok;
    logic [10:0] c2lb;
    logic [7:0]  c2y, c2cb, c2cr;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin c2v <= 1'b0; c2ok <= 1'b0; c2lb <= '0; c2y <= '0; c2cb <= '0; c2cr <= '0; end
        else begin
            automatic logic [4:0] wy = 5'd16 - 5'(c1fy);
            automatic logic [4:0] wcy = 5'd16 - 5'(c1cfy);
            automatic logic [16:0] ty = 17'(h0) * 17'(wy) + 17'(h1) * 17'(c1fy) + 17'd128;
            automatic logic [16:0] tb = 17'(hb0) * 17'(wcy) + 17'(hb1) * 17'(c1cfy) + 17'd128;
            automatic logic [16:0] tr = 17'(hr0) * 17'(wcy) + 17'(hr1) * 17'(c1cfy) + 17'd128;
            c2v <= c1v; c2ok <= c1ok; c2lb <= c1lb;
            c2y <= ty[15:8]; c2cb <= tb[15:8]; c2cr <= tr[15:8];
        end
    end
    logic        lb_we;
    logic [10:0] lb_wa;
    logic [23:0] lb_wd;
    function automatic logic [7:0] clip8(input logic signed [11:0] v);
        return (v < 0) ? 8'd0 : (v > 12'sd255) ? 8'd255 : 8'(v);
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin lb_we <= 1'b0; lb_wa <= '0; lb_wd <= '0; end
        else begin
            automatic logic signed [11:0] yy = 12'(c2y);
            automatic logic signed [11:0] cb = 12'(c2cb) - 12'sd128;
            automatic logic signed [11:0] cr = 12'(c2cr) - 12'sd128;
            automatic logic signed [19:0] rr = (20'sd359 * 20'(cr) + 20'sd128) >>> 8;
            automatic logic signed [19:0] gg = (-20'sd88 * 20'(cb) - 20'sd183 * 20'(cr) + 20'sd128) >>> 8;
            automatic logic signed [19:0] bb = (20'sd454 * 20'(cb) + 20'sd128) >>> 8;
            lb_we <= c2v;
            lb_wa <= c2lb;
            lb_wd <= c2ok ? {clip8(yy + 12'(rr)), clip8(yy + 12'(gg)), clip8(yy + 12'(bb))} : 24'd0;
        end
    end
    // the two line buffers: slot * 640 + pixel (1024 apart: bit 10 is the slot)
    logic [10:0] lb_ra;
    logic [23:0] lb_rd;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [23:0] lb_rd_a;
    /* verilator lint_on UNUSEDSIGNAL */
    vs_ram #(.W (24), .D (2048)) u_lb (.clk, .a_we (lb_we), .a_addr (lb_wa), .a_wd (lb_wd), .a_rd (lb_rd_a),
                                       .b_addr (lb_ra), .b_rd (lb_rd));

    // ---- pixels out: s1 where, s2 line buffer, s3 dither -> pins ---------------------------------------
    logic       s1_in, s1_hs, s1_vs;
    logic [1:0] s1_d;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin s1_in <= 1'b0; s1_hs <= 1'b1; s1_vs <= 1'b1; s1_d <= '0; lb_ra <= '0; end
        else begin
            if (!lay[1]) begin
                s1_in <= on && hx < 10'(HA) && vy < 10'(VA);
                lb_ra <= {vy[1], 10'(hx >> 1)};
            end else begin
                automatic logic [9:0] r = vy - 10'd120;
                s1_in <= on && hx < 10'(HA) && vy >= 10'd120 && vy < 10'd360;
                lb_ra <= {r[0], hx};
            end
            s1_d  <= {vy[0], hx[0]};
            s1_hs <= !(hx >= 10'(HA + HFP) && hx < 10'(HA + HFP + HSY));
            s1_vs <= !(vy >= 10'(VA + VFP) && vy < 10'(VA + VFP + VSY));
        end
    end
    logic       s2_in, s2_hs, s2_vs;
    logic [1:0] s2_d;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin s2_in <= 1'b0; s2_hs <= 1'b1; s2_vs <= 1'b1; s2_d <= '0; end
        else begin s2_in <= s1_in; s2_hs <= s1_hs; s2_vs <= s1_vs; s2_d <= s1_d; end
    end
    function automatic logic [3:0] to4(input logic [7:0] c, input logic [1:0] d);
        logic [8:0] w;
        case (d)                       // 2x2 ordered dither: offsets 0, 8 / 12, 4
            2'b00: w = 9'(c) + 9'd0;
            2'b01: w = 9'(c) + 9'd8;
            2'b10: w = 9'(c) + 9'd12;
            default: w = 9'(c) + 9'd4;
        endcase
        return (w > 9'd255) ? 4'hF : w[7:4];
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin vga_r <= '0; vga_g <= '0; vga_b <= '0; vga_hs <= 1'b1; vga_vs <= 1'b1; end
        else begin
            vga_hs <= s2_hs; vga_vs <= s2_vs;
            vga_r <= s2_in ? to4(lb_rd[23:16], s2_d) : 4'd0;
            vga_g <= s2_in ? to4(lb_rd[15:8], s2_d) : 4'd0;
            vga_b <= s2_in ? to4(lb_rd[7:0], s2_d) : 4'd0;
        end
    end
endmodule

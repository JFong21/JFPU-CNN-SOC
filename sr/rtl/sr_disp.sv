// The display: 640x480 at 60 Hz (a pixel every other 50 MHz clock) showing the frame on the
// screen as the network made it, as plain bicubic (or nearest), or both (sr_model.screen()).
//
// Each HR row (320 pixels) is made just before it is shown, into one of two line buffers (RGB, 8
// bits a colour), by a LINE JOB:
//   V  the vertical pass: for each LR column c, the bicubic column sum
//          V[c] = sum_t wv[t] * Y[mirror(k - 2 + ph + t)][c]      (HR row 2k + ph)
//      (4 taps, 2 luma reads a clock on ports A and B), the LR pixel Y[k][c] (for nearest), and
//      the chroma rows' vertical blend (x4 bilinear: sample row (2 row - 3) / 8), into small line
//      memories. V goes into 4 banks by index (c + 2) mod 4, with the mirrored edge copies
//      (V[-1] = V[0], V[-2] = V[1], V[160] = V[159], V[161] = V[158]) written beside it, so the
//      horizontal pass reads its 4 taps in one clock.
//   H  one HR pixel a clock: bicubic b = clamp((sum_t wh[t] V[k - 2 + ph + t] + 2^13) >> 14),
//      the residual r (from the frame buffer), the network's pixel clamp(b + r) (or 128 + 4 r with
//      resview), the comparison pixel (b or the LR pixel), the chroma, YCbCr -> RGB; side by
//      side, the 320 comparison pixels then the 320 network pixels.
// Layouts (taken at each vsync):
//   0  the network's picture doubled; 1  the comparison doubled; a job every 2 display lines
//   2  split: comparison left of HR column div, a white line on it, the network right of it
//   3  side by side at 1x on rows 120..359: a job on each display line before
module sr_disp import sr_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [1:0]  layout_sw,
    input  logic        nearest_sw,
    input  logic        resview_sw,
    input  logic [8:0]  div_sw,
    input  logic        shown_ok,     // a frame is on the screen
    output logic        vsync_pulse,  // to the buffer controller: swap now
    // the frame on the screen (sr_fbuf, FB_LAT)
    output logic [14:0] dy_a,
    output logic [14:0] dy_b,
    input  logic [7:0]  dy_qa,
    input  logic [7:0]  dy_qb,
    output logic [12:0] dc_a,
    input  logic [15:0] dc_qa,
    output logic [15:0] dr_b,
    input  logic [17:0] dr_qb,
    output logic [3:0]  vga_r,
    output logic [3:0]  vga_g,
    output logic [3:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs
);
    localparam int HA = 640, HFP = 16, HSY = 96, HBP = 48, HT = HA + HFP + HSY + HBP;   // 800
    localparam int VA = 480, VFP = 10, VSY = 2, VBP = 33, VT = VA + VFP + VSY + VBP;    // 525
    localparam int RL = FB_LAT + 1;     // a read's data, counted from the clock its address is made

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

    // ---- the frame's settings, a clock after vsync (the swap has happened) ----------------------------
    logic       vs_d1, on, near, rview;
    logic [1:0] lay;
    logic [8:0] div;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin vs_d1 <= 1'b0; on <= 1'b0; near <= 1'b0; rview <= 1'b0; lay <= '0; div <= 9'd160; end
        else begin
            vs_d1 <= vsync_pulse;
            if (vs_d1) begin
                on <= shown_ok; near <= nearest_sw; rview <= resview_sw; lay <= layout_sw;
                div <= (div_sw > 9'd320) ? 9'd320 : div_sw;
            end
        end
    end

    // ---- line jobs --------------------------------------------------------------------------------------
    typedef enum logic [2:0] {J_IDLE, J_SET, J_V, J_VW, J_H, J_HW} jst_t;
    jst_t       js;
    logic       j_two, j_slot, j_half;
    logic [7:0] j_row;                  // the HR row 0..239
    logic [8:0] ic;                     // issue counter
    logic [5:0] wait_n;
    logic       trig2, trig1;
    logic [7:0] tv2, tv1;
    assign trig2 = pe && hx == 0 && lay != 2'd3 && (vy == 10'(VT - 2) || (!vy[0] && vy <= 10'(VA - 4)));
    assign tv2   = (vy == 10'(VT - 2)) ? 8'd0 : 8'(vy >> 1) + 8'd1;
    assign trig1 = pe && hx == 0 && lay == 2'd3 && vy >= 10'd119 && vy <= 10'd358;
    assign tv1   = 8'(vy - 10'd119);

    // the job's rows: luma taps mirror(k - 2 + ph + t), chroma rows of sample (2 row - 3) / 8
    function automatic logic [6:0] mir(input logic signed [8:0] i);
        if (i < 0)        return 7'(-1 - i);
        else if (i >= H)  return 7'(2 * H - 1 - i);
        else              return 7'(i);
    endfunction
    logic [14:0] roff [4];              // row * 160 of the 4 luma taps
    logic [6:0]  kr;                    // the LR row k (nearest)
    logic        ph;
    logic [12:0] coff0, coff1;          // chroma row * 80
    logic [2:0]  cfy;
    logic signed [8:0] wv [4];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            js <= J_IDLE; j_two <= 1'b0; j_slot <= 1'b0; j_half <= 1'b0; j_row <= '0; ic <= '0; wait_n <= '0;
            for (int t = 0; t < 4; t++) begin roff[t] <= '0; wv[t] <= '0; end
            kr <= '0; ph <= 1'b0; coff0 <= '0; coff1 <= '0; cfy <= '0;
        end else begin
            if (trig2 || trig1) begin
                js <= J_SET; j_two <= trig1; j_slot <= trig1 ? tv1[0] : tv2[0]; j_row <= trig1 ? tv1 : tv2;
                j_half <= 1'b0;
            end else case (js)
                J_SET: begin
                    automatic logic signed [8:0] base = $signed({2'b0, j_row[7:1]}) - 9'sd2 + $signed({8'd0, j_row[0]});
                    automatic logic signed [9:0] ct = $signed({2'b0, j_row}) * 2 - 10'sd3;
                    automatic logic signed [9:0] c0 = ct >>> 3;
                    automatic logic [5:0] y0 = (c0 < 0) ? 6'd0 : 6'(c0);
                    automatic logic [5:0] y1 = (c0 + 1 > 10'sd59) ? 6'd59 : (c0 + 1 < 0) ? 6'd0 : 6'(c0 + 1);
                    for (int t = 0; t < 4; t++) roff[t] <= 15'(mir(base + 9'(t))) * 15'(W);
                    kr <= j_row[7:1]; ph <= j_row[0];
                    coff0 <= 13'(y0) * 13'(CW); coff1 <= 13'(y1) * 13'(CW); cfy <= 3'(ct);
                    if (!j_row[0]) begin wv[0] <= -9'sd3; wv[1] <= 9'sd29;  wv[2] <= 9'sd111; wv[3] <= -9'sd9; end
                    else           begin wv[0] <= -9'sd9; wv[1] <= 9'sd111; wv[2] <= 9'sd29;  wv[3] <= -9'sd3; end
                    js <= J_V; ic <= '0;
                end
                J_V: begin
                    if (ic == 9'(2 * W - 1)) begin js <= J_VW; wait_n <= 6'(RL + 3); end
                    ic <= ic + 1'b1;
                end
                J_VW: if (wait_n == 0) begin js <= J_H; ic <= '0; end else wait_n <= wait_n - 1'b1;
                J_H: begin
                    if (ic == 9'(HW - 1)) begin
                        ic <= '0;
                        if (j_two && !j_half) j_half <= 1'b1;
                        else begin js <= J_HW; wait_n <= 6'd12; end
                    end else ic <= ic + 1'b1;
                end
                J_HW: if (wait_n == 0) js <= J_IDLE; else wait_n <= wait_n - 1'b1;
                default: ;
            endcase
        end
    end

    // ---- V: reads ----------------------------------------------------------------------------------------
    // issue ic: luma column ic >> 1, taps 0/1 (ic even) or 2/3 (odd) on ports A/B;
    // chroma (ic < 160): column ic >> 1, row 0 (even) or 1 (odd) on chroma port A
    logic [RL-1:0] vp_v, vp_odd, vp_cv;
    logic [7:0]    vp_c [RL];
    logic [6:0]    vp_cc [RL];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dy_a <= '0; dy_b <= '0; dc_a <= '0; vp_v <= '0; vp_odd <= '0; vp_cv <= '0;
            for (int i = 0; i < RL; i++) begin vp_c[i] <= '0; vp_cc[i] <= '0; end
        end else begin
            automatic logic issue = js == J_V;
            automatic logic [7:0] col = 8'(ic >> 1);
            if (issue) begin
                dy_a <= (ic[0] ? roff[2] : roff[0]) + 15'(col);
                dy_b <= (ic[0] ? roff[3] : roff[1]) + 15'(col);
                if (ic < 9'(2 * CW)) dc_a <= (ic[0] ? coff1 : coff0) + 13'(col);
            end
            vp_v   <= {vp_v[RL-2:0], issue};
            vp_odd <= {vp_odd[RL-2:0], ic[0]};
            vp_cv  <= {vp_cv[RL-2:0], issue && ic < 9'(2 * CW)};
            vp_c[0] <= col; vp_cc[0] <= 7'(col);
            for (int i = 1; i < RL; i++) begin vp_c[i] <= vp_c[i - 1]; vp_cc[i] <= vp_cc[i - 1]; end
        end
    end

    // ---- V: sums into the line memories --------------------------------------------------------------------
    // which weight a port's data takes: even issue taps 0 (A) / 1 (B), odd 2 / 3
    logic               dv_e, dv_o, cv_e, cv_o;
    logic signed [16:0] pa, pb, vacc, vsum;
    logic [7:0]         vnear;
    logic [7:0]         ca_cb, ca_cr;           // chroma row 0's sample
    logic [10:0]        cb_v, cr_v;
    assign dv_e = vp_v[RL-1] && !vp_odd[RL-1];
    assign dv_o = vp_v[RL-1] && vp_odd[RL-1];
    assign cv_e = vp_cv[RL-1] && !vp_odd[RL-1];
    assign cv_o = vp_cv[RL-1] && vp_odd[RL-1];
    assign pa   = 17'(wv[{vp_odd[RL-1], 1'b0}] * $signed({9'd0, dy_qa}));
    assign pb   = 17'(wv[{vp_odd[RL-1], 1'b1}] * $signed({9'd0, dy_qb}));
    assign vsum = vacc + pa + pb;
    assign cb_v = 11'(ca_cb) * 11'(4'd8 - {1'b0, cfy}) + 11'(dc_qa[7:0]) * 11'(cfy);
    assign cr_v = 11'(ca_cr) * 11'(4'd8 - {1'b0, cfy}) + 11'(dc_qa[15:8]) * 11'(cfy);
    always_ff @(posedge clk) begin
        if (dv_e) begin
            vacc <= pa + pb;
            if (ph) vnear <= dy_qb;                     // odd row: tap 1 is row k
        end
        if (cv_e) begin ca_cb <= dc_qa[7:0]; ca_cr <= dc_qa[15:8]; end
    end
    // the bicubic column sums: 4 banks of 41 by index i = c + 2 (bank i mod 4, word i / 4); the
    // edge copies go to another bank in the same clock. Each bank: one write, one read a clock.
    logic [7:0] vi, vci;                // the column's index, its copy's index
    logic       vc_on;
    always_comb begin
        vi = vp_c[RL-1] + 8'd2;
        vc_on = 1'b1;
        case (vp_c[RL-1])
            8'd0:    vci = 8'd1;        // V[-1]
            8'd1:    vci = 8'd0;        // V[-2]
            8'd159:  vci = 8'd162;      // V[160]
            8'd158:  vci = 8'd163;      // V[161]
            default: begin vci = '0; vc_on = 1'b0; end
        endcase
    end
    logic signed [16:0] vbq [4];        // each bank's read data (h2)
    logic [7:0]         h1_i0;          // first tap's index (k + ph), from h1
    for (genvar b = 0; b < 4; b++) begin : g_vb
        logic signed [16:0] mem [41];
        logic [5:0] ra;
        logic [1:0] off;                // the tap this bank holds: (b - i0) mod 4
        logic [7:0] i;
        assign off = 2'(b) - h1_i0[1:0];
        assign i   = h1_i0 + {6'd0, off};
        assign ra  = i[7:2];
        always_ff @(posedge clk) begin
            if (dv_o && vi[1:0] == 2'(b))                  mem[vi[7:2]]  <= vsum;
            else if (dv_o && vc_on && vci[1:0] == 2'(b))   mem[vci[7:2]] <= vsum;
            vbq[b] <= mem[ra];
        end
    end
    logic [7:0] vn [W];
    always_ff @(posedge clk) if (dv_o) vn[vp_c[RL-1]] <= ph ? vnear : dy_qa;   // even row: tap 2 is row k
    // chroma: 2 banks of 41 by index i = cc + 1 (bank i mod 2); copies C[-1] (0) and C[80] (81)
    logic [6:0] ci_m;
    assign ci_m = vp_cc[RL-1] + 7'd1;
    logic [21:0] vcq [2];               // {cr, cb} read data (h2)
    logic [6:0]  h1_ci;                 // first chroma index (i0 + 1), from h1
    for (genvar b = 0; b < 2; b++) begin : g_vc
        logic [21:0] mem [41];
        logic [5:0]  ra;
        assign ra = (h1_ci[0] == 1'(b)) ? 6'(h1_ci >> 1) : 6'((h1_ci + 7'd1) >> 1);
        always_ff @(posedge clk) begin
            if (cv_o && ci_m[0] == 1'(b)) mem[ci_m[6:1]] <= {cr_v, cb_v};
            else if (cv_o && b == 0 && vp_cc[RL-1] == 7'd0)  mem[0]  <= {cr_v, cb_v};
            else if (cv_o && b == 1 && vp_cc[RL-1] == 7'd79) mem[40] <= {cr_v, cb_v};
            vcq[b] <= mem[ra];
        end
    end

    // ---- H: one pixel a clock ----------------------------------------------------------------------------
    // h0 issue (x, the residual's address), h1 line memory reads, h2 taps, h3 sums, h4 pixel values
    // (the residual is here), h5 picture select, h6 RGB, h7 line buffer write
    logic       h_issue;
    logic [8:0] hx0;
    assign h_issue = js == J_H;
    assign hx0 = ic;
    logic [15:0] rrow;                  // the job's row * 160 in the residual words
    always_ff @(posedge clk) rrow <= 16'(j_row) * 16'(W);
    assign dr_b = rrow + 16'(hx0 >> 1); // presented now: the data is there at h4
    // h1: bank addresses
    logic        h1_half, h1_ph;
    logic [8:0]  h1_x;
    logic [2:0]  h1_f;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin h1_half <= 1'b0; h1_ph <= 1'b0; h1_x <= '0; h1_i0 <= '0; h1_ci <= '0; h1_f <= '0; end
        else begin
            automatic logic signed [10:0] t = $signed({2'b0, hx0}) * 2 - 11'sd3;
            h1_half <= j_half; h1_ph <= hx0[0]; h1_x <= hx0;
            h1_i0 <= 8'(hx0 >> 1) + 8'(hx0[0]);
            h1_ci <= 7'((t >>> 3) + 11'sd1);
            h1_f  <= 3'(t);
        end
    end
    // h2: the taps
    logic        h2_half, h2_ph;
    logic [8:0]  h2_x;
    logic signed [16:0] h2_t [4];
    logic [7:0]  h2_yn;
    logic [10:0] h2_cb0, h2_cb1, h2_cr0, h2_cr1;
    logic [2:0]  h2_f;
    // (the bank reads above are h2's registers: vbq, vcq)
    logic [1:0] h2_b0;
    logic       h2_c0;
    always_ff @(posedge clk) begin
        h2_yn <= vn[h1_x >> 1];
        h2_b0 <= h1_i0[1:0];
        h2_c0 <= h1_ci[0];
        h2_f <= h1_f;
        h2_half <= h1_half; h2_ph <= h1_ph; h2_x <= h1_x;
    end
    always_comb begin
        for (int t = 0; t < 4; t++) h2_t[t] = vbq[2'(h2_b0 + 2'(t))];
        {h2_cr0, h2_cb0} = vcq[h2_c0];
        {h2_cr1, h2_cb1} = vcq[!h2_c0];
    end
    // h3: sums
    logic        h3_half, h3_ph;
    logic [8:0]  h3_x;
    logic signed [26:0] h3_s;
    logic [7:0]  h3_yn;
    logic [13:0] h3_cb, h3_cr;
    always_ff @(posedge clk) begin
        automatic logic signed [8:0] w0 = h2_ph ? -9'sd9 : -9'sd3;
        automatic logic signed [8:0] w1 = h2_ph ? 9'sd111 : 9'sd29;
        automatic logic signed [8:0] w2 = h2_ph ? 9'sd29 : 9'sd111;
        automatic logic signed [8:0] w3 = h2_ph ? -9'sd3 : -9'sd9;
        h3_s <= 27'(w0) * 27'(h2_t[0]) + 27'(w1) * 27'(h2_t[1]) + 27'(w2) * 27'(h2_t[2]) + 27'(w3) * 27'(h2_t[3]);
        h3_cb <= 14'(h2_cb0) * 14'(4'd8 - {1'b0, h2_f}) + 14'(h2_cb1) * 14'(h2_f);
        h3_cr <= 14'(h2_cr0) * 14'(4'd8 - {1'b0, h2_f}) + 14'(h2_cr1) * 14'(h2_f);
        h3_yn <= h2_yn; h3_half <= h2_half; h3_ph <= h2_ph; h3_x <= h2_x;
    end
    // h4: bicubic, chroma, the residual
    logic        h4_half;
    logic [8:0]  h4_x;
    logic [7:0]  h4_b, h4_yn, h4_cb, h4_cr, h4_ynet;
    always_ff @(posedge clk) begin
        automatic logic signed [26:0] q = (h3_s + 27'sd8192) >>> 14;
        automatic logic [7:0] b = (q < 0) ? 8'd0 : (q > 255) ? 8'd255 : 8'(q);
        automatic logic signed [8:0] r = $signed(h3_ph ? dr_qb[17:9] : dr_qb[8:0]);
        automatic logic signed [10:0] n = $signed({3'b0, b}) + 11'(r);
        automatic logic signed [10:0] g = 11'sd128 + 11'(r) * 4;
        h4_b  <= b;
        h4_ynet <= rview ? ((g < 0) ? 8'd0 : (g > 255) ? 8'd255 : 8'(g))
                         : ((n < 0) ? 8'd0 : (n > 255) ? 8'd255 : 8'(n));
        h4_cb <= 8'((h3_cb + 14'd32) >> 6);
        h4_cr <= 8'((h3_cr + 14'd32) >> 6);
        h4_yn <= h3_yn; h4_half <= h3_half; h4_x <= h3_x;
    end
    // h5: which picture this pixel shows
    logic        h5_half, h5_white;
    logic [8:0]  h5_x;
    logic [7:0]  h5_y, h5_cb, h5_cr;
    always_ff @(posedge clk) begin
        automatic logic net;
        case (lay)
            2'd0:    net = 1'b1;
            2'd1:    net = 1'b0;
            2'd2:    net = h4_x >= div;
            default: net = h4_half;
        endcase
        h5_y  <= net ? h4_ynet : (near ? h4_yn : h4_b);
        h5_cb <= (net && rview) ? 8'd128 : h4_cb;
        h5_cr <= (net && rview) ? 8'd128 : h4_cr;
        h5_white <= lay == 2'd2 && h4_x == div;
        h5_half <= h4_half; h5_x <= h4_x;
    end
    // h6: RGB (sr_model.rgb8)
    logic        h6_half;
    logic [8:0]  h6_x;
    logic [23:0] h6_rgb;
    function automatic logic [7:0] cl8(input logic signed [10:0] v);
        return (v < 0) ? 8'd0 : (v > 255) ? 8'd255 : 8'(v);
    endfunction
    always_ff @(posedge clk) begin
        automatic logic signed [9:0] cb = $signed({2'b0, h5_cb}) - 10'sd128;
        automatic logic signed [9:0] cr = $signed({2'b0, h5_cr}) - 10'sd128;
        automatic logic signed [19:0] tr = (20'sd359 * cr + 20'sd128) >>> 8;
        automatic logic signed [19:0] tg = (-20'sd88 * cb - 20'sd183 * cr + 20'sd128) >>> 8;
        automatic logic signed [19:0] tb = (20'sd454 * cb + 20'sd128) >>> 8;
        automatic logic signed [10:0] y = $signed({3'b0, h5_y});
        h6_rgb <= h5_white ? 24'hFFFFFF : {cl8(y + 11'(tr)), cl8(y + 11'(tg)), cl8(y + 11'(tb))};
        h6_half <= h5_half; h6_x <= h5_x;
    end
    // the valid bits and the line buffer slot through the stages
    logic [6:1] hv;
    logic [6:1] hslot;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin hv <= '0; hslot <= '0; end
        else begin
            hv <= {hv[5:1], h_issue};
            hslot <= {hslot[5:1], j_slot};
        end
    end
    // h7: the line buffer (2 lines of 640)
    logic        lb_we;
    logic [10:0] lb_wa, lb_ra;
    logic [23:0] lb_wd, lb_rd;
    assign lb_we = hv[6];
    assign lb_wa = (hslot[6] ? 11'd640 : 11'd0) + (h6_half ? 11'd320 : 11'd0) + 11'(h6_x);
    assign lb_wd = h6_rgb;
    sr_ram #(.W (24), .D (1280)) u_lb (.clk, .a_we (lb_we), .a_addr (lb_wa), .a_wd (lb_wd), .a_rd (),
                                       .b_addr (lb_ra), .b_rd (lb_rd));

    // ---- pixels out: s1 where, s2 line buffer, s3 dither -> pins (as stab/rtl/vs_disp.sv) -------------
    logic       s1_in, s1_hs, s1_vs, s2_in, s2_hs, s2_vs;
    logic [1:0] s1_d, s2_d;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin s1_in <= 1'b0; s1_hs <= 1'b1; s1_vs <= 1'b1; s1_d <= '0; lb_ra <= '0; end
        else begin
            if (lay != 2'd3) begin
                s1_in <= on && hx < 10'(HA) && vy < 10'(VA);
                lb_ra <= (vy[1] ? 11'd640 : 11'd0) + 11'(hx >> 1);
            end else begin
                automatic logic [9:0] r = vy - 10'd120;
                s1_in <= on && hx < 10'(HA) && vy >= 10'd120 && vy < 10'd360;
                lb_ra <= (r[0] ? 11'd640 : 11'd0) + 11'(hx);
            end
            s1_hs <= !(hx >= 10'(HA + HFP) && hx < 10'(HA + HFP + HSY));
            s1_vs <= !(vy >= 10'(VA + VFP) && vy < 10'(VA + VFP + VSY));
            s1_d  <= {vy[0], hx[0]};
        end
    end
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

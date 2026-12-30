// The motion estimator: everything the stabilizer works out for a frame, between "the frame is
// in" (me_start) and "its correction is known" (me_done). Steps (vs_model.Stabilizer.process):
//
//   DOWN    the half-size luma picture H (2x2 means) into its own RAM, 2 clocks a word of 8
//   MATCH   for each corner of the last frame: 8x8 SAD over +-12 half-size pixels in H, then
//           16x16 SAD over +-2 full-size pixels around the best, then a parabola through the
//           SADs each side of the best (1/16 pixel): a match (p -> q) in the match list
//   DETECT  H streamed through vs_harris: this frame's corners (the feature list)
//   GRAB    their templates (8x8 from H, 16x16 from the luma) into the template RAM
//   FIT     vs_fit: RANSAC + least squares -> the frame's motion, then the smoothing filter
//
// Reads go out from one issue stage (luma: the frame buffer's two ports; H: its two ports;
// templates: one port) and come back 3 clocks later, all aligned, with the issue's tag; the
// collect side does the arithmetic. An unaligned run of 8 pixels is two words read side by side
// and shifted (funnel).
module vs_me import vs_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        me_start,
    input  logic        me_news,
    output logic        me_idle,
    output logic        me_done,
    input  logic [1:0]  ash_sel,      // smoothing strength (SW[9:8])
    // the frame buffer being processed
    output logic [13:0] my_a,
    output logic [13:0] my_b,
    input  logic [63:0] my_qa,
    input  logic [63:0] my_qb,
    // results
    output corr_t       motion,       // this frame's motion (zero if none found)
    output corr_t       corr,         // the correction to show it with
    output logic        fit_ok,
    output logic [5:0]  n_match,
    output logic [5:0]  n_inl,
    output logic [5:0]  n_feat,       // corners found in this frame
    output logic [31:0] cycles,       // clocks this frame took
    // for the testbench: the match list and feature list
    output logic [13:0] ml_px [NF],
    output logic [13:0] ml_py [NF],
    output logic [13:0] ml_qx [NF],
    output logic [13:0] ml_qy [NF],
    output logic        fl_v [NF],
    output logic [7:0]  fl_x [NF],
    output logic [6:0]  fl_y [NF]
);
    typedef enum logic [4:0] {
        S_IDLE, S_DOWN, S_DOWNW, S_MFEAT, S_L1, S_L1W, S_L2SET, S_L2, S_L2W, S_PAR, S_EMIT,
        S_DETS, S_DET, S_DETW, S_GFEAT, S_G8, S_G16, S_GW, S_FIT, S_FITW, S_DONE
    } st_t;
    st_t st;
    typedef enum logic [2:0] {OP_DOWN, OP_L1, OP_L2, OP_DET, OP_GH, OP_GY} op_t;

    logic tmpl_ok, news;

    // ---- issue registers ------------------------------------------------------------------------
    logic        is_v;
    op_t         is_op;
    logic [2:0]  is_o;
    logic        is_first, is_last, is_half;
    logic [11:0] is_ha, is_hb, is_aux;    // aux: H write address (DOWN), template address (GRAB)
    logic [10:0] is_ta;
    logic signed [4:0] is_px, is_py;      // the SAD position (dx, dy) / (ex, ey)
    logic [13:0] is_ya, is_yb;
    assign my_a = is_ya;
    assign my_b = is_yb;

    // ---- memories -------------------------------------------------------------------------------
    // H: 2048 + 352 words
    logic        h_we;
    logic [11:0] h_wa;
    logic [63:0] h_wd;
    logic [11:0] h_aa;
    assign h_aa = h_we ? h_wa : is_ha;
    logic [63:0] h0a, h0b, h1a, h1b, hqa2, hqb2, hqa, hqb;
    logic        hsa, hsb;
    vs_ram #(.W (64), .D (2048)) u_h0 (.clk, .a_we (h_we && !h_aa[11]), .a_addr (h_aa[10:0]), .a_wd (h_wd),
                                      .a_rd (h0a), .b_addr (is_hb[10:0]), .b_rd (h0b));
    vs_ram #(.W (64), .D (352))  u_h1 (.clk, .a_we (h_we && h_aa[11]), .a_addr (h_aa[8:0]), .a_wd (h_wd),
                                      .a_rd (h1a), .b_addr (is_hb[8:0]), .b_rd (h1b));
    always_ff @(posedge clk) begin
        hsa <= h_aa[11]; hsb <= is_hb[11];
        hqa2 <= hsa ? h1a : h0a;
        hqb2 <= hsb ? h1b : h0b;
        hqa <= hqa2; hqb <= hqb2;
    end
    // templates: 48 x 40 words
    logic        t_we;
    logic [10:0] t_wa;
    logic [63:0] t_wd, tq1, tq2, tq;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [63:0] t_ra;
    /* verilator lint_on UNUSEDSIGNAL */
    vs_ram #(.W (64), .D (2048)) u_tm (.clk, .a_we (t_we), .a_addr (t_wa), .a_wd (t_wd), .a_rd (t_ra),
                                      .b_addr (is_ta), .b_rd (tq1));
    always_ff @(posedge clk) begin tq2 <= tq1; tq <= tq2; end

    // ---- the tag pipeline (3 clocks, as the data) -------------------------------------------------
    logic        tv [3];
    op_t         top_ [3];
    logic [2:0]  to_ [3];
    logic        tfirst [3], tlast [3], thalf [3];
    logic [11:0] taux [3];
    logic signed [4:0] tpx [3], tpy [3];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int k = 0; k < 3; k++) tv[k] <= 1'b0;
        end else begin
            tv[0] <= is_v;
            for (int k = 1; k < 3; k++) tv[k] <= tv[k-1];
        end
    end
    always_ff @(posedge clk) begin
        top_[0] <= is_op; to_[0] <= is_o; tfirst[0] <= is_first; tlast[0] <= is_last; thalf[0] <= is_half;
        taux[0] <= is_aux; tpx[0] <= is_px; tpy[0] <= is_py;
        for (int k = 1; k < 3; k++) begin
            top_[k] <= top_[k-1]; to_[k] <= to_[k-1]; tfirst[k] <= tfirst[k-1]; tlast[k] <= tlast[k-1];
            thalf[k] <= thalf[k-1]; taux[k] <= taux[k-1]; tpx[k] <= tpx[k-1]; tpy[k] <= tpy[k-1];
        end
    end
    // data valid now for the tag in stage 2 (third clock)
    logic        cv;
    op_t         cop;
    assign cv  = tv[2];
    assign cop = top_[2];

    function automatic logic [63:0] funnel(input logic [63:0] w0, input logic [63:0] w1, input logic [2:0] o);
        logic [127:0] t;
        t = {w1, w0} >> {o, 3'b000};
        return t[63:0];
    endfunction

    // ---- collect: DOWN ------------------------------------------------------------------------
    logic [31:0] dhold;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin h_we <= 1'b0; h_wa <= '0; h_wd <= '0; dhold <= '0; end
        else begin
            h_we <= 1'b0;
            if (cv && cop == OP_DOWN) begin
                automatic logic [31:0] a4;
                for (int k = 0; k < 4; k++) begin
                    automatic logic [9:0] s = 10'(my_qa[16*k +: 8]) + 10'(my_qa[16*k+8 +: 8]) +
                                              10'(my_qb[16*k +: 8]) + 10'(my_qb[16*k+8 +: 8]) + 10'd2;
                    a4[8*k +: 8] = s[9:2];
                end
                if (!thalf[2]) dhold <= a4;
                else begin h_we <= 1'b1; h_wa <= taux[2]; h_wd <= {a4, dhold}; end
            end
        end
    end

    // ---- collect: DETECT stream into vs_harris ----------------------------------------------------
    logic [63:0] dsh;
    logic [3:0]  dcnt;
    logic        hr_start;
    logic        hr_we, hr_done;
    logic [2:0]  hr_band;
    logic [7:0]  hr_v;
    logic [7:0]  hr_x [8];
    logic [6:0]  hr_y [8];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin dsh <= '0; dcnt <= '0; end
        else if (cv && cop == OP_DET) begin dsh <= hqa; dcnt <= 4'd8; end
        else if (dcnt != 0) begin dsh <= dsh >> 8; dcnt <= dcnt - 1'b1; end
    end
    vs_harris u_harris (.clk, .rst_n, .start (hr_start), .pv (dcnt != 0), .pd (dsh[7:0]),
                        .fl_we (hr_we), .fl_band (hr_band), .fl_v (hr_v), .fl_x (hr_x), .fl_y (hr_y),
                        .done (hr_done));
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int k = 0; k < NF; k++) begin fl_v[k] <= 1'b0; fl_x[k] <= '0; fl_y[k] <= '0; end
        end else if (hr_we) begin
            for (int k = 0; k < 8; k++) begin
                fl_v[8 * hr_band + k] <= hr_v[k];
                fl_x[8 * hr_band + k] <= hr_x[k];
                fl_y[8 * hr_band + k] <= hr_y[k];
            end
        end
    end

    // ---- collect: GRAB -------------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin t_we <= 1'b0; t_wa <= '0; t_wd <= '0; end
        else begin
            t_we <= cv && (cop == OP_GH || cop == OP_GY);
            t_wa <= taux[2][10:0];
            t_wd <= (cop == OP_GH) ? funnel(hqa, hqb, to_[2]) : funnel(my_qa, my_qb, to_[2]);
        end
    end

    // ---- collect: SAD (MATCH) ---------------------------------------------------------------------
    logic        s4v, s4first, s4last, s4l2;
    logic signed [4:0] s4px, s4py;
    logic [7:0]  s4d [8];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) s4v <= 1'b0;
        else s4v <= cv && (cop == OP_L1 || cop == OP_L2);
    end
    always_ff @(posedge clk) begin
        automatic logic [63:0] wv = (cop == OP_L1) ? funnel(hqa, hqb, to_[2]) : funnel(my_qa, my_qb, to_[2]);
        for (int k = 0; k < 8; k++) begin
            automatic logic [7:0] a = wv[8*k +: 8];
            automatic logic [7:0] b = tq[8*k +: 8];
            s4d[k] <= (a > b) ? a - b : b - a;
        end
        s4first <= tfirst[2]; s4last <= tlast[2]; s4l2 <= cop == OP_L2; s4px <= tpx[2]; s4py <= tpy[2];
    end
    logic        s5v, s5first, s5last, s5l2;
    logic signed [4:0] s5px, s5py;
    logic [10:0] s5sum;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) s5v <= 1'b0;
        else s5v <= s4v;
    end
    always_ff @(posedge clk) begin
        s5sum <= 11'(s4d[0]) + 11'(s4d[1]) + 11'(s4d[2]) + 11'(s4d[3]) +
                 11'(s4d[4]) + 11'(s4d[5]) + 11'(s4d[6]) + 11'(s4d[7]);
        s5first <= s4first; s5last <= s4last; s5l2 <= s4l2; s5px <= s4px; s5py <= s4py;
    end
    logic [15:0] acc;
    logic        s6v, s6l2;
    logic [15:0] s6sad;
    logic signed [4:0] s6px, s6py;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin acc <= '0; s6v <= 1'b0; s6sad <= '0; s6l2 <= 1'b0; s6px <= '0; s6py <= '0; end
        else begin
            automatic logic [15:0] a = (s5first ? 16'd0 : acc) + 16'(s5sum);
            s6v <= 1'b0;
            if (s5v) begin
                acc <= a;
                if (s5last) begin s6v <= 1'b1; s6sad <= a; s6l2 <= s5l2; s6px <= s5px; s6py <= s5py; end
            end
        end
    end
    logic        b1v, b2v;               // a best so far (L1 / L2)
    logic [15:0] b1sad, b2sad;
    logic signed [4:0] b1x, b1y, b2x, b2y;
    logic [15:0] sg [5][5];               // the 5x5 L2 SADs
    logic        sgv [5][5];
    logic        sg_clr, b1_clr;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            b1v <= 1'b0; b2v <= 1'b0; b1sad <= '0; b2sad <= '0; b1x <= '0; b1y <= '0; b2x <= '0; b2y <= '0;
            for (int a = 0; a < 5; a++) for (int b = 0; b < 5; b++) begin sg[a][b] <= '0; sgv[a][b] <= 1'b0; end
        end else begin
            if (b1_clr) b1v <= 1'b0;
            if (sg_clr) begin
                b2v <= 1'b0;
                for (int a = 0; a < 5; a++) for (int b = 0; b < 5; b++) sgv[a][b] <= 1'b0;
            end
            if (s6v && !s6l2 && (!b1v || s6sad < b1sad)) begin b1v <= 1'b1; b1sad <= s6sad; b1x <= s6px; b1y <= s6py; end
            if (s6v && s6l2) begin
                sg[3'(s6py + 5'sd2)][3'(s6px + 5'sd2)] <= s6sad;
                sgv[3'(s6py + 5'sd2)][3'(s6px + 5'sd2)] <= 1'b1;
                if (!b2v || s6sad < b2sad) begin b2v <= 1'b1; b2sad <= s6sad; b2x <= s6px; b2y <= s6py; end
            end
        end
    end
    logic busy_pipe;
    assign busy_pipe = is_v || tv[0] || tv[1] || tv[2] || s4v || s5v || s6v || t_we || h_we;

    // ---- the match list --------------------------------------------------------------------------------
    logic [5:0] nm;
    assign n_match = nm;

    // ---- the fit ---------------------------------------------------------------------------------------
    logic       fit_start, fit_done;
    logic [5:0] fit_idx;
    vs_fit u_fit (.clk, .rst_n, .start (fit_start), .news (news), .n (nm), .ash_sel,
                  .idx (fit_idx), .px (ml_px[fit_idx]), .py (ml_py[fit_idx]), .qx (ml_qx[fit_idx]), .qy (ml_qy[fit_idx]),
                  .done (fit_done), .ok (fit_ok), .ninl (n_inl), .motion, .corr);

    // ---- issue FSM ---------------------------------------------------------------------------------------
    logic [6:0]  r7;            // DOWN row
    logic [4:0]  w5;            // DOWN word / generic counters
    logic        half;
    logic [5:0]  fi;            // feature
    logic [7:0]  fx;
    logic [6:0]  fy;
    logic signed [4:0] dx, dy, dxl, dxh, dyl, dyh;
    logic [3:0]  rr;            // row of a template
    logic        hh;            // half of a 16-wide row
    logic signed [9:0] cx, cy;  // L2 centre (full size)
    logic [11:0] dk;            // DETECT word
    logic [2:0]  dsub;
    // parabola
    logic [1:0]  pstep;         // 0: x, 1: y
    logic [2:0]  pbit;
    logic        prun;
    logic [21:0] pn, pd;
    logic [3:0]  pq;
    logic        pneg;
    logic signed [4:0] subx, suby;

    assign me_idle = st == S_IDLE;
    logic [5:0] nfeat_c;
    always_comb begin
        nfeat_c = '0;
        for (int k = 0; k < NF; k++) nfeat_c = nfeat_c + 6'(fl_v[k]);
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; tmpl_ok <= 1'b0; news <= 1'b0; me_done <= 1'b0;
            is_v <= 1'b0; is_op <= OP_DOWN; is_o <= '0; is_first <= 1'b0; is_last <= 1'b0; is_half <= 1'b0;
            is_ha <= '0; is_hb <= '0; is_aux <= '0; is_ta <= '0; is_px <= '0; is_py <= '0; is_ya <= '0; is_yb <= '0;
            r7 <= '0; w5 <= '0; half <= 1'b0; fi <= '0; fx <= '0; fy <= '0;
            dx <= '0; dy <= '0; dxl <= '0; dxh <= '0; dyl <= '0; dyh <= '0; rr <= '0; hh <= 1'b0;
            cx <= '0; cy <= '0; dk <= '0; dsub <= '0; hr_start <= 1'b0; sg_clr <= 1'b0; b1_clr <= 1'b0;
            pstep <= '0; pbit <= '0; prun <= 1'b0; pn <= '0; pd <= '0; pq <= '0; pneg <= 1'b0; subx <= '0; suby <= '0;
            nm <= '0; fit_start <= 1'b0; cycles <= '0; n_feat <= '0;
            for (int k = 0; k < NF; k++) begin ml_px[k] <= '0; ml_py[k] <= '0; ml_qx[k] <= '0; ml_qy[k] <= '0; end
        end else begin
            is_v <= 1'b0; me_done <= 1'b0; hr_start <= 1'b0; sg_clr <= 1'b0; b1_clr <= 1'b0; fit_start <= 1'b0;
            if (st != S_IDLE) cycles <= cycles + 1'b1;
            case (st)
            S_IDLE: if (me_start) begin
                st <= S_DOWN; news <= me_news; cycles <= 32'd1;
                if (me_news) tmpl_ok <= 1'b0;
                r7 <= '0; w5 <= '0; half <= 1'b0; nm <= '0;
            end
            // ---- DOWN: word w of H row r from luma rows 2r, 2r+1, words 2w (+half)
            S_DOWN: begin
                is_v <= 1'b1; is_op <= OP_DOWN; is_half <= half;
                is_ya <= 14'({r7, 1'b0}) * 14'(YWPR) + 14'({w5, half});
                is_yb <= 14'({r7, 1'b1}) * 14'(YWPR) + 14'({w5, half});
                is_aux <= 12'(r7) * 12'(HWPR) + 12'(w5);
                half <= !half;
                if (half) begin
                    if (w5 == 5'(HWPR - 1)) begin
                        w5 <= '0;
                        if (r7 == 7'(HH - 1)) st <= S_DOWNW;
                        r7 <= r7 + 1'b1;
                    end else w5 <= w5 + 1'b1;
                end
            end
            S_DOWNW: if (!busy_pipe) begin
                fi <= '0;
                st <= (tmpl_ok && !news) ? S_MFEAT : S_DETS;
            end
            // ---- MATCH
            S_MFEAT: begin
                if (fl_v[fi]) begin
                    automatic logic signed [9:0] sfx = 10'(fl_x[fi]);
                    automatic logic signed [9:0] sfy = 10'(fl_y[fi]);
                    fx <= fl_x[fi]; fy <= fl_y[fi];
                    // bounds: the 8x8 window inside H (fx is 4..155, so dx = 0 always fits)
                    dxl <= (10'sd4 - sfx < -10'sd12) ? -5'sd12 : 5'(10'sd4 - sfx);
                    dxh <= (10'sd156 - sfx > 10'sd12) ? 5'sd12 : 5'(10'sd156 - sfx);
                    dyl <= (10'sd4 - sfy < -10'sd12) ? -5'sd12 : 5'(10'sd4 - sfy);
                    dyh <= (10'sd116 - sfy > 10'sd12) ? 5'sd12 : 5'(10'sd116 - sfy);
                    dx <= (10'sd4 - sfx < -10'sd12) ? -5'sd12 : 5'(10'sd4 - sfx);
                    dy <= (10'sd4 - sfy < -10'sd12) ? -5'sd12 : 5'(10'sd4 - sfy);
                    rr <= '0;
                    b1_clr <= 1'b1;
                    st <= S_L1;
                end else if (fi == 6'(NF - 1)) st <= S_DETS;
                else fi <= fi + 1'b1;
            end
            S_L1: begin
                automatic logic [7:0] x0 = 8'(10'(fx) - 10'd4 + 10'(dx));
                automatic logic [6:0] y0 = 7'(10'(fy) - 10'd4 + 10'(dy) + 10'(rr));
                automatic logic [4:0] wx = 5'(x0 >> 3);
                is_v <= 1'b1; is_op <= OP_L1; is_o <= x0[2:0];
                is_first <= rr == 4'd0; is_last <= rr == 4'd7;
                is_ha <= 12'(y0) * 12'(HWPR) + 12'(wx);
                is_hb <= 12'(y0) * 12'(HWPR) + 12'((wx == 5'(HWPR - 1)) ? wx : wx + 1'b1);
                is_ta <= 11'(fi) * 11'(TPF) + 11'(rr);
                is_px <= dx; is_py <= dy;
                if (rr == 4'd7) begin
                    rr <= '0;
                    if (dx == dxh) begin
                        dx <= dxl;
                        if (dy == dyh) st <= S_L1W;
                        dy <= dy + 1'b1;
                    end else dx <= dx + 1'b1;
                end else rr <= rr + 1'b1;
            end
            S_L1W: if (!busy_pipe) begin
                cx <= (10'(fx) + 10'(b1x)) <<< 1;
                cy <= (10'(fy) + 10'(b1y)) <<< 1;
                dx <= -5'sd2; dy <= -5'sd2; rr <= '0; hh <= 1'b0;
                sg_clr <= 1'b1;
                st <= S_L2;
            end
            S_L2: begin
                automatic logic signed [10:0] x0 = 11'(cx) - 11'sd8 + 11'(dx);
                automatic logic signed [10:0] y0 = 11'(cy) - 11'sd8 + 11'(dy);
                automatic logic ok = x0 >= 0 && x0 <= 11'sd304 && y0 >= 0 && y0 <= 11'sd224;
                automatic logic [8:0] xx = 9'(x0) + {hh, 3'b000};
                automatic logic [7:0] yy = 8'(y0) + 8'(rr);
                automatic logic [5:0] wx = 6'(xx >> 3);
                automatic logic pos_end = !ok || (rr == 4'd15 && hh);
                if (ok) begin
                    is_v <= 1'b1; is_op <= OP_L2; is_o <= xx[2:0];
                    is_first <= rr == 4'd0 && !hh; is_last <= rr == 4'd15 && hh;
                    is_ya <= 14'(yy) * 14'(YWPR) + 14'(wx);
                    is_yb <= 14'(yy) * 14'(YWPR) + 14'((wx == 6'(YWPR - 1)) ? wx : wx + 1'b1);
                    is_ta <= 11'(fi) * 11'(TPF) + 11'd8 + 11'({rr, hh});
                    is_px <= dx; is_py <= dy;
                    hh <= !hh;
                    if (hh) rr <= rr + 1'b1;
                end
                if (pos_end) begin
                    rr <= '0; hh <= 1'b0;
                    if (dx == 5'sd2) begin
                        dx <= -5'sd2;
                        if (dy == 5'sd2) st <= S_L2W;
                        dy <= dy + 1'b1;
                    end else dx <= dx + 1'b1;
                end
            end
            S_L2W: if (!busy_pipe) begin
                if (32'(b2sad) > 32'(SAD2MAX)) begin
                    if (fi == 6'(NF - 1)) st <= S_DETS;
                    else begin fi <= fi + 1'b1; st <= S_MFEAT; end
                end else begin
                    st <= S_PAR; pstep <= 2'd0; prun <= 1'b0; subx <= '0; suby <= '0;
                end
            end
            S_PAR: begin
                // two parabolas (x then y), each a 4-step division N / (2 den), N = 16|num| + den
                if (!prun) begin
                    automatic logic signed [4:0] e = (pstep == 0) ? b2x : b2y;
                    automatic logic [2:0] iy = 3'(b2y + 5'sd2);
                    automatic logic [2:0] ix = 3'(b2x + 5'sd2);
                    automatic logic hasm = (pstep == 0) ? (e > -5'sd2 && sgv[iy][3'(ix - 3'd1)]) : (e > -5'sd2 && sgv[3'(iy - 3'd1)][ix]);
                    automatic logic hasp = (pstep == 0) ? (e < 5'sd2 && sgv[iy][3'(ix + 3'd1)]) : (e < 5'sd2 && sgv[3'(iy + 3'd1)][ix]);
                    automatic logic [15:0] sm = (pstep == 0) ? sg[iy][3'(ix - 3'd1)] : sg[3'(iy - 3'd1)][ix];
                    automatic logic [15:0] sp = (pstep == 0) ? sg[iy][3'(ix + 3'd1)] : sg[3'(iy + 3'd1)][ix];
                    automatic logic signed [18:0] num = 19'(sm) - 19'(sp);
                    automatic logic signed [18:0] den = 19'(sm) + 19'(sp) - 19'({b2sad, 1'b0});
                    automatic logic [17:0] an = 18'((num < 0) ? -num : num);
                    if (hasm && hasp && den > 0) begin
                        prun <= 1'b1; pbit <= 3'd3; pq <= '0; pneg <= num < 0;
                        pn <= 22'({an, 4'b0000}) + 22'(den);
                        pd <= 22'({den, 1'b0});
                    end else begin
                        if (pstep == 0) begin subx <= '0; pstep <= 2'd1; end
                        else begin suby <= '0; st <= S_EMIT; end
                    end
                end else begin
                    automatic logic [24:0] dd = 25'(pd) << pbit;
                    automatic logic [3:0] q = pq;
                    if (25'(pn) >= dd) begin pn <= 22'(25'(pn) - dd); q[pbit[1:0]] = 1'b1; end
                    pq <= q;
                    if (pbit == 3'd0) begin
                        automatic logic [3:0] qc = (q > 4'd8) ? 4'd8 : q;
                        automatic logic signed [4:0] sv = pneg ? -5'(qc) : 5'(qc);
                        prun <= 1'b0;
                        if (pstep == 0) begin subx <= sv; pstep <= 2'd1; end
                        else begin suby <= sv; st <= S_EMIT; end
                    end else pbit <= pbit - 1'b1;
                end
            end
            S_EMIT: begin
                automatic logic signed [13:0] px = 14'(signed'({2'b00, fx, 1'b0}) - 12'sd160) <<< 4;
                automatic logic signed [13:0] py = 14'(signed'({3'b000, fy, 1'b0}) - 12'sd120) <<< 4;
                automatic logic signed [13:0] e1x = b1x, e1y = b1y, e2x = b2x, e2y = b2y, ux = subx, uy = suby;
                ml_px[nm] <= px;
                ml_py[nm] <= py;
                ml_qx[nm] <= px + (e1x <<< 5) + (e2x <<< 4) + ux;
                ml_qy[nm] <= py + (e1y <<< 5) + (e2y <<< 4) + uy;
                nm <= nm + 1'b1;
                if (fi == 6'(NF - 1)) st <= S_DETS;
                else begin fi <= fi + 1'b1; st <= S_MFEAT; end
            end
            // ---- DETECT: H word by word (one every 8 clocks) into vs_harris
            S_DETS: begin hr_start <= 1'b1; dk <= '0; dsub <= '0; st <= S_DET; end
            S_DET: begin
                if (dsub == 3'd0) begin
                    is_v <= 1'b1; is_op <= OP_DET; is_ha <= dk;
                end
                dsub <= dsub + 1'b1;
                if (dsub == 3'd7) begin
                    if (dk == 12'(HWORDS - 1)) st <= S_DETW;
                    dk <= dk + 1'b1;
                end
            end
            S_DETW: if (hr_done) begin st <= S_GFEAT; fi <= '0; end
            // ---- GRAB
            S_GFEAT: begin
                if (fl_v[fi]) begin fx <= fl_x[fi]; fy <= fl_y[fi]; rr <= '0; hh <= 1'b0; st <= S_G8; end
                else if (fi == 6'(NF - 1)) st <= S_GW;
                else fi <= fi + 1'b1;
            end
            S_G8: begin
                automatic logic [7:0] x0 = fx - 8'd4;
                automatic logic [6:0] y0 = fy - 7'd4 + 7'(rr);
                automatic logic [4:0] wx = 5'(x0 >> 3);
                is_v <= 1'b1; is_op <= OP_GH; is_o <= x0[2:0];
                is_ha <= 12'(y0) * 12'(HWPR) + 12'(wx);
                is_hb <= 12'(y0) * 12'(HWPR) + 12'((wx == 5'(HWPR - 1)) ? wx : wx + 1'b1);
                is_aux <= 12'(11'(fi) * 11'(TPF) + 11'(rr));
                if (rr == 4'd7) begin rr <= '0; st <= S_G16; end
                else rr <= rr + 1'b1;
            end
            S_G16: begin
                automatic logic [8:0] xx = {fx, 1'b0} - 9'd8 + {hh, 3'b000};
                automatic logic [7:0] yy = {fy, 1'b0} - 8'd8 + 8'(rr);
                automatic logic [5:0] wx = 6'(xx >> 3);
                is_v <= 1'b1; is_op <= OP_GY; is_o <= xx[2:0];
                is_ya <= 14'(yy) * 14'(YWPR) + 14'(wx);
                is_yb <= 14'(yy) * 14'(YWPR) + 14'((wx == 6'(YWPR - 1)) ? wx : wx + 1'b1);
                is_aux <= 12'(11'(fi) * 11'(TPF) + 11'd8 + 11'({rr, hh}));
                hh <= !hh;
                if (hh) begin
                    if (rr == 4'd15) begin
                        if (fi == 6'(NF - 1)) st <= S_GW;
                        else begin fi <= fi + 1'b1; st <= S_GFEAT; end
                    end
                    rr <= rr + 1'b1;
                end
            end
            S_GW: if (!busy_pipe) begin tmpl_ok <= 1'b1; n_feat <= nfeat_c; st <= S_FIT; end
            S_FIT: begin fit_start <= 1'b1; st <= S_FITW; end
            S_FITW: if (fit_done) st <= S_DONE;
            S_DONE: begin me_done <= 1'b1; st <= S_IDLE; end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule

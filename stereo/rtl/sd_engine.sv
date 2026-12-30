// The depth engine: census transform, matching costs, semi-global matching along 4 paths, the
// winner, the left-right check and the quarter-pixel parabola, one pixel every 2 clocks with all
// 64 disparities side by side (stereo/model/sd_model.py match(), before the median).
//
// It works a row at a time, a few rows behind the input (sd_in): row y starts when rows up to
// y + 3 are in the ring (the census window's bottom row), or all of them. A row is a run of
// steps k = 0 .. W + 72, each 2 clocks: the "mid" clock (ph 0) and the "adv" clock (ph 1). Pixel x
// is in stage i during step x + 4 + i:
//   fetch   (step k <= W + 3) the 7 rows of column min(k, W-1) from the ring's 8 banks, read on the
//           mid clock, shifted into the left and right 9 x 7 windows on the adv clock (step 0
//           fills all 9 columns: the left edge repeated)
//   S1      census of both windows; the right one into a 64-deep shift register (cr_sr[d] =
//           right census of x - d, with a valid tag: cleared at the row's start, so x - d < 0
//           costs CB); the left window's centre goes to the grey picture (the display's)
//   S2      the 64 costs: popcount(left ^ cr_sr[d])
//   S3      the 4 paths' new L. The previous row's L for the top-left, top and top-right paths
//           come from 3 row memories (one word a pixel: 64 x 8 bits + their minimum), read on the
//           mid clock at x - 1, x, x + 1; the left path's from its own register, with its minimum
//           made on the mid clock. Path starts (row 0, column 0, column W - 1) take L = C.
//   S4      the minimum of each new L (mid clock), written back with it at x on the adv clock
//           (after the mid-clock read of x by the next pixel's top-left path); S = sum of the 4 L
//   S5      the winner: smallest S, lowest d on ties (8 groups of 8 on the mid clock, then the 8);
//           the right picture's disparity: rm/ri[d] carry, for right pixel x - d, the smallest
//           S(xr + d', d') so far and its d' (lowest on ties); entry 63 is final, into dr_buf
//   S6      the quarter-pixel offset (comparisons only), into a 64-entry delay line
//   S7      63 steps later, when the right disparities it may need are final: the left-right
//           check, and the pixel goes out to sd_post
// Frames are numbered by sd_in (cur_seq). The engine takes the newest frame when it is idle and
// sd_post has finished the last one, and gives up on it (f_abort) at a row's start if the frame
// was replaced before its last row came, went stale, or the writer got so far ahead that it may
// have overwritten a row this one still needs.
module sd_engine import sd_pkg::*; (
    input  logic          clk,
    input  logic          rst_n,
    // settings, latched at each frame's start
    input  logic [1:0]    preset,
    input  logic          lr_on_sw,
    input  logic          med_on_sw,
    // the input ring (sd_in)
    input  logic [7:0]    cur_seq,
    input  logic          cur_any,
    input  logic [YB-1:0] cur_last,
    input  logic          prev_done,
    input  logic          stale,
    output logic [7:0]    rb_en,
    output logic [9:0]    rb_addr [8],
    input  logic [7:0]    rl_q [8],
    input  logic [7:0]    rr_q [8],
    // to sd_post
    input  logic          post_idle,
    output logic          f_start,
    output logic          f_med,            // with f_start: the median is on
    output logic          f_end,            // every row has gone out
    output logic          f_abort,
    output logic          row_done,         // row o_y has gone out
    output logic          o_valid,
    output logic [XB-1:0] o_x,
    output logic [YB-1:0] o_y,
    output logic [7:0]    o_disp,           // 4 d + q
    output logic          o_ok,             // passed the left-right check
    // the grey picture
    output logic          g_we,
    output logic [AB-1:0] g_addr,
    output logic [7:0]    g_wd,
    // status
    output logic          busy,
    output logic [7:0]    f_seq,            // the frame being worked on
    output logic [31:0]   last_cycles,      // clocks the last finished frame took
    output logic [31:0]   n_abort
);
    localparam int KEND = W + 72;
    localparam logic [SB-1:0] SMAX = '1;

    // ---- frame and row control ---------------------------------------------------------------
    typedef enum logic [1:0] {E_IDLE, E_WAIT, E_ROW} est_t;
    est_t          st;
    logic [7:0]    seq, last_seq;
    logic [YB-1:0] y;
    logic [8:0]    k;
    logic          ph;
    logic [7:0]    p1, p2;
    logic          lr_on;
    logic [31:0]   cyc;
    logic [AB-1:0] ybase;                   // y * W
    logic          mid, adv;
    assign mid = st == E_ROW && !ph;
    assign adv = st == E_ROW && ph;
    assign busy  = st != E_IDLE;
    assign f_seq = seq;

    // row y may start / the frame must be given up
    logic          same, nxt, rows_ok, give_up;
    logic [YB:0]   need;
    always_comb begin
        same = cur_seq == seq;
        nxt  = cur_seq == seq + 8'd1;
        need = (y + 9'd4 > 9'(H)) ? 9'(H) : y + 9'd4;
        rows_ok = 1'b0; give_up = 1'b0;
        if (same) begin
            if (cur_any && cur_last >= y + 8'd11)                               give_up = 1'b1;  // overrun
            else if (cur_any && 9'(cur_last) + 9'd1 >= need)                     rows_ok = 1'b1;
            else if (stale)                                                     give_up = 1'b1;
        end else if (nxt && prev_done) begin
            if (cur_any && 10'(cur_last) + 10'(H) >= 10'(y) + 10'd11)           give_up = 1'b1;
            else                                                                rows_ok = 1'b1;
        end else                                                                give_up = 1'b1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= E_IDLE; seq <= '0; last_seq <= '0; y <= '0; k <= '0; ph <= 1'b0; p1 <= P1S[0]; p2 <= P2S[0];
            lr_on <= 1'b1; f_med <= 1'b1; cyc <= '0; last_cycles <= '0; n_abort <= '0; ybase <= '0;
            f_start <= 1'b0; f_end <= 1'b0; f_abort <= 1'b0; row_done <= 1'b0;
        end else begin
            f_start <= 1'b0; f_end <= 1'b0; f_abort <= 1'b0; row_done <= 1'b0;
            if (st != E_IDLE) cyc <= cyc + 1'b1;
            case (st)
                E_IDLE: if (cur_seq != last_seq && post_idle) begin
                    seq <= cur_seq; last_seq <= cur_seq; y <= '0; ybase <= '0; cyc <= 32'd1;
                    p1 <= P1S[preset]; p2 <= P2S[preset]; lr_on <= lr_on_sw; f_med <= med_on_sw;
                    f_start <= 1'b1; st <= E_WAIT;
                end
                E_WAIT: begin
                    if (give_up) begin
                        st <= E_IDLE; f_abort <= 1'b1; n_abort <= n_abort + 1'b1;
                    end else if (rows_ok) begin
                        st <= E_ROW; k <= '0; ph <= 1'b0;
                    end
                end
                default: begin                  // E_ROW
                    ph <= !ph;
                    if (ph) begin
                        if (k == 9'(KEND)) begin
                            row_done <= 1'b1;
                            if (y == YB'(H - 1)) begin
                                st <= E_IDLE; f_end <= 1'b1; last_cycles <= cyc + 1'b1;
                            end else begin
                                st <= E_WAIT; y <= y + 1'b1; ybase <= ybase + AB'(W);
                            end
                        end else k <= k + 1'b1;
                    end
                end
            endcase
        end
    end

    // ---- fetch: the census window's 7 rows of column min(k, W-1) --------------------------------
    logic [2:0] rbank [7];                  // bank of window row j (fixed for the row)
    logic [7:0] rhi;                        // per bank: row bit 3
    always_comb begin
        rhi = '0;
        for (int j = 0; j < 7; j++) begin
            automatic int r = int'(y) - 3 + j;
            if (r < 0) r = 0;
            if (r > H - 1) r = H - 1;
            rbank[j] = 3'(r);
            rhi[3'(r)] = 1'(r >> 3);
        end
    end
    logic [XB-1:0] col;
    assign col = (k >= 9'(W)) ? XB'(W - 1) : XB'(k);
    logic fetch;
    assign fetch = k <= 9'(W + 3);
    always_comb
        for (int b = 0; b < 8; b++) begin
            rb_en[b]   = mid && fetch;
            rb_addr[b] = {rhi[b], col};
        end

    logic [7:0] wl [7][9], wr [7][9];       // windows: [row][column], column 8 newest
    always_ff @(posedge clk)
        if (adv && fetch)
            for (int j = 0; j < 7; j++)
                for (int i = 0; i < 9; i++)
                    if (k == 0 || i == 8) begin
                        wl[j][i] <= rl_q[rbank[j]];
                        wr[j][i] <= rr_q[rbank[j]];
                    end else begin
                        wl[j][i] <= wl[j][i + 1];
                        wr[j][i] <= wr[j][i + 1];
                    end

    // ---- S1: census ---------------------------------------------------------------------------------
    function automatic logic [NB-1:0] census(input logic [7:0] w [7][9]);
        logic [NB-1:0] c;
        int n;
        n = NB - 1;
        c = '0;
        for (int j = 0; j < 7; j++)
            for (int i = 0; i < 9; i++)
                if (!(j == 3 && i == 4)) begin
                    c[n] = w[j][i] < w[3][4];
                    n = n - 1;
                end
        return c;
    endfunction
    logic          s1v, s2v, s3v, s4v, s5v, s6v, s7v;
    logic [XB-1:0] x3, x4;
    always_comb begin
        s1v = k >= 9'd5 && k <= 9'(W + 4);
        s2v = k >= 9'd6 && k <= 9'(W + 5);
        s3v = k >= 9'd7 && k <= 9'(W + 6);
        s4v = k >= 9'd8 && k <= 9'(W + 7);
        s5v = k >= 9'd9 && k <= 9'(W + 8);
        s6v = k >= 9'd10 && k <= 9'(W + 9);
        s7v = k >= 9'd73;
        x3  = XB'(k - 9'd7);
        x4  = XB'(k - 9'd8);
    end
    logic [NB-1:0] cl;
    logic [NB-1:0] cr_sr [D];
    logic [D-1:0]  cr_v;
    always_ff @(posedge clk) begin
        if (adv && k == 0) cr_v <= '0;
        else if (adv && s1v) begin
            cl <= census(wl);
            cr_sr[0] <= census(wr);
            for (int d = 1; d < D; d++) cr_sr[d] <= cr_sr[d - 1];
            cr_v <= {cr_v[D-2:0], 1'b1};
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin g_we <= 1'b0; g_addr <= '0; g_wd <= '0; end
        else begin
            g_we <= adv && s1v;
            g_addr <= ybase + AB'(k) - AB'(5);
            g_wd <= wl[3][4];
        end
    end

    // ---- S2: costs -------------------------------------------------------------------------------------
    function automatic logic [5:0] popc(input logic [NB-1:0] v);
        logic [5:0] s;
        s = '0;
        for (int i = 0; i < NB; i++) s = s + 6'(v[i]);
        return s;
    endfunction
    logic [5:0] cost [D], cost_n [D];
    for (genvar d = 0; d < D; d++) begin : g_cost
        assign cost_n[d] = cr_v[d] ? popc(cl ^ cr_sr[d]) : 6'(CB);
    end
    always_ff @(posedge clk) if (adv && s2v) cost <= cost_n;

    // ---- S3: paths --------------------------------------------------------------------------------------
    localparam int PWW = D * LB + LB;      // a row memory word: 64 L + their minimum
    logic [PWW-1:0] pr_q [3];               // 0 top left, 1 top, 2 top right
    logic [LB-1:0]  lh [D], ltl [D], lt [D], ltr [D];
    logic [LB-1:0]  mh, mtl, mt, mtr;
    logic [XB-1:0]  ra [3];
    always_comb begin
        ra[0] = (x3 == 0) ? '0 : x3 - 1'b1;
        ra[1] = x3;
        ra[2] = (x3 == XB'(W - 1)) ? x3 : x3 + 1'b1;
    end
    logic [PWW-1:0] pw [3];
    always_comb begin
        for (int d = 0; d < D; d++) begin
            pw[0][LB * d +: LB] = ltl[d];
            pw[1][LB * d +: LB] = lt[d];
            pw[2][LB * d +: LB] = ltr[d];
        end
        pw[0][D * LB +: LB] = mtl;
        pw[1][D * LB +: LB] = mt;
        pw[2][D * LB +: LB] = mtr;
    end
    for (genvar p = 0; p < 3; p++) begin : g_prow
        sd_ram #(.W (PWW), .D (512)) u_prow (
            .clk, .a_we (adv && s4v), .a_addr (x4), .a_wd (pw[p]),
            .b_en (mid && s3v), .b_addr (ra[p]), .b_rd (pr_q[p])
        );
    end

    // one lane: L(p, d) = C + min(Lq(d), Lq(d-1) + P1, Lq(d+1) + P1, Lmin(q) + P2) - Lmin(q)
    function automatic logic [LB-1:0] lane(input logic [5:0] c, input logic [LB-1:0] l0, lm, lp, mq,
                                           input logic hm, hp, input logic [7:0] p1_, p2_);
        logic [9:0] t, a;
        t = 10'(l0);
        a = 10'(mq) + 10'(p2_);
        if (a < t) t = a;
        a = 10'(lm) + 10'(p1_);
        if (hm && a < t) t = a;
        a = 10'(lp) + 10'(p1_);
        if (hp && a < t) t = a;
        return LB'(10'(c) + t - 10'(mq));
    endfunction
    function automatic logic [LB-1:0] wmin(input logic [PWW-1:0] w);
        return w[D * LB +: LB];
    endfunction
    logic first_row, col0, colw;
    assign first_row = y == 0;
    assign col0 = x3 == 0;
    assign colw = x3 == XB'(W - 1);
    logic [LB-1:0] lh_n [D], ltl_n [D], lt_n [D], ltr_n [D];
    for (genvar d = 0; d < D; d++) begin : g_lane
        localparam bit HM = d > 0, HP = d < D - 1;
        localparam int DM = HM ? d - 1 : d, DP = HP ? d + 1 : d;
        assign lh_n[d]  = col0 ? LB'(cost[d]) : lane(cost[d], lh[d], lh[DM], lh[DP], mh, HM, HP, p1, p2);
        assign ltl_n[d] = (first_row || col0) ? LB'(cost[d]) :
                          lane(cost[d], pr_q[0][LB * d +: LB], pr_q[0][LB * DM +: LB], pr_q[0][LB * DP +: LB],
                               wmin(pr_q[0]), HM, HP, p1, p2);
        assign lt_n[d]  = first_row ? LB'(cost[d]) :
                          lane(cost[d], pr_q[1][LB * d +: LB], pr_q[1][LB * DM +: LB], pr_q[1][LB * DP +: LB],
                               wmin(pr_q[1]), HM, HP, p1, p2);
        assign ltr_n[d] = (first_row || colw) ? LB'(cost[d]) :
                          lane(cost[d], pr_q[2][LB * d +: LB], pr_q[2][LB * DM +: LB], pr_q[2][LB * DP +: LB],
                               wmin(pr_q[2]), HM, HP, p1, p2);
    end
    always_ff @(posedge clk)
        if (adv && s3v) begin lh <= lh_n; ltl <= ltl_n; lt <= lt_n; ltr <= ltr_n; end

    // ---- S4: minima (mid clock), sums ------------------------------------------------------------------
    function automatic logic [LB-1:0] min64(input logic [LB-1:0] v [D]);
        logic [LB-1:0] a [D];
        for (int i = 0; i < D; i++) a[i] = v[i];
        for (int n = D / 2; n >= 1; n = n / 2)
            for (int i = 0; i < n; i++) a[i] = (a[2 * i + 1] < a[2 * i]) ? a[2 * i + 1] : a[2 * i];
        return a[0];
    endfunction
    always_ff @(posedge clk)
        if (mid) begin
            mh <= min64(lh); mtl <= min64(ltl); mt <= min64(lt); mtr <= min64(ltr);
        end
    logic [SB-1:0] s4 [D];
    always_ff @(posedge clk)
        if (adv && s4v)
            for (int d = 0; d < D; d++) s4[d] <= SB'(lh[d]) + SB'(ltl[d]) + SB'(lt[d]) + SB'(ltr[d]);

    // ---- S5: the winner, the right picture's disparities ------------------------------------------------
    logic [SB-1:0] gm [8];
    logic [5:0]    gi [8];
    always_ff @(posedge clk)
        if (mid)
            for (int g = 0; g < 8; g++) begin
                automatic logic [SB-1:0] v [8];
                automatic logic [5:0]    ix [8];
                for (int i = 0; i < 8; i++) begin v[i] = s4[8 * g + i]; ix[i] = 6'(8 * g + i); end
                for (int n = 4; n >= 1; n = n / 2)
                    for (int i = 0; i < n; i++)
                        if (v[2 * i + 1] < v[2 * i]) begin v[i] = v[2 * i + 1]; ix[i] = ix[2 * i + 1]; end
                        else begin v[i] = v[2 * i]; ix[i] = ix[2 * i]; end
                gm[g] <= v[0]; gi[g] <= ix[0];
            end
    logic [SB-1:0] s6 [D];
    logic [5:0]    dl6;
    always_ff @(posedge clk)
        if (adv && s5v) begin
            automatic logic [SB-1:0] v [8];
            automatic logic [5:0]    ix [8];
            for (int i = 0; i < 8; i++) begin v[i] = gm[i]; ix[i] = gi[i]; end
            for (int n = 4; n >= 1; n = n / 2)
                for (int i = 0; i < n; i++)
                    if (v[2 * i + 1] < v[2 * i]) begin v[i] = v[2 * i + 1]; ix[i] = ix[2 * i + 1]; end
                    else begin v[i] = v[2 * i]; ix[i] = ix[2 * i]; end
            dl6 <= ix[0];
            for (int d = 0; d < D; d++) s6[d] <= s4[d];
        end
    // right disparities: every step of the row (S = max, no change, once the row's pixels are past)
    logic [SB-1:0] rm [D];
    logic [5:0]    ri [D];
    logic [5:0]    dr_buf [D];
    logic [SB-1:0] sin [D];
    always_comb for (int d = 0; d < D; d++) sin[d] = s5v ? s4[d] : SMAX;
    logic [5:0]    rfin;
    logic [9:0]    xr;                      // the right pixel entry 63 finishes: k - 9 - 63
    assign rfin = (sin[D - 1] < rm[D - 2]) ? 6'(D - 1) : ri[D - 2];
    assign xr   = 10'(k) - 10'd72;
    always_ff @(posedge clk)
        if (adv) begin
            rm[0] <= sin[0]; ri[0] <= '0;
            for (int d = 1; d < D; d++)
                if (sin[d] < rm[d - 1]) begin rm[d] <= sin[d]; ri[d] <= 6'(d); end
                else begin rm[d] <= rm[d - 1]; ri[d] <= ri[d - 1]; end
            if (k >= 9'd72 && xr < 10'(W)) dr_buf[xr[5:0]] <= rfin;
        end

    // ---- S6: quarter pixel, delay line --------------------------------------------------------------------
    logic [5:0] dly_d [D];
    logic [7:0] dly_q [D];
    logic [9:0] x6;
    assign x6 = 10'(k) - 10'd10;
    always_ff @(posedge clk)
        if (adv && s6v) begin
            automatic logic [5:0] dc = (dl6 == 0) ? 6'd1 : (dl6 == 6'(D - 1)) ? 6'(D - 2) : dl6;
            automatic logic [SB-1:0] a = s6[dc - 1], b = s6[dc], e = s6[dc + 1];
            automatic logic signed [11:0] num = $signed({2'b0, a}) - $signed({2'b0, e});
            automatic logic [12:0] den = 13'({a, 1'b0}) + 13'({e, 1'b0}) - 13'({b, 2'b0});
            automatic logic [11:0] an = num[11] ? 12'(-num) : 12'(num);
            automatic logic [15:0] an8 = {1'b0, an, 3'b0};
            automatic logic [1:0]  kq = 2'(an8 >= 16'(den)) + 2'(an8 >= 16'(den) * 16'd3);
            automatic logic signed [2:0] q;
            if (den == 0 || dl6 == 0 || dl6 == 6'(D - 1)) kq = 2'd0;
            q = (num > 0) ? $signed({1'b0, kq}) : -$signed({1'b0, kq});
            dly_d[x6[5:0]] <= dl6;
            dly_q[x6[5:0]] <= 8'(int'(dl6) * 4 + int'(q));
        end

    // ---- S7: left-right check, out --------------------------------------------------------------------------
    logic [9:0] xc;
    logic [5:0] cd;
    logic [5:0] cdr;
    assign xc  = 10'(k) - 10'd73;
    assign cd  = dly_d[xc[5:0]];
    assign cdr = dr_buf[6'(xc[5:0] - cd)];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin o_valid <= 1'b0; o_x <= '0; o_y <= '0; o_disp <= '0; o_ok <= 1'b0; end
        else begin
            o_valid <= adv && s7v;
            if (adv && s7v) begin
                automatic logic [6:0] dd = (cd > cdr) ? 7'(cd - cdr) : 7'(cdr - cd);
                o_x    <= XB'(xc);
                o_y    <= y;
                o_disp <= dly_q[xc[5:0]];
                o_ok   <= xc >= 10'(cd) && (!lr_on || dd <= 7'd1);
            end
        end
    end
endmodule

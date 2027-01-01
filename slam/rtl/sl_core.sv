// The robot mapper (sl_model.Slam.scan, step for step): for each scan, predict the pose from the
// odometry, match the scan against the map (every heading candidate: all beam ends through the
// rotation unit, 19 map rows a beam into the score ring, readout, best), then add the scan to the
// map (one Bresenham line a beam, a read-modify-write a cell; then, for a wall hit next to the last
// beam's, a second line joining the two ends) and to the screen's layers.
//
// Memories: the map (2 banks x 4096 x 32 cells: even and odd 32-cell words, so any 19 cells of a
// row come in one clock), the three overlay layers (262,144 x 1 each), the list of the scan layer's
// dots (to clear them next scan). The screen (sl_vga) reads them all on their B ports.
//
// Phases: CLEAR (after reset and on request: 262,144 clocks), IDLE, MAPRD (the network side reads
// the map through port A while the core waits), PRED, MATCH, UPD, DONE.
module sl_core import sl_pkg::*; #(
    parameter int SEC = 50_000_000
)(
    input  logic         clk,
    input  logic         rst_n,
    input  cfg_t         cfg,
    // scans (sl_udp)
    input  logic         scan_rdy,
    input  logic         scan_buf,
    input  hdr_t         scan_hdr,
    output logic         scan_take,          // a pulse: the header is taken
    output logic         scan_done,          // a pulse: the buffer is free, res is this scan's
    output res_t         res,
    output logic [10:0]  rr_addr,            // the ranges RAM ({buffer, beam}), a clock later:
    input  logic [15:0]  rr_data,
    // reset
    input  logic         clr_req,            // a pulse: clear the map and restart (done: clr_done)
    output logic         clr_done,
    // map reads by the network side
    input  logic         mr_req,
    output logic         mr_gnt,
    input  logic [11:0]  mr_addr,
    output logic [255:0] mr_rd0, mr_rd1,     // a clock after mr_addr
    // screen
    input  logic [31:0]  n_drop,
    output logic [3:0]   vga_r, vga_g, vga_b,
    output logic         vga_hs, vga_vs,
    output logic         busy,
    output logic [31:0]  stv [16]            // core counters (sl_model.STATS; the network side fills the rest)
);
    // ---- memories ---------------------------------------------------------------------------------
    logic [11:0]  ma_addr [2];
    logic [31:0]  ma_we [2];
    logic [255:0] ma_wd, ma_rd [2], mb_rd [2];
    logic [11:0]  mb_addr;
    for (genvar b = 0; b < 2; b++) begin : g_bank
        sl_map_bank u_bank (.clk, .a_addr (ma_addr[b]), .a_we (ma_we[b]), .a_wd (ma_wd), .a_rd (ma_rd[b]),
                            .b_addr (mb_addr), .b_rd (mb_rd[b]));
    end
    assign mr_rd0 = ma_rd[0];
    assign mr_rd1 = ma_rd[1];
    logic        ov_we [3];
    logic [17:0] ov_addr, ovb_addr;
    logic        ov_wd;
    logic        ovb_rd [3];
    for (genvar l = 0; l < 3; l++) begin : g_ov
        sl_ram_dp #(.AW (18), .DW (1)) u_ov (.clk, .a_we (ov_we[l]), .a_addr (ov_addr), .a_wd (ov_wd),
                                             .b_addr (ovb_addr), .b_rd (ovb_rd[l]));
    end
    logic        dl_we;
    logic [9:0]  dl_waddr, dl_raddr;
    logic [17:0] dl_wd, dl_rd;
    sl_ram_dp #(.AW (10), .DW (18)) u_dots (.clk, .a_we (dl_we), .a_addr (dl_waddr), .a_wd (dl_wd),
                                            .b_addr (dl_raddr), .b_rd (dl_rd));

    // ---- the rotation unit -------------------------------------------------------------------------
    logic               rot_v, rot_ov;
    logic signed [18:0] rot_bx, rot_by;
    logic signed [16:0] rot_u, rot_v2;
    logic [15:0]        rot_a;
    logic [0:0]         rot_tag, rot_otag;
    logic signed [23:0] rot_ox, rot_oy;
    sl_rot #(.TW (1)) u_rot (.clk, .in_v (rot_v), .bx (rot_bx), .by (rot_by), .u (rot_u), .v (rot_v2),
                             .a (rot_a), .in_tag (rot_tag), .out_v (rot_ov), .ox (rot_ox), .oy (rot_oy),
                             .out_tag (rot_otag));

    // ---- the line walker ------------------------------------------------------------------------
    logic       ln_start, ln_step, ln_busy, ln_last;
    logic [8:0] ln_x0, ln_y0, ln_x1, ln_y1, ln_x, ln_y;
    sl_line u_line (.clk, .rst_n, .start (ln_start), .x0 (ln_x0), .y0 (ln_y0), .x1 (ln_x1), .y1 (ln_y1),
                    .step (ln_step), .busy (ln_busy), .last (ln_last), .x (ln_x), .y (ln_y));

    // ---- the score ring -----------------------------------------------------------------------------
    logic                  acc_add, acc_go, acc_first, acc_busy, acc_done;
    logic [6:0]            acc_sc [NR];
    logic signed [4:0]     acc_k;
    logic [9:0]            acc_used;
    logic signed [PSW-1:0] b_ps;
    logic [20:0]           b_score;
    logic signed [4:0]     b_dx, b_dy, b_k;
    logic [9:0]            b_used;
    cfg_t                  c;                   // the configuration, taken at each scan's start
    sl_acc u_acc (.clk, .rst_n, .add_v (acc_add), .add_sc (acc_sc), .go (acc_go), .first (acc_first),
                  .k (acc_k), .used (acc_used), .lxy (c.lxy), .lth (c.lth), .busy (acc_busy), .done (acc_done),
                  .best_ps (b_ps), .best_score (b_score), .best_dx (b_dx), .best_dy (b_dy), .best_k (b_k),
                  .best_used (b_used));

    // ---- state -----------------------------------------------------------------------------------------
    typedef enum logic [3:0] {S_CLEAR, S_IDLE, S_MAPRD, S_PRED, S_PWAIT, S_MINIT, S_MATCH, S_MFIN, S_UCLR,
                              S_UTRAIL, S_UBEAM, S_DONE} st_t;
    typedef enum logic [2:0] {U_RD, U_DATA, U_ROT, U_LRD, U_LWR, U_FST, U_FRD, U_FWR} ust_t;
    st_t         st;
    ust_t        us;
    logic [18:0] cl;                         // clear address
    logic        clr_pend;
    hdr_t        h;
    logic        buf_q;
    logic        first;
    logic [16:0] px_, py_, x_, y_, drx_, dry_, nx, ny, ndrx, ndry, pdrx, pdry;
    logic [15:0] pth, th_, drth_, nth, ndrth, pdrth;
    logic [31:0] oxp, oyp;
    logic [15:0] othp;
    logic [1:0]  pcnt;
    logic [31:0] clocks, mclk;
    logic [9:0]  ndots;
    // matching
    logic signed [4:0] kk;
    logic [15:0] ang;       // the next beam's angle
    logic [9:0]  pi_, used_cnt;
    logic        p1_v;
    logic [15:0] p1_ang;
    logic [3:0]  infl;
    logic [17:0] fifo [16];
    logic [3:0]  f_wp, f_rp;
    logic [4:0]  f_cnt;
    logic        c_act;
    logic [4:0]  c_j;
    logic [8:0]  c_xs, c_ys;
    logic        m1_v, m1_odd, m2_v;
    logic [4:0]  m1_s;
    // update
    logic [9:0]  ui, dci;
    logic [15:0] uang;
    logic        hit_q, dcl_v;
    logic        pv, fl_first;               // the last beam ended in a wall hit at (pvx, pvy); joining: first cell
    logic [8:0]  pvx, pvy, cx1, cy1;         // ... and this beam's end cell
    logic [1:0]  trail;
    logic [31:0] scans, busy_clk, resets, last_used, last_score, frames;

    function automatic logic [16:0] clampp(input logic signed [23:0] v);
        return (v < 0) ? 17'd0 : (v > 24'sd131071) ? 17'd131071 : 17'(v);
    endfunction
    function automatic logic signed [16:0] sat16(input logic [31:0] a, input logic [31:0] b);
        automatic logic signed [32:0] d = $signed({a[31], a}) - $signed({b[31], b});
        return (d > 33'sd32767) ? 17'sd32767 : (d < -33'sd32768) ? -17'sd32768 : 17'(d);
    endfunction
    function automatic logic [15:0] umin(input logic [15:0] a, input logic [15:0] b);
        return (a < b) ? a : b;
    endfunction

    wire        k_last = kk == $signed({1'b0, c.k});
    wire        drained = pi_ == h.n && infl == '0 && f_cnt == '0 && !c_act && !m1_v && !m2_v;
    wire        may_issue = st == S_MATCH && pi_ != h.n && (5'(infl) + f_cnt) < 5'd14;
    wire [15:0] r1 = rr_data;
    wire        r1_use = r1 != '0 && r1 >= c.rmin && r1 <= c.rmax;
    wire [8:0]  rix = rot_ox[16:8], riy = rot_oy[16:8];
    wire        r_in = rot_ox[23:17] == '0 && rot_oy[23:17] == '0;
    wire        r_guard = r_in && rix >= 9'd9 && rix <= 9'd502 && riy >= 9'd9 && riy <= 9'd502;
    wire        pop = (!c_act || c_j == 5'd18) && f_cnt != '0;
    wire        push = st == S_MATCH && rot_ov && r_guard;

    // the map row a beam reads (matching): row, the 32-cell words w0 (the window's start) and w0 + 1
    wire [8:0]  m_row = c_ys + 9'(c_j);
    wire [3:0]  m_w0 = c_xs[8:5];
    wire [3:0]  m_w1 = m_w0 + 4'd1;
    // a cell's update: L - lfree, or L + locc at a hit's end, clamped to +-lmax
    wire signed [8:0] cell_old = $signed({ma_rd[ln_x[5]][8 * ln_x[4:0] + 7], ma_rd[ln_x[5]][8 * ln_x[4:0] +: 8]});
    wire              fill = us == U_FRD || us == U_FWR;
    wire              wall = hit_q && !cell_old[8];                // a hit on a cell not known free
    wire signed [8:0] cell_d = (fill || (ln_last && wall)) ? $signed({2'b00, c.locc}) :
                               (ln_last && hit_q) ? $signed({2'b00, c.ldyn}) : -$signed({2'b00, c.lfree});
    // joining this wall hit to the last beam's: their end cells at most gap apart (and a cell between)
    wire [8:0]  jdx = (cx1 >= pvx) ? cx1 - pvx : pvx - cx1;
    wire [8:0]  jdy = (cy1 >= pvy) ? cy1 - pvy : pvy - cy1;
    wire [8:0]  jd = (jdx > jdy) ? jdx : jdy;
    wire        join_ = pv && jd >= 9'd2 && jd <= 9'(c.gap);
    wire signed [8:0] cell_sum = cell_old + cell_d;
    wire signed [8:0] cell_lm = $signed({2'b00, c.lmax});
    wire [7:0]  cell_new = (cell_sum > cell_lm) ? cell_lm[7:0] : (cell_sum < -cell_lm) ? 8'(-cell_lm) : cell_sum[7:0];

    // ---- port A of the map, the overlay, the ranges --------------------------------------------------
    always_comb begin
        ma_addr[0] = '0; ma_addr[1] = '0; ma_we[0] = '0; ma_we[1] = '0; ma_wd = '0;
        ov_addr = '0; ov_wd = 1'b0; ov_we[0] = 1'b0; ov_we[1] = 1'b0; ov_we[2] = 1'b0;
        rr_addr = '0;
        case (st)
            S_CLEAR: begin
                ma_addr[0] = cl[11:0]; ma_addr[1] = cl[11:0];
                ma_we[0] = cl[18:12] == '0 ? '1 : '0; ma_we[1] = ma_we[0];
                ov_addr = cl[17:0]; ov_we[0] = !cl[18]; ov_we[1] = !cl[18]; ov_we[2] = !cl[18];
            end
            S_MAPRD: begin ma_addr[0] = mr_addr; ma_addr[1] = mr_addr; end
            S_MATCH: begin
                ma_addr[1] = {m_row, m_w0[3:1]};
                ma_addr[0] = {m_row, m_w1[3:1]};
                rr_addr = {buf_q, pi_};
            end
            S_UCLR: begin
                ov_addr = dl_rd; ov_we[0] = dcl_v;
            end
            S_UTRAIL: begin
                ov_addr = {ln_y, ln_x}; ov_wd = 1'b1; ov_we[1] = ln_busy && trail == 2'd1;
                ov_we[2] = ln_busy && trail == 2'd2;
            end
            S_UBEAM: begin
                rr_addr = {buf_q, ui};
                ma_addr[0] = {ln_y, ln_x[8:6]}; ma_addr[1] = ma_addr[0];
                if (us == U_ROT && rot_ov && r_in && hit_q) begin
                    ov_addr = {riy, rix}; ov_wd = 1'b1; ov_we[0] = 1'b1;
                end
                if (us == U_LWR || (us == U_FWR && !fl_first && !ln_last)) begin
                    ma_wd = {32{cell_new}};
                    ma_we[ln_x[5]] = 32'd1 << ln_x[4:0];
                end
            end
            default: ;
        endcase
    end
    assign dl_waddr = ndots;
    assign dl_raddr = dci;
    assign dl_wd = {riy, rix};
    assign dl_we = st == S_UBEAM && us == U_ROT && rot_ov && r_in && hit_q;
    assign mr_gnt = st == S_MAPRD;
    assign busy = st != S_IDLE;

    // the rotation unit's inputs
    always_comb begin
        rot_v = 1'b0; rot_bx = '0; rot_by = '0; rot_u = '0; rot_v2 = '0; rot_a = '0; rot_tag = '0;
        case (st)
            S_PRED: begin
                rot_v = !first && pcnt != 2'd2;
                rot_tag = pcnt[0];
                rot_u = sat16(h.ox, oxp); rot_v2 = sat16(h.oy, oyp);
                if (pcnt == 2'd0) begin rot_bx = 19'(x_); rot_by = 19'(y_); rot_a = th_ - othp; end
                else begin rot_bx = 19'(drx_); rot_by = 19'(dry_); rot_a = drth_ - othp; end
            end
            S_MATCH: begin
                rot_v = p1_v && r1_use; rot_bx = 19'(px_); rot_by = 19'(py_); rot_u = 17'(r1); rot_a = p1_ang;
            end
            S_UBEAM: begin
                rot_v = us == U_DATA && r1 != '0 && r1 >= c.rmin;
                rot_bx = 19'(nx); rot_by = 19'(ny); rot_u = 17'(umin(r1, c.rmax)); rot_a = uang;
            end
            default: ;
        endcase
    end

    // the line walker's inputs
    always_comb begin
        ln_start = 1'b0; ln_step = 1'b0;
        ln_x0 = nx[16:8]; ln_y0 = ny[16:8]; ln_x1 = rix; ln_y1 = riy;
        if (st == S_UTRAIL) begin
            ln_step = 1'b1;
            if (trail == 2'd1) begin
                ln_x0 = first ? nx[16:8] : x_[16:8]; ln_y0 = first ? ny[16:8] : y_[16:8];
                ln_x1 = nx[16:8]; ln_y1 = ny[16:8];
            end else begin
                ln_x0 = first ? ndrx[16:8] : drx_[16:8]; ln_y0 = first ? ndry[16:8] : dry_[16:8];
                ln_x1 = ndrx[16:8]; ln_y1 = ndry[16:8];
            end
            ln_start = !ln_busy && trail != 2'd0 && trail != 2'd3;
        end else if (st == S_UBEAM) begin
            ln_start = (us == U_ROT && rot_ov && r_in && c.map) || us == U_FST;
            ln_step = us == U_LWR || us == U_FWR;
            if (us == U_FST) begin ln_x0 = pvx; ln_y0 = pvy; ln_x1 = cx1; ln_y1 = cy1; end
        end
    end

    // the score ring's inputs
    always_comb begin
        acc_go = st == S_MFIN && !acc_busy && !acc_done;
        acc_first = kk == -$signed({1'b0, c.k});
        acc_k = kk;
        acc_used = used_cnt;
    end

    // ---- the map row pipeline (matching) --------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m1_v <= 1'b0; m1_odd <= 1'b0; m1_s <= '0; m2_v <= 1'b0;
            for (int i = 0; i < NR; i++) acc_sc[i] <= '0;
        end else begin
            m1_v <= c_act && st == S_MATCH;
            m1_odd <= c_xs[5];
            m1_s <= c_xs[4:0];
            m2_v <= m1_v;
            if (m1_v) begin
                automatic logic [511:0] w64 = m1_odd ? {ma_rd[0], ma_rd[1]} : {ma_rd[1], ma_rd[0]};
                for (int i = 0; i < NR; i++) begin
                    automatic logic [7:0] v = w64[8 * (int'(m1_s) + i) +: 8];
                    acc_sc[i] <= v[7] ? 7'd0 : v[6:0];
                end
            end
        end
    end
    assign acc_add = m2_v;

    // ---- the sequencer --------------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_CLEAR; us <= U_RD; cl <= '0; clr_pend <= 1'b0; h <= '0; buf_q <= 1'b0; first <= 1'b1;
            c <= CFG_DEF; px_ <= '0; py_ <= '0; pth <= '0; x_ <= '0; y_ <= '0; th_ <= '0; drx_ <= '0; dry_ <= '0;
            drth_ <= '0; nx <= '0; ny <= '0; nth <= '0; ndrx <= '0; ndry <= '0; ndrth <= '0;
            pdrx <= '0; pdry <= '0; pdrth <= '0; oxp <= '0; oyp <= '0; othp <= '0; pcnt <= '0;
            clocks <= '0; mclk <= '0; ndots <= '0; kk <= '0; ang <= '0; pi_ <= '0; used_cnt <= '0;
            p1_v <= 1'b0; p1_ang <= '0; infl <= '0; f_wp <= '0; f_rp <= '0; f_cnt <= '0;
            c_act <= 1'b0; c_j <= '0; c_xs <= '0; c_ys <= '0; ui <= '0; dci <= '0; uang <= '0; hit_q <= 1'b0;
            pv <= 1'b0; fl_first <= 1'b0; pvx <= '0; pvy <= '0; cx1 <= '0; cy1 <= '0;
            dcl_v <= 1'b0; trail <= '0; scan_take <= 1'b0; scan_done <= 1'b0; clr_done <= 1'b0; res <= '0;
            scans <= '0; busy_clk <= '0; resets <= '0; last_used <= '0; last_score <= '0;
            for (int i = 0; i < 16; i++) fifo[i] <= '0;
        end else begin
            scan_take <= 1'b0; scan_done <= 1'b0; clr_done <= 1'b0;
            if (clr_req) clr_pend <= 1'b1;
            if (st != S_IDLE && st != S_CLEAR && st != S_MAPRD) begin
                clocks <= clocks + 1'b1;
                busy_clk <= busy_clk + 1'b1;
            end
            case (st)
                S_CLEAR: begin
                    cl <= cl + 1'b1;
                    if (cl[18]) begin
                        st <= S_IDLE; cl <= '0; first <= 1'b1; ndots <= '0; clr_done <= 1'b1;
                        x_ <= c.sx; y_ <= c.sy; th_ <= c.sth; drx_ <= c.sx; dry_ <= c.sy; drth_ <= c.sth;
                        resets <= resets + 1'b1;
                        scans <= '0; res <= '0;
                    end
                end
                S_IDLE: begin
                    if (clr_pend || clr_req) begin
                        st <= S_CLEAR; clr_pend <= 1'b0; c <= cfg; cl <= '0;
                    end else if (mr_req) st <= S_MAPRD;
                    else if (scan_rdy) begin
                        st <= S_PRED; h <= scan_hdr; buf_q <= scan_buf; scan_take <= 1'b1; c <= cfg;
                        pcnt <= '0; clocks <= '0;
                    end
                end
                S_MAPRD: if (!mr_req) st <= S_IDLE;
                // ---- 1. predict
                S_PRED: begin
                    if (first) begin
                        px_ <= x_; py_ <= y_; pth <= th_; pdrx <= drx_; pdry <= dry_; pdrth <= drth_;
                        st <= S_PWAIT;
                    end else begin
                        pcnt <= pcnt + 1'b1;
                        if (pcnt == 2'd1) st <= S_PWAIT;
                    end
                end
                S_PWAIT: begin
                    if (rot_ov) begin
                        if (rot_otag == 1'b0) begin
                            px_ <= clampp(rot_ox); py_ <= clampp(rot_oy); pth <= th_ + (h.oth - othp);
                        end else begin
                            pdrx <= clampp(rot_ox); pdry <= clampp(rot_oy); pdrth <= drth_ + (h.oth - othp);
                        end
                    end
                    if (first || (rot_ov && rot_otag == 1'b1)) begin
                        oxp <= h.ox; oyp <= h.oy; othp <= h.oth;
                        kk <= -$signed({1'b0, c.k});
                        if (c.match) st <= S_MINIT;
                        else begin st <= S_UCLR; mclk <= clocks; end
                    end
                end
                // ---- 2. match: a heading's beams
                S_MATCH: begin
                    begin
                        if (may_issue) begin
                            p1_v <= 1'b1; p1_ang <= ang; pi_ <= pi_ + 1'b1; ang <= ang + h.da;
                        end else p1_v <= 1'b0;
                        infl <= infl + (may_issue ? 4'd1 : 4'd0) - ((p1_v && !r1_use) ? 4'd1 : 4'd0) - (rot_ov ? 4'd1 : 4'd0);
                        if (push) begin
                            fifo[f_wp] <= {riy - 9'd9, rix - 9'd9}; f_wp <= f_wp + 1'b1;
                            used_cnt <= used_cnt + 1'b1;
                        end
                        f_cnt <= f_cnt + (push ? 5'd1 : 5'd0) - (pop ? 5'd1 : 5'd0);
                        if (pop) begin
                            {c_ys, c_xs} <= fifo[f_rp]; f_rp <= f_rp + 1'b1; c_j <= '0; c_act <= 1'b1;
                        end else if (c_act) begin
                            if (c_j == 5'd18) c_act <= 1'b0; else c_j <= c_j + 1'b1;
                        end
                        if (drained && !p1_v) st <= S_MFIN;
                    end
                end
                S_MINIT: begin                  // a heading's angle
                    ang <= pth + 16'(kk) * c.step + h.a0;
                    pi_ <= '0; used_cnt <= '0; st <= S_MATCH;
                end
                S_MFIN: if (acc_done) begin
                    if (k_last) begin
                        nx <= clampp(24'(px_) + 24'(b_dx) * 24'sd256);
                        ny <= clampp(24'(py_) + 24'(b_dy) * 24'sd256);
                        nth <= pth + 16'(b_k) * c.step;
                        last_used <= 32'(b_used); last_score <= 32'(b_score);
                        mclk <= clocks;
                        st <= S_UCLR;
                    end else begin
                        kk <= kk + 5'sd1; st <= S_MINIT;
                    end
                end
                // ---- 3. update: the scan layer's old dots
                S_UCLR: begin
                    if (!c.match && dci == '0 && !dcl_v) begin
                        nx <= px_; ny <= py_; nth <= pth; last_used <= '0; last_score <= '0;
                    end
                    ndrx <= pdrx; ndry <= pdry; ndrth <= pdrth;
                    dcl_v <= dci != ndots;
                    if (dci != ndots) dci <= dci + 1'b1;
                    else if (!dcl_v) begin
                        st <= S_UTRAIL; trail <= 2'd1; dci <= '0; ndots <= '0;
                    end
                end
                S_UTRAIL: begin
                    if (ln_last) trail <= trail + 1'b1;
                    if (trail == 2'd3 && !ln_busy) begin
                        st <= S_UBEAM; us <= U_RD; ui <= '0; uang <= nth + h.a0; pv <= 1'b0;
                    end
                end
                S_UBEAM: begin
                    case (us)
                        U_RD: us <= U_DATA;
                        U_DATA: begin
                            hit_q <= r1 <= c.rmax;
                            if (r1 != '0 && r1 >= c.rmin) us <= U_ROT;
                            else begin us <= U_RD; pv <= 1'b0; end
                        end
                        U_ROT: if (rot_ov) begin
                            if (r_in && hit_q) ndots <= ndots + 1'b1;
                            us <= (r_in && c.map) ? U_LRD : U_RD;
                            cx1 <= rix; cy1 <= riy;
                            if (!(r_in && c.map)) pv <= 1'b0;
                        end
                        U_LRD: us <= U_LWR;
                        U_LWR: if (ln_last) begin
                            if (wall && join_) us <= U_FST;
                            else begin us <= U_RD; pv <= wall; pvx <= cx1; pvy <= cy1; end
                        end else us <= U_LRD;
                        U_FST: begin us <= U_FRD; fl_first <= 1'b1; end
                        U_FRD: us <= U_FWR;
                        default: begin                              // U_FWR
                            fl_first <= 1'b0;
                            if (ln_last) begin us <= U_RD; pv <= 1'b1; pvx <= cx1; pvy <= cy1; end
                            else us <= U_FRD;
                        end
                    endcase
                    // next beam
                    if ((us == U_DATA && !(r1 != '0 && r1 >= c.rmin)) || (us == U_ROT && rot_ov && !(r_in && c.map)) ||
                        (us == U_LWR && ln_last && !(wall && join_)) || (us == U_FWR && ln_last)) begin
                        ui <= ui + 1'b1; uang <= uang + h.da;
                        if (ui == h.n - 1'b1) st <= S_DONE;
                    end
                end
                default: begin                  // S_DONE
                    st <= S_IDLE; scan_done <= 1'b1; first <= 1'b0; scans <= scans + 1'b1;
                    x_ <= nx; y_ <= ny; th_ <= nth; drx_ <= ndrx; dry_ <= ndry; drth_ <= ndrth;
                    res <= '{seq: h.seq, x: nx, y: ny, th: nth, drx: ndrx, dry: ndry, drth: ndrth,
                             score: last_score, dx: c.match ? b_dx : 5'd0, dy: c.match ? b_dy : 5'd0,
                             k: c.match ? b_k : 5'd0,
                             used: last_used[9:0], clocks: clocks + 1'b1};
                end
            endcase
        end
    end

    // ---- the screen ---------------------------------------------------------------------------------
    logic [5:0] vx, vy;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin vx <= 6'd16; vy <= 6'd16; end
        else if (st == S_DONE || clr_done) begin
            automatic logic [8:0] rx = (st == S_DONE) ? nx[16:8] : x_[16:8];
            automatic logic [8:0] ry = (st == S_DONE) ? ny[16:8] : y_[16:8];
            vx <= (rx < 9'd240) ? 6'd0 : (rx > 9'd272) ? 6'd32 : 6'(rx - 9'd240);
            vy <= (ry < 9'd240) ? 6'd0 : (ry > 9'd272) ? 6'd32 : 6'(ry - 9'd240);
        end
    end
    logic       tw_we;
    logic [7:0] tw_addr;
    logic [5:0] tw_code;
    logic       frame_p;
    sl_text u_text (.clk, .rst_n, .go (scan_done || clr_done), .scans, .x (x_), .y (y_), .th (th_),
                    .score (32'(res.score)), .dx (res.dx), .dy (res.dy), .k (res.k), .clocks (res.clocks),
                    .drop (n_drop), .mode ({c.map, c.match}), .tw_we, .tw_addr, .tw_code);
    sl_vga u_vga (.clk, .rst_n, .vx, .vy, .rx (x_[16:8]), .ry (y_[16:8]), .mb_addr, .mb_rd, .ovb_addr, .ovb_rd,
                  .tw_we, .tw_addr, .tw_code, .frame (frame_p),
                  .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)       frames <= '0;
        else if (frame_p) frames <= frames + 1'b1;

    always_comb begin
        for (int i = 0; i < 16; i++) stv[i] = '0;
        stv[0] = scans;
        stv[4] = busy_clk;
        stv[5] = mclk;
        stv[6] = res.clocks - mclk;
        stv[7] = res.clocks;
        stv[8] = resets;
        stv[12] = last_used;
        stv[13] = last_score;
        stv[14] = frames;
    end
endmodule

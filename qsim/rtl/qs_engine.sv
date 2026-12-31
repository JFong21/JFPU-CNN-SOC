// The state-vector engine: 2^16 amplitudes in 16 block-RAM banks, 8 pair units, 16 lanes, one
// group of 16 amplitudes (8 pairs) read, transformed and written back every clock
// (qs_model.QSim.apply / reset / sample; docs/learn/88).
//
// Banks: amplitude i lives in bank fold(i) = i[3:0] ^ i[7:4] ^ i[11:8] ^ i[15:12], at address
// i >> 4. A pass on target qubit t sweeps 4 "chosen" index bits across the lanes each clock: t and
// the three bits of 0..3 other than t mod 4 (tb). The chosen bits fold onto 4 different bank bits,
// so the 16 amplitudes of a group sit in 16 different banks (no bank is asked twice in a clock),
// and lane r (named by its bank bit pattern after the group's own fold F is taken off) holds the
// amplitude whose bit t is r[tb]: the pair partners are lanes r and r ^ 2^tb.
//   group base: the free bits (all but the chosen ones) from a counter, in order
//   lane r's index = base | (r & ~2^tb) | r[tb] << t;  its bank = F ^ r;  its address = base >> 4,
//   or with 2^(t-4) added when t >= 4 and r[tb]
//
// Pipeline (clocks after the group's base is registered, s1): s2 the banks' addresses, s4 their
// data, s5 the lanes (bank b -> lane b ^ F), s6 the pairs, s15 the pair units' results, s16 back
// in lanes, s17 the state written back (lane b ^ F -> bank b), s19 p and the display byte, s20 the
// display written, s23 the sums (T, M_q) taken in, s24 the sample's compare.
// Back-to-back passes can't overlap: the next one reads what this one writes.
//
// Pass modes: M_GATE (u, controls, the block-floating-point shift s_pend; E += s), M_RESET (all
// 2^16 amplitudes: 0 but |0...0> = 2^15; E = 0), M_SAMPLE (reads only: identity, s = 0; finds
// the smallest index whose running sum of p passes thr: a group compare in the pass, then 16
// clocks over the 16 lanes of the group that crossed).
module qs_engine import qs_pkg::*; (
    input  logic                 clk,
    input  logic                 rst_n,
    // a pass
    input  logic                 go,            // pulse (while not busy)
    input  mode_t                mode,
    input  logic [3:0]           t,
    input  logic [4:0]           nq,            // 1..16
    input  logic [15:0]          cmask,
    input  logic [15:0]          cval,
    input  logic [7:0][CW-1:0]   u,
    input  logic [TW-1:0]        thr,           // M_SAMPLE: the threshold
    output logic                 busy,
    output logic                 done,          // pulse
    // what the last writing pass left
    output logic [TW-1:0]        tot,
    output logic [TW-1:0]        marg [NQ],
    output logic signed [5:0]    s_pend,
    output logic signed [31:0]   e_exp,
    output logic [15:0]          sample,        // the last M_SAMPLE's index
    output logic [31:0]          n_sat,         // components clipped (should stay 0)
    output logic [31:0]          n_pass,
    output logic [31:0]          pass_clk,      // the last pass's clocks, go to done
    // one amplitude read (while not busy): rd_v three clocks after rd
    input  logic                 rd,
    input  logic [15:0]          rd_i,
    output logic                 rd_v,
    output logic signed [W-1:0]  rd_re,
    output logic signed [W-1:0]  rd_im,
    // the display bytes, for the VGA: vd_q three clocks after vd_loc / vd_bank
    input  logic [BA-1:0]        vd_loc,
    input  logic [3:0]           vd_bank,
    output logic [7:0]           vd_q
);
    localparam int D = 24;                  // the last stage with group side data

    function automatic logic [3:0] fold(input logic [15:0] i);
        return i[3:0] ^ i[7:4] ^ i[11:8] ^ i[15:12];
    endfunction
    function automatic logic [3:0] ins0(input logic [2:0] u, input logic [1:0] b);  // insert a 0 at bit b
        case (b)
            2'd0: return {u, 1'b0};
            2'd1: return {u[2:1], 1'b0, u[0]};
            2'd2: return {u[2], 1'b0, u[1:0]};
            default: return {1'b0, u};
        endcase
    endfunction

    // ---- the pass's constants ----
    mode_t              pm;
    logic [3:0]         pt;
    logic [1:0]         tb;
    logic               thi;                // t >= 4
    logic [15:0]        pcm, pcv, chosen;
    logic [7:0][CW-1:0] pu, pun;
    logic signed [5:0]  s_use;
    logic [4:0]         psh;
    logic signed [44:0] prc;
    logic [11:0]        gmax;
    logic [TW-1:0]      pthr;

    // ---- issue ----
    typedef enum logic [2:0] {E_IDLE, E_ISSUE, E_DRAIN, E_SCAN, E_DONE} est_t;
    est_t       es;
    logic [11:0] g;
    logic [31:0] clk_cnt;
    logic [D:1]  sv, sl;                    // valid, last, per stage
    logic [15:0] sbase [D+1];
    logic [3:0]  sf [D+1];

    // the base of group g: the free bits, lowest first
    logic [15:0] base_g;
    always_comb begin
        automatic logic [10:0] hi = g[11:1];
        automatic logic [11:0] hx;
        automatic int          k = int'(pt) - 4;
        if (!thi) base_g = {g, 4'd0};
        else begin
            hx = '0;
            for (int b = 0; b < 12; b++)
                if (b < k)       hx[b] = hi[b];
                else if (b > k)  hx[b] = hi[b-1];
            base_g = {hx, 4'd0} | (16'(g[0]) << tb);
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            es <= E_IDLE; g <= '0; clk_cnt <= '0; done <= 1'b0;
            pm <= M_GATE; pt <= '0; tb <= '0; thi <= 1'b0; pcm <= '0; pcv <= '0; chosen <= '0;
            pu <= '0; pun <= '0; s_use <= '0; psh <= 5'(FB); prc <= '0; gmax <= '0; pthr <= '0;
            pass_clk <= '0; n_pass <= '0;
        end else begin
            done <= 1'b0;
            if (es != E_IDLE) clk_cnt <= clk_cnt + 1'b1;
            case (es)
                E_IDLE: if (go) begin
                    automatic logic [3:0] tt = (mode == M_GATE) ? t : 4'd0;
                    automatic logic [4:0] nn = (mode == M_RESET) ? 5'd16 : nq;
                    automatic logic signed [5:0] su = (mode == M_GATE) ? s_pend : 6'sd0;
                    automatic logic [15:0] cm = (mode == M_GATE) ? (cmask & ~(16'd1 << tt)) : 16'd0;
                    automatic logic [7:0][CW-1:0] uu = (mode == M_GATE) ? u : U_I;
                    pm <= mode; pt <= tt; tb <= tt[1:0]; thi <= tt >= 4'd4;
                    pcm <= cm; pcv <= cval & cm;
                    chosen <= (16'hF & ~(16'd1 << tt[1:0])) | (16'd1 << tt);
                    pu <= uu;
                    for (int k = 0; k < 8; k++) pun[k] <= k[0] ? -uu[k] : uu[k];
                    s_use <= su;
                    psh <= 5'(FB - su);
                    prc <= 45'sd1 <<< (FB - su - 1);
                    gmax <= (nn <= 5'd4) ? 12'd0 : 12'((1 << (nn - 4)) - 1);
                    pthr <= thr;
                    g <= '0; clk_cnt <= 32'd1;
                    es <= E_ISSUE;
                end
                E_ISSUE: begin
                    g <= g + 1'b1;
                    if (g == gmax) es <= E_DRAIN;
                end
                E_DRAIN: if (sl[D]) es <= (pm == M_SAMPLE) ? E_SCAN : E_DONE;
                E_SCAN: if (scan_done) es <= E_DONE;
                default: begin   // E_DONE
                    es <= E_IDLE; done <= 1'b1; pass_clk <= clk_cnt; n_pass <= n_pass + 1'b1;
                end
            endcase
        end
    end
    assign busy = es != E_IDLE;

    // side data down the pipeline
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin sv <= '0; sl <= '0; end
        else begin
            sv <= {sv[D-1:1], es == E_ISSUE};
            sl <= {sl[D-1:1], es == E_ISSUE && g == gmax};
        end
    end
    always_ff @(posedge clk) begin
        sbase[1] <= base_g;
        sf[1]    <= fold(base_g);
        for (int k = 2; k <= D; k++) begin sbase[k] <= sbase[k-1]; sf[k] <= sf[k-1]; end
    end

    // ---- s2: the banks' addresses (or the single read) ----
    logic [BA-1:0] ra [LANES];
    logic          rd1, rd2, rd3;
    logic [3:0]    rdb1, rdb2, rdb3;
    always_ff @(posedge clk) begin
        for (int b = 0; b < LANES; b++) begin
            automatic logic [3:0] r = 4'(b) ^ sf[1];
            ra[b] <= sbase[1][15:4] | ((thi && r[tb]) ? (12'd1 << (pt - 4'd4)) : 12'd0);
            if (!busy) ra[b] <= rd_i[15:4];
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin rd1 <= 1'b0; rd2 <= 1'b0; rd3 <= 1'b0; rd_v <= 1'b0; end
        else begin rd1 <= rd && !busy; rd2 <= rd1; rd3 <= rd2; rd_v <= rd3; end
    end
    always_ff @(posedge clk) begin rdb1 <= fold(rd_i); rdb2 <= rdb1; rdb3 <= rdb2; end

    // ---- the state banks ----
    logic [2*W-1:0] bq [LANES], bd [LANES];
    logic [BA-1:0]  wa [LANES];
    logic           we;
    for (genvar b = 0; b < LANES; b++) begin : g_bank
        qs_ram #(.W (2 * W), .D (1 << BA)) u_ram (
            .clk, .a_addr (ra[b]), .a_q (bq[b]), .b_addr (wa[b]), .b_we (we), .b_d (bd[b])
        );
    end
    always_ff @(posedge clk) begin
        automatic logic [2*W-1:0] q = bq[rdb3];
        if (rd3) begin rd_re <= q[2*W-1:W]; rd_im <= q[W-1:0]; end
    end

    // ---- s5: lanes; s6: pairs ----
    logic [2*W-1:0] ln [LANES];
    always_ff @(posedge clk)
        for (int r = 0; r < LANES; r++) ln[r] <= bq[4'(r) ^ sf[4]];
    logic signed [W-1:0] pa0r [NPU], pa0i [NPU], pa1r [NPU], pa1i [NPU];
    logic                pen [NPU];
    always_ff @(posedge clk)
        for (int k = 0; k < NPU; k++) begin
            automatic logic [3:0] r0 = ins0(3'(k), tb);
            automatic logic [3:0] r1 = r0 | (4'd1 << tb);
            {pa0r[k], pa0i[k]} <= ln[r0];
            {pa1r[k], pa1i[k]} <= ln[r1];
            pen[k] <= ((sbase[5] | 16'(r0)) & pcm) == pcv;
        end

    // ---- the pair units: s6 -> s15 ----
    logic signed [W-1:0] o0r [NPU], o0i [NPU], o1r [NPU], o1i [NPU];
    logic [3:0]          psat [NPU];
    for (genvar k = 0; k < NPU; k++) begin : g_pu
        qs_pair u_pair (
            .clk, .a0r (pa0r[k]), .a0i (pa0i[k]), .a1r (pa1r[k]), .a1i (pa1i[k]), .en (pen[k]),
            .u (pu), .un (pun), .rc (prc), .sh (psh),
            .o0r (o0r[k]), .o0i (o0i[k]), .o1r (o1r[k]), .o1i (o1i[k]), .sat (psat[k])
        );
    end

    // ---- s16: back to lanes (a reset forces its values) ----
    logic signed [W-1:0] lr [LANES], li [LANES];
    always_ff @(posedge clk)
        for (int r = 0; r < LANES; r++) begin
            automatic logic [2:0] k = (tb == 2'd0) ? 3'(r >> 1) : (tb == 2'd1) ? {r[3:2], r[0]} :
                                      (tb == 2'd2) ? {r[3], r[1:0]} : 3'(r[2:0]);
            automatic logic       hi = r[tb];
            if (pm == M_RESET) begin
                lr[r] <= (sbase[15] == '0 && r == 0) ? 18'sd32768 : '0;
                li[r] <= '0;
            end else begin
                lr[r] <= hi ? o1r[k] : o0r[k];
                li[r] <= hi ? o1i[k] : o0i[k];
            end
        end

    // ---- s16 -> s17: the state written back (lane b ^ F -> bank b) ----
    always_ff @(posedge clk) begin
        we <= sv[16] && pm != M_SAMPLE;
        for (int b = 0; b < LANES; b++) begin
            automatic logic [3:0] r = 4'(b) ^ sf[16];
            bd[b] <= {lr[r], li[r]};
            wa[b] <= sbase[16][15:4] | ((thi && r[tb]) ? (12'd1 << (pt - 4'd4)) : 12'd0);
        end
    end

    // ---- lanes: p, display byte, magnitude (s16 -> s19) ----
    logic [PW-1:0] lp [LANES];
    logic [7:0]    ld [LANES];
    logic [W-1:0]  lm [LANES];
    for (genvar r = 0; r < LANES; r++) begin : g_lane
        qs_lane u_lane (.clk, .re (lr[r]), .im (li[r]), .p (lp[r]), .d (ld[r]), .mag (lm[r]));
    end

    // ---- s19 -> s20: the display written (lane b ^ F -> bank b) ----
    logic [7:0]    dd [LANES];
    logic [BA-1:0] da [LANES];
    logic          dwe;
    always_ff @(posedge clk) begin
        dwe <= sv[19] && pm != M_SAMPLE;
        for (int b = 0; b < LANES; b++) begin
            automatic logic [3:0] r = 4'(b) ^ sf[19];
            dd[b] <= ld[r];
            da[b] <= sbase[19][15:4] | ((thi && r[tb]) ? (12'd1 << (pt - 4'd4)) : 12'd0);
        end
    end
    logic [7:0]  vq [LANES];
    logic [3:0]  vb1, vb2;
    for (genvar b = 0; b < LANES; b++) begin : g_disp
        qs_ram #(.W (8), .D (1 << BA)) u_dram (
            .clk, .a_addr (vd_loc), .a_q (vq[b]), .b_addr (da[b]), .b_we (dwe), .b_d (dd[b])
        );
    end
    always_ff @(posedge clk) begin vb1 <= vd_bank; vb2 <= vb1; vd_q <= vq[vb2]; end

    // ---- the biggest component; saturations ----
    logic [W-1:0] mx, mx_l;
    logic [5:0]   nsat_c;
    always_ff @(posedge clk) begin
        automatic logic [W-1:0] o = '0;
        automatic logic [5:0]   c = '0;
        for (int r = 0; r < LANES; r++) o |= lm[r];
        mx_l <= sv[17] ? o : '0;                   // (lm is s17)
        for (int k = 0; k < NPU; k++) for (int j = 0; j < 4; j++) c += 6'(psat[k][j]);
        nsat_c <= sv[15] ? c : '0;                 // (psat is s15)
    end

    // ---- sums: p is s19; trees to s23 ----
    logic [PW+3:0] t1 [8], t2 [4], t3 [2], tg;
    logic [PW+2:0] sj [4];
    logic [PW+1:0] sj2 [4][2];
    logic [PW:0]   sj1 [4][4];
    always_ff @(posedge clk) begin
        for (int k = 0; k < 8; k++) t1[k] <= (PW+4)'(lp[2*k]) + (PW+4)'(lp[2*k+1]);
        for (int k = 0; k < 4; k++) t2[k] <= t1[2*k] + t1[2*k+1];
        for (int k = 0; k < 2; k++) t3[k] <= t2[2*k] + t2[2*k+1];
        tg <= t3[0] + t3[1];
        // S_j: the lanes with bit j set
        for (int j = 0; j < 4; j++) begin
            automatic int n = 0;
            automatic logic [PW-1:0] sel [8];
            for (int r = 0; r < LANES; r++) if (r[j]) begin sel[n] = lp[r]; n++; end
            for (int k = 0; k < 4; k++) sj1[j][k] <= (PW+1)'(sel[2*k]) + (PW+1)'(sel[2*k+1]);
            for (int k = 0; k < 2; k++) sj2[j][k] <= (PW+2)'(sj1[j][2*k]) + (PW+2)'(sj1[j][2*k+1]);
            sj[j] <= (PW+3)'(sj2[j][0]) + (PW+3)'(sj2[j][1]);
        end
    end
    // (tg at s23, sj at s22: one more register for sj)
    logic [PW+2:0] sjd [4];
    always_ff @(posedge clk) sjd <= sj;

    // accumulate at s23
    logic [TW-1:0] tacc, macc [NQ], cprev;
    logic          found, f_pend;
    logic [PW-1:0] cap_p [LANES], lpd [LANES][5];
    logic [TW-1:0] cap_c;
    logic [15:0]   cap_base;
    logic [W-1:0]  mxacc;
    logic [31:0]   satacc;
    wire  clr = go && !busy;
    always_ff @(posedge clk) begin
        for (int r = 0; r < LANES; r++) begin
            lpd[r][0] <= lp[r];
            for (int k = 1; k < 5; k++) lpd[r][k] <= lpd[r][k-1];
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tacc <= '0; cprev <= '0; found <= 1'b0; f_pend <= 1'b0; cap_c <= '0; cap_base <= '0;
            for (int q = 0; q < NQ; q++) macc[q] <= '0;
            for (int r = 0; r < LANES; r++) cap_p[r] <= '0;
            mxacc <= '0; satacc <= '0;
        end else if (clr) begin
            tacc <= '0; cprev <= '0; found <= 1'b0; f_pend <= 1'b0;
            for (int q = 0; q < NQ; q++) macc[q] <= '0;
            mxacc <= '0; satacc <= '0;
        end else begin
            mxacc  <= mxacc | mx_l;
            satacc <= satacc + 32'(nsat_c);
            f_pend <= 1'b0;
            if (sv[23]) begin
                tacc  <= tacc + TW'(tg);
                cprev <= tacc;
                for (int q = 0; q < NQ; q++)
                    if (chosen[q])         macc[q] <= macc[q] + TW'(sjd[q % 4]);
                    else if (sbase[23][q]) macc[q] <= macc[q] + TW'(tg);
                // the sample's group: the running sum passes thr here (checked next clock)
                f_pend <= 1'b1;
            end
            // s24: tacc includes this group; cprev is the sum before it; lpd[*][4] its lanes' p
            if (f_pend && !found && tacc > pthr) begin
                found <= 1'b1; cap_c <= cprev; cap_base <= sbase[24];
                for (int r = 0; r < LANES; r++) cap_p[r] <= lpd[r][4];
            end
        end
    end

    // ---- the scan of the sample's group (natural order: chosen bits 0..3, lane r = index bits) ----
    logic [4:0]    sk;
    logic [TW-1:0] sacc;
    logic          scan_done, sfound;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin sk <= '0; sacc <= '0; scan_done <= 1'b0; sfound <= 1'b0; sample <= '0; end
        else if (es != E_SCAN) begin
            sk <= '0; scan_done <= 1'b0; sfound <= 1'b0;
        end else if (!scan_done) begin
            if (!found) begin
                sample <= 16'((1 << ((nq < 5'd4) ? 4 : int'(nq))) - 1); scan_done <= 1'b1;
            end else begin
                automatic logic [TW-1:0] a = ((sk == '0) ? cap_c : sacc) + TW'(cap_p[sk[3:0]]);
                sacc <= a;
                if (a > pthr || sk == 5'd15) begin sample <= cap_base | 16'(sk[3:0]); scan_done <= 1'b1; end
                sk <= sk + 1'b1;
            end
        end
    end

    // ---- the pass's results ----
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tot <= '0; s_pend <= '0; e_exp <= '0; n_sat <= '0;
            for (int q = 0; q < NQ; q++) marg[q] <= '0;
        end else if (es == E_DONE && pm != M_SAMPLE) begin
            automatic logic [4:0] L = '0;
            for (int b = 0; b < W; b++) if (mxacc[b]) L = 5'(b);
            tot <= tacc;
            marg <= macc;
            s_pend <= (mxacc == '0) ? 6'sd0 : (L > 5'd17) ? -6'sd2 : 6'sd15 - 6'(L);
            e_exp <= (pm == M_RESET) ? 32'sd0 : e_exp + 32'(s_use);
            n_sat <= n_sat + satacc;
        end
    end
endmodule

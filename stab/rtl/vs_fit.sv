// FIT and SMOOTH: the frame's motion from the match list, then the smoothing filter
// (vs_model.ransac, lsq, smooth_step).
//
// RANSAC: K = 64 hypotheses. Each draws two matches i, j (32-bit xorshift; index = top 16 bits
// x n / 65536), and if they are at least 24 pixels apart, the similarity through them:
//     inv = 2^40 / |dp|^2,  a = ((dq . dp) inv) >> 24,  b = ((dq x dp) inv) >> 24  (Q16)
//     t = q_i - A p_i
// then counts the matches it puts within 2 pixels (one a clock, pipelined). The hypothesis
// with the most wins (the first, on a tie). Least squares over its inliers (closed form for a
// similarity, from 8 sums), with one shared wide multiplier and one serial divider:
//     D  = n Spp - (Spx^2 + Spy^2)       a = floor(2^16 (n Sa - Spx Sqx - Spy Sqy) / D)
//     tx = floor((Sqx - (a Spx - b Spy) / 2^16) / n)      (b, ty likewise)
// a and b saturate at +-2^19. Fewer than 6 inliers, or D <= 0: no motion this frame.
//
// SMOOTH, per parameter (shift x, y, rotation, zoom), an alpha-beta filter written as offsets
// from the real path (D = smoothed - real, V = velocity, 8 extra fraction bits):
//     e = m - D - V,  D' = clamp(e/2^a - e, margin),  V' = clamp(V + e/2^(2a+1)),  corr = -D'
module vs_fit import vs_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  logic        news,          // a new stream: the filter starts again
    input  logic [5:0]  n,
    input  logic [1:0]  ash_sel,
    output logic [5:0]  idx,           // the match list, read combinationally
    input  logic signed [13:0] px,
    input  logic signed [13:0] py,
    input  logic signed [13:0] qx,
    input  logic signed [13:0] qy,
    output logic        done,
    output logic        ok,
    output logic [5:0]  ninl,
    output corr_t       motion,
    output corr_t       corr
);
    typedef enum logic [4:0] {
        F_IDLE, F_DRAW1, F_DRAW2, F_RDI, F_RDJ, F_HYP, F_INV, F_AB, F_AB2, F_T, F_T2, F_CNT, F_NEXT,
        F_LS, F_WIDE, F_DA, F_DB, F_TXM, F_TX, F_TY, F_MOT, F_SMOOTH
    } fst_t;
    fst_t fs;

    logic [31:0] rng;
    logic [6:0]  hcnt;
    logic [5:0]  ii, jj;
    logic signed [13:0] mi [4];
    logic signed [13:0] mj [4];

    // ---- serial divider: q = floor(num / den), 24 quotient bits, num >= 0, den > 0 ------------------
    logic        dv_go, dv_busy, dv_ovf;
    logic [63:0] dv_num, dv_rem;
    logic [39:0] dv_den;
    logic [23:0] dv_q;
    logic [4:0]  dv_i;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin dv_busy <= 1'b0; dv_rem <= '0; dv_q <= '0; dv_i <= '0; dv_ovf <= 1'b0; end
        else if (dv_go) begin
            dv_busy <= 1'b1; dv_rem <= dv_num; dv_q <= '0; dv_i <= 5'd23;
            dv_ovf <= dv_num >= (64'(dv_den) << 24);
        end else if (dv_busy) begin
            automatic logic [63:0] s = 64'(dv_den) << dv_i;
            if (dv_rem >= s) begin dv_rem <= dv_rem - s; dv_q[dv_i] <= 1'b1; end
            if (dv_i == 5'd0) dv_busy <= 1'b0;
            else dv_i <= dv_i - 1'b1;
        end
    end

    // ---- shared wide multiplier (2 clocks) ----------------------------------------------------------
    logic signed [35:0] mu_a, mu_b;
    logic signed [71:0] mu_p1, mu_p;
    always_ff @(posedge clk) begin
        mu_p1 <= mu_a * mu_b;
        mu_p  <= mu_p1;
    end

    // ---- the inlier pipeline (counting and least-squares sums) -------------------------------------
    logic signed [23:0] ha, hb;           // the hypothesis being tested (a, b Q16)
    logic signed [23:0] htx, hty;         // (Q4)
    logic        pl_go, pl_ls;            // run over the list; with least-squares sums
    logic [5:0]  pl_k;
    logic        p1v, p2v, p3v, p4v;
    logic signed [13:0] p1x, p1y, p1qx, p1qy;
    logic signed [47:0] p2ax, p2by, p2bx, p2ay;
    logic signed [13:0] p2x, p2y, p2qx, p2qy;
    logic signed [39:0] p3ex, p3ey;
    logic signed [13:0] p3x, p3y, p3qx, p3qy;
    logic [47:0] p4e2;
    logic signed [13:0] p4x, p4y, p4qx, p4qy;
    logic [6:0]  cnt;
    logic signed [23:0] spx, spy, sqx, sqy;
    logic [35:0] spp;
    logic signed [35:0] sa, sb;
    logic        pl_busy;
    assign pl_busy = pl_go || p1v || p2v || p3v || p4v;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin p1v <= 1'b0; p2v <= 1'b0; p3v <= 1'b0; p4v <= 1'b0; end
        else begin p1v <= pl_go; p2v <= p1v; p3v <= p2v; p4v <= p3v; end
    end
    always_ff @(posedge clk) begin
        p1x <= px; p1y <= py; p1qx <= qx; p1qy <= qy;
        p2ax <= 48'(ha) * 48'(p1x); p2by <= 48'(hb) * 48'(p1y);
        p2bx <= 48'(hb) * 48'(p1x); p2ay <= 48'(ha) * 48'(p1y);
        p2x <= p1x; p2y <= p1y; p2qx <= p1qx; p2qy <= p1qy;
        p3ex <= 40'(p2qx) - 40'((p2ax - p2by) >>> 16) - 40'(htx);
        p3ey <= 40'(p2qy) - 40'((p2bx + p2ay) >>> 16) - 40'(hty);
        p3x <= p2x; p3y <= p2y; p3qx <= p2qx; p3qy <= p2qy;
        p4e2 <= 48'(p3ex * p3ex) + 48'(p3ey * p3ey);
        p4x <= p3x; p4y <= p3y; p4qx <= p3qx; p4qy <= p3qy;
    end

    // ---- smoothing --------------------------------------------------------------------------------------
    logic signed [31:0] Ds [4];
    logic signed [31:0] Vs [4];
    logic [2:0] ash;
    always_comb begin
        case (ash_sel)
            2'd0: ash = 3'd4;
            2'd1: ash = 3'd3;
            2'd2: ash = 3'd5;
            default: ash = 3'd2;
        endcase
    end
    function automatic logic signed [31:0] clamp32(input logic signed [31:0] v, input logic signed [31:0] lim);
        return (v > lim) ? lim : (v < -lim) ? -lim : v;
    endfunction

    // ---- control --------------------------------------------------------------------------------------
    logic signed [23:0] ba, bb, btx, bty; // best hypothesis
    logic [6:0]  bcnt;
    logic signed [47:0] wD, wNa, wNb;
    logic [3:0]  wk;                      // wide-multiply step
    logic signed [23:0] fa, fb, ftx;
    logic        dv_neg;
    logic [1:0]  dv_kind;                 // 0 inv, 1 a, 2 b, 3 t
    logic signed [47:0] tnum;
    logic signed [15:0] mtx, mty, mr, mz;

    function automatic logic [31:0] xs(input logic [31:0] v);
        logic [31:0] x;
        x = v;
        x = x ^ (x << 13);
        x = x ^ (x >> 17);
        x = x ^ (x << 5);
        return x;
    endfunction

    logic [5:0] ridx;
    assign idx = pl_go ? pl_k : ridx;

    // the signed result of the divider for the current operation
    logic signed [23:0] dv_res;
    always_comb begin
        automatic logic [24:0] t = 25'(dv_q) + 25'd1;
        if (dv_kind == 2'd1 || dv_kind == 2'd2) begin
            if (!dv_neg) dv_res = (dv_ovf || dv_q >= 24'd524288) ? 24'sd524287 : 24'(dv_q);
            else         dv_res = (dv_ovf || t > 25'd524288) ? -24'sd524288 : -24'(t);
        end else begin
            dv_res = dv_neg ? -24'(t) : 24'(dv_q);
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fs <= F_IDLE; rng <= SEED; hcnt <= '0; ii <= '0; jj <= '0; done <= 1'b0; ok <= 1'b0; ninl <= '0;
            for (int k = 0; k < 4; k++) begin mi[k] <= '0; mj[k] <= '0; Ds[k] <= '0; Vs[k] <= '0; end
            dv_go <= 1'b0; dv_num <= '0; dv_den <= '0; dv_neg <= 1'b0; dv_kind <= '0;
            mu_a <= '0; mu_b <= '0; ha <= '0; hb <= '0; htx <= '0; hty <= '0;
            pl_go <= 1'b0; pl_ls <= 1'b0; pl_k <= '0; cnt <= '0;
            spx <= '0; spy <= '0; sqx <= '0; sqy <= '0; spp <= '0; sa <= '0; sb <= '0;
            ba <= '0; bb <= '0; btx <= '0; bty <= '0; bcnt <= '0; wD <= '0; wNa <= '0; wNb <= '0; wk <= '0;
            fa <= '0; fb <= '0; ftx <= '0; tnum <= '0; ridx <= '0;
            mtx <= '0; mty <= '0; mr <= '0; mz <= '0; motion <= '0; corr <= '0;
        end else begin
            done <= 1'b0; dv_go <= 1'b0;
            // the inlier pipeline's tail
            if (pl_go) begin
                if (pl_k == n - 1'b1) pl_go <= 1'b0;
                pl_k <= pl_k + 1'b1;
            end
            if (p4v && p4e2 <= 48'(THR2)) begin
                cnt <= cnt + 1'b1;
                if (pl_ls) begin
                    spx <= spx + 24'(p4x); spy <= spy + 24'(p4y);
                    sqx <= sqx + 24'(p4qx); sqy <= sqy + 24'(p4qy);
                    spp <= spp + 36'(p4x * p4x) + 36'(p4y * p4y);
                    sa  <= sa + 36'(p4x * p4qx) + 36'(p4y * p4qy);
                    sb  <= sb + 36'(p4x * p4qy) - 36'(p4y * p4qx);
                end
            end
            case (fs)
            F_IDLE: if (start) begin
                if (news) for (int k = 0; k < 4; k++) begin Ds[k] <= '0; Vs[k] <= '0; end
                hcnt <= '0; bcnt <= '0; fs <= F_DRAW1;
            end
            F_DRAW1: begin
                automatic logic [31:0] r1 = xs(rng);
                rng <= r1;
                ii <= 6'((32'(r1[31:16]) * 32'(n)) >> 16);
                fs <= F_DRAW2;
            end
            F_DRAW2: begin
                automatic logic [31:0] r2 = xs(rng);
                rng <= r2;
                jj <= 6'((32'(r2[31:16]) * 32'(n)) >> 16);
                ridx <= ii;
                fs <= F_RDI;
            end
            F_RDI: begin
                mi[0] <= px; mi[1] <= py; mi[2] <= qx; mi[3] <= qy;
                ridx <= jj;
                fs <= F_RDJ;
            end
            F_RDJ: begin
                mj[0] <= px; mj[1] <= py; mj[2] <= qx; mj[3] <= qy;
                fs <= F_HYP;
            end
            F_HYP: begin
                automatic logic signed [15:0] dpx = 16'(mj[0]) - 16'(mi[0]);
                automatic logic signed [15:0] dpy = 16'(mj[1]) - 16'(mi[1]);
                automatic logic [31:0] d2 = 32'(dpx * dpx) + 32'(dpy * dpy);
                if (n < 6'd2 || ii == jj || d2 < 32'(DMIN)) fs <= F_NEXT;
                else begin
                    dv_go <= 1'b1; dv_num <= 64'd1 << 40; dv_den <= 40'(d2); dv_neg <= 1'b0; dv_kind <= 2'd0;
                    fs <= F_INV;
                end
            end
            F_INV: if (!dv_go && !dv_busy) begin
                automatic logic signed [15:0] dpx = 16'(mj[0]) - 16'(mi[0]);
                automatic logic signed [15:0] dpy = 16'(mj[1]) - 16'(mi[1]);
                automatic logic signed [15:0] dqx = 16'(mj[2]) - 16'(mi[2]);
                automatic logic signed [15:0] dqy = 16'(mj[3]) - 16'(mi[3]);
                automatic logic signed [35:0] na = 36'(dqx * dpx) + 36'(dqy * dpy);
                automatic logic signed [35:0] nb = 36'(dqy * dpx) - 36'(dqx * dpy);
                // a = (na inv) >> 24: the shared multiplier, then b
                mu_a <= na; mu_b <= 36'(dv_res);
                tnum <= 48'(nb);
                fs <= F_AB; wk <= '0;
            end
            F_AB: begin
                // the multiplier's operands were set a clock before wk 0 (a) and at wk 0 (b); a
                // product is ready 3 clocks after its operands are set
                wk <= wk + 1'b1;
                if (wk == 4'd0) begin mu_a <= 36'(tnum); end
                if (wk == 4'd2) begin ha <= 24'(mu_p >>> 24); end
                if (wk == 4'd3) begin hb <= 24'(mu_p >>> 24); fs <= F_AB2; end
            end
            F_AB2: begin
                // t = q_i - A p_i
                htx <= 24'(32'(mi[2]) - 32'((48'(ha) * 48'(mi[0]) - 48'(hb) * 48'(mi[1])) >>> 16));
                hty <= 24'(32'(mi[3]) - 32'((48'(hb) * 48'(mi[0]) + 48'(ha) * 48'(mi[1])) >>> 16));
                fs <= F_T;
            end
            F_T: begin
                cnt <= '0; pl_ls <= 1'b0; pl_k <= '0;
                pl_go <= n != 6'd0;
                fs <= F_T2;
            end
            F_T2: if (!pl_busy) fs <= F_CNT;
            F_CNT: begin
                if (cnt > bcnt) begin bcnt <= cnt; ba <= ha; bb <= hb; btx <= htx; bty <= hty; end
                fs <= F_NEXT;
            end
            F_NEXT: begin
                hcnt <= hcnt + 1'b1;
                if (hcnt == 7'(K - 1)) begin
                    // least squares over the best one's inliers
                    if (bcnt < 7'(MININL)) fs <= F_MOT;
                    else begin
                        ha <= ba; hb <= bb; htx <= btx; hty <= bty;
                        cnt <= '0; pl_ls <= 1'b1; pl_k <= '0; pl_go <= 1'b1;
                        spx <= '0; spy <= '0; sqx <= '0; sqy <= '0; spp <= '0; sa <= '0; sb <= '0;
                        fs <= F_LS;
                    end
                    ok <= 1'b0;
                end else fs <= F_DRAW1;
            end
            F_LS: if (!pl_busy) begin fs <= F_WIDE; wk <= '0; end
            F_WIDE: begin
                // nine products through the shared multiplier: operands set at wk = 0..8, each
                // product ready 3 clocks later (wk = 3..11)
                wk <= wk + 1'b1;
                case (wk)
                    4'd0: begin mu_a <= 36'(cnt); mu_b <= 36'(spp); end
                    4'd1: begin mu_a <= 36'(spx); mu_b <= 36'(spx); end
                    4'd2: begin mu_a <= 36'(spy); mu_b <= 36'(spy); end
                    4'd3: begin mu_a <= 36'(cnt); mu_b <= sa;       wD  <= 48'(mu_p); end
                    4'd4: begin mu_a <= 36'(spx); mu_b <= 36'(sqx); wD  <= wD - 48'(mu_p); end
                    4'd5: begin mu_a <= 36'(spy); mu_b <= 36'(sqy); wD  <= wD - 48'(mu_p); end
                    4'd6: begin mu_a <= 36'(cnt); mu_b <= sb;       wNa <= 48'(mu_p); end
                    4'd7: begin mu_a <= 36'(spx); mu_b <= 36'(sqy); wNa <= wNa - 48'(mu_p); end
                    4'd8: begin mu_a <= 36'(spy); mu_b <= 36'(sqx); wNa <= wNa - 48'(mu_p); end
                    4'd9:  wNb <= 48'(mu_p);
                    4'd10: wNb <= wNb - 48'(mu_p);
                    4'd11: wNb <= wNb + 48'(mu_p);
                    default: begin
                        if (wD <= 0) fs <= F_MOT;
                        else begin
                            dv_go <= 1'b1; dv_den <= 40'(wD); dv_kind <= 2'd1;
                            dv_neg <= wNa < 0;
                            dv_num <= (wNa < 0) ? (64'(-wNa) << 16) - 64'd1 : 64'(wNa) << 16;
                            fs <= F_DA;
                        end
                    end
                endcase
            end
            F_DA: if (!dv_go && !dv_busy) begin
                fa <= dv_res;
                dv_go <= 1'b1; dv_kind <= 2'd2; dv_neg <= wNb < 0;
                dv_num <= (wNb < 0) ? (64'(-wNb) << 16) - 64'd1 : 64'(wNb) << 16;
                fs <= F_DB;
            end
            F_DB: if (!dv_go && !dv_busy) begin
                fb <= dv_res;
                wk <= '0;
                fs <= F_TXM;
            end
            F_TXM: begin
                // the two t numerators: Sq - (A Sp) >> 16, then / n
                wk <= wk + 1'b1;
                if (wk == 4'd0) begin
                    tnum <= 48'(sqx) - ((48'(fa) * 48'(spx) - 48'(fb) * 48'(spy)) >>> 16);
                end
                if (wk == 4'd1) begin
                    automatic logic signed [47:0] t = tnum;
                    dv_go <= 1'b1; dv_kind <= 2'd3; dv_den <= 40'(cnt); dv_neg <= t < 0;
                    dv_num <= (t < 0) ? 64'(-t) - 64'd1 : 64'(t);
                    tnum <= 48'(sqy) - ((48'(fb) * 48'(spx) + 48'(fa) * 48'(spy)) >>> 16);
                    fs <= F_TX;
                end
            end
            F_TX: if (!dv_go && !dv_busy) begin
                automatic logic signed [47:0] t = tnum;
                ftx <= dv_res;
                dv_go <= 1'b1; dv_kind <= 2'd3; dv_neg <= t < 0;
                dv_num <= (t < 0) ? 64'(-t) - 64'd1 : 64'(t);
                fs <= F_TY;
            end
            F_TY: if (!dv_go && !dv_busy) begin
                automatic logic signed [23:0] az = fa - 24'sd65536;
                ok <= 1'b1;
                ninl <= 6'(cnt);
                mtx <= 16'(ftx);
                mty <= 16'(dv_res);
                mr  <= (fb > 24'sd8192) ? 16'sd8192 : (fb < -24'sd8192) ? -16'sd8192 : 16'(fb);
                mz  <= (az > 24'sd8192) ? 16'sd8192 : (az < -24'sd8192) ? -16'sd8192 : 16'(az);
                fs <= F_SMOOTH;
            end
            F_MOT: begin
                // no motion found
                ok <= 1'b0; ninl <= '0;
                mtx <= '0; mty <= '0; mr <= '0; mz <= '0;
                fs <= F_SMOOTH;
            end
            F_SMOOTH: begin
                automatic logic signed [15:0] m [4];
                automatic logic signed [31:0] lim [4];
                automatic corr_t c;
                m[0] = mtx; m[1] = mty; m[2] = mr; m[3] = mz;
                lim[0] = 32'(MARGIN_T) <<< F; lim[1] = 32'(MARGIN_TY) <<< F;
                lim[2] = 32'(MARGIN_R) <<< F; lim[3] = 32'(MARGIN_R) <<< F;
                for (int k = 0; k < 4; k++) begin
                    automatic logic signed [31:0] e = (32'(m[k]) <<< F) - Ds[k] - Vs[k];
                    automatic logic signed [31:0] d = clamp32((e >>> ash) - e, lim[k]);
                    automatic logic signed [31:0] v = clamp32(Vs[k] + (e >>> ({ash, 1'b0} + 4'd1)), 32'(VMAX));
                    automatic logic signed [31:0] cc = (-d) >>> F;
                    Ds[k] <= d; Vs[k] <= v;
                    case (k)
                        0: c.tx = 16'(cc);
                        1: c.ty = 16'(cc);
                        2: c.r  = 16'(cc);
                        default: c.z = 16'(cc);
                    endcase
                end
                corr <= c;
                motion <= '{tx: mtx, ty: mty, r: mr, z: mz};
                done <= 1'b1;
                fs <= F_IDLE;
            end
            default: fs <= F_IDLE;
            endcase
        end
    end
endmodule

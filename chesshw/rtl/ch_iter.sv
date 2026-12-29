// The "next move" iterator of the move generator (see ch_gen for the move order), alone so
// that formal/iter can prove it: the move it returns is always the smallest key after the
// last one among the moves in the matrix, for any matrix.
//
//   mvT[t]  from-squares of the moves to t      tv  bit vr*64+t: a move goes to t, victim rank vr
//   vr[t]   victim rank of t                    am[a]  squares holding attacker rank a
// Answers come 4 clocks after a request (a pipeline: I1a column + masks, I1b first set bits,
// I2a the new target's column, I2b its first attacker); the inputs must hold still meanwhile.
module ch_iter (
    input  logic          clk,
    input  logic [63:0]   mvT [64],
    input  logic [383:0]  tv,
    input  logic [2:0]    vr [64],
    input  logic [63:0]   am [6],
    input  logic          it_req,
    input  logic          it_chk,
    input  logic          it_first,
    input  logic [2:0]    it_start,
    input  logic [2:0]    it_max,
    input  ch_pkg::okey_t it_last,
    input  ch_pkg::move_t it_q,
    input  logic          it_quiet,
    output logic          it_done,
    output logic          it_found,
    output ch_pkg::okey_t it_key
);
    import ch_pkg::*;
    logic [63:0] mvT_r [64];
    logic [383:0] tv_r;
    logic [2:0]  vr_r [64];
    logic [63:0] am_r [6];
    assign mvT_r = mvT;
    assign tv_r  = tv;
    assign vr_r  = vr;
    assign am_r  = am;

    // ---------------- first set bit at or after a bound, 384 bits
    function automatic logic [3:0] pri8(input logic [7:0] v);     // {found, index}
        for (int i = 7; i >= 0; i--) if (v[i]) pri8 = {1'b1, 3'(i)};
        if (v == 8'd0) pri8 = 4'd0;
    endfunction
    function automatic logic [6:0] ffs64(input logic [63:0] v);   // {found, index}
        logic [7:0] any;
        logic [3:0] g, b;
        for (int i = 0; i < 8; i++) any[i] = |v[8*i +: 8];
        g = pri8(any);
        b = pri8(v[8*g[2:0] +: 8]);
        return {g[3], g[2:0], b[2:0]};
    endfunction
    function automatic logic [9:0] ffs384(input logic [383:0] v); // {found, index}
        logic [6:0] r [6];
        logic [9:0] o;
        for (int c = 0; c < 6; c++) r[c] = ffs64(v[64*c +: 64]);
        o = 10'd0;
        for (int c = 5; c >= 0; c--) if (r[c][6]) o = {1'b1, 3'(c), r[c][5:0]};
        return o;
    endfunction
    function automatic logic [383:0] from_bound(input logic [9:0] lb);   // bit i = (i >= lb)
        logic [383:0] m;
        for (int i = 0; i < 384; i++) m[i] = 10'(i) >= lb;
        return m;
    endfunction

    // attacker-ordered view of one column: bit a*64+f = column[f] and f holds rank a
    function automatic logic [383:0] by_attacker(input logic [63:0] col, input logic [63:0] amv [6]);
        logic [383:0] o;
        for (int a = 0; a < 6; a++) o[64*a +: 64] = col & amv[a];
        return o;
    endfunction

    // ---------------- I1a: pick the column of the last move's target, mask both vectors
    logic [63:0]  colA;
    logic [9:0]   lbA, lbT;
    logic [383:0] avA_r, tvm_r;
    logic         s1_v, s1_chk, s1_promo, s1_quiet, s1_first;
    okey_t        s1_last;
    move_t        s1_q;
    always_comb begin
        colA = mvT_r[it_last.t];
        lbA  = 10'(it_last.ar) * 10'd64 + 10'(it_last.f) + 10'd1;
        lbT  = it_first ? 10'(it_start) * 10'd64 : 10'(it_last.vr) * 10'd64 + 10'(it_last.t) + 10'd1;
    end
    always_ff @(posedge clk) begin
        avA_r    <= by_attacker(colA, am_r) & from_bound(lbA);
        tvm_r    <= tv_r & from_bound(lbT) & ~from_bound(10'(it_max) * 10'd64 + 10'd64);
        s1_v     <= it_req;
        s1_chk   <= it_chk;
        s1_first <= it_first;
        s1_last  <= it_last;
        s1_q     <= it_q;
        s1_quiet <= it_quiet;
        s1_promo <= !it_first && it_last.ar == 3'd0 && is_last_rank(it_last.t) && it_last.pr != 2'd3;
    end

    // ---------------- I1b: first set bits
    logic          s2_v, s2_chk, s2_promo, s2_quiet;
    logic [9:0]    s2_A, s2_T;
    okey_t         s2_last;
    move_t         s2_q;
    always_ff @(posedge clk) begin
        s2_v     <= s1_v;
        s2_chk   <= s1_chk;
        s2_last  <= s1_last;
        s2_q     <= s1_q;
        s2_quiet <= s1_quiet;
        s2_promo <= s1_promo;
        s2_A     <= s1_first ? 10'd0 : ffs384(avA_r);
        s2_T     <= ffs384(tvm_r);
    end

    // ---------------- I2a: the column of the new target (or of the checked move)
    logic [63:0]   colB_r;
    logic          s3_v, s3_chk, s3_promo, s3_quiet;
    logic [9:0]    s3_A, s3_T;
    okey_t         s3_last;
    move_t         s3_q;
    always_ff @(posedge clk) begin
        colB_r   <= mvT_r[s2_chk ? s2_q.t : s2_T[5:0]];
        s3_v     <= s2_v;
        s3_chk   <= s2_chk;
        s3_last  <= s2_last;
        s3_q     <= s2_q;
        s3_quiet <= s2_quiet;
        s3_promo <= s2_promo;
        s3_A     <= s2_A;
        s3_T     <= s2_T;
    end

    // ---------------- I2b: its first attacker; the answer
    logic [9:0] nB;
    always_comb nB = ffs384(by_attacker(colB_r, am_r));

    always_ff @(posedge clk) begin
        it_done <= s3_v;
        if (s3_chk) begin
            it_found <= colB_r[s3_q.f] && (!s3_quiet || vr_r[s3_q.t] == 3'd5) &&
                        ((am_r[0][s3_q.f] && is_last_rank(s3_q.t)) || s3_q.pr == 2'd0);
            it_key   <= '0;
        end else if (s3_promo) begin
            it_found <= 1'b1;
            it_key   <= '{vr: s3_last.vr, t: s3_last.t, ar: s3_last.ar, f: s3_last.f, pr: s3_last.pr + 2'd1};
        end else if (s3_A[9]) begin
            it_found <= 1'b1;
            it_key   <= '{vr: s3_last.vr, t: s3_last.t, ar: s3_A[8:6], f: s3_A[5:0], pr: 2'd0};
        end else if (s3_T[9]) begin
            it_found <= 1'b1;
            it_key   <= '{vr: s3_T[8:6], t: s3_T[5:0], ar: nB[8:6], f: nB[5:0], pr: 2'd0};
        end else begin
            it_found <= 1'b0;
            it_key   <= '0;
        end
    end
endmodule

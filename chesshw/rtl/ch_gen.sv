// Move generator: everything the search needs to know about the current position, recomputed
// from the board registers in three pipeline stages, plus the "next move" iterator.
//
//   stage 1   att_r: the attack matrix (ch_att), 64 x 64 bits
//   stage 2   mvT_r[t]: from-squares of the side to move's pseudo-legal moves to t (a column
//             of the move matrix); vr_r[t]: victim rank of square t; by_r: squares attacked
//             by each side; chk_r: each king attacked?; am_r[a]: squares holding a piece of
//             attacker rank a (pawn 0 .. king 5)
//   stage 3   tv_r: 6 x 64 bits, bit vr*64+t = some move goes to t and t's victim rank is vr
//
// After the board changes, stage 2 outputs are valid 2 clocks later, stage 3 outputs 3 clocks
// later (the search counts this with its "stab" counter).
//
// Iterator. The move order is the order of the key (victim rank, to, attacker rank, from,
// promotion). Given the last move's key, the next move is found without a list:
//   1. a promotion to a queen is followed by the same move promoting to N, R, B
//   2. else the next attacker of the same target: in the column mvT_r[last.t], the first
//      square after (last.ar, last.f) in (attacker rank, square) order
//   3. else the next target: in tv_r, the first bit after (last.vr, last.t); then its first
//      attacker
// Both searches are "find the first set bit at or after a bound" in a 384-bit vector
// (6 ranks x 64 squares), done with a tree of priority encoders.
// A request with first = 1 starts at victim rank start_vr; max_vr stops the walk (4 =
// captures only). A check request (chk = 1) answers whether move q is a pseudo-legal move
// here (and, with quiet = 1, a quiet one): used for the previous best move and the killers.
// Answers come 2 clocks after the request.
module ch_gen (
    input  logic          clk,
    input  ch_pkg::pos_t  p,
    // derived state
    output logic [63:0]   by_r [2],        // squares attacked by white, by black
    output logic [1:0]    chk_r,           // white king attacked, black king attacked
    output logic [2:0]    vr_r [64],
    // iterator
    input  logic          it_req,
    input  logic          it_chk,          // 1: check move it_q; 0: next move after it_last
    input  logic          it_first,        // start at victim rank it_start (ignore it_last)
    input  logic [2:0]    it_start,
    input  logic [2:0]    it_max,
    input  ch_pkg::okey_t it_last,
    input  ch_pkg::move_t it_q,
    input  logic          it_quiet,
    output logic          it_done,
    output logic          it_found,        // a next move exists (or: the checked move is valid)
    output ch_pkg::okey_t it_key
);
    import ch_pkg::*;

    // ---------------- stage 1
    logic [63:0] att [64];
    logic [63:0] att_r [64];
    ch_att u_att (.bd (p.bd), .att);
    always_ff @(posedge clk) att_r <= att;

    // ---------------- stage 2
    logic [63:0] own, enemy, occ, by_w, by_b, kw, kb, them, epm;
    logic [63:0] mv [64];
    logic [63:0] mvT_r [64];
    logic [63:0] am_r [6];
    always_comb begin
        for (int s = 0; s < 64; s++) begin
            logic [3:0] v;
            v = p.bd[4*s +: 4];
            occ[s]   = v[2:0] != 3'd0;
            own[s]   = occ[s] && v[3] == p.stm;
            enemy[s] = occ[s] && v[3] != p.stm;
            kw[s]    = v == {1'b0, T_K};
            kb[s]    = v == {1'b1, T_K};
        end
        by_w = '0;
        by_b = '0;
        for (int s = 0; s < 64; s++) begin
            if (occ[s] && !p.bd[4*s+3]) by_w = by_w | att_r[s];
            if (occ[s] &&  p.bd[4*s+3]) by_b = by_b | att_r[s];
        end
        them = p.stm ? by_w : by_b;
        epm  = p.ep_v ? (64'd1 << p.ep) : 64'd0;
        for (int f = 0; f < 64; f++) begin
            logic [3:0] v;
            v = p.bd[4*f +: 4];
            mv[f] = '0;
            if (own[f]) begin
                if (v[2:0] != T_P) begin
                    mv[f] = att_r[f] & ~own;
                end else begin
                    mv[f] = att_r[f] & (enemy | epm);
                    if (!p.stm) begin
                        if (f < 56 && !occ[f + 8]) begin
                            mv[f][f + 8] = 1'b1;
                            if (f / 8 == 1 && !occ[f + 16]) mv[f][f + 16] = 1'b1;
                        end
                    end else begin
                        if (f >= 8 && !occ[f - 8]) begin
                            mv[f][f - 8] = 1'b1;
                            if (f / 8 == 6 && !occ[f - 16]) mv[f][f - 16] = 1'b1;
                        end
                    end
                end
            end
        end
        // castling (the king's own square and the two it crosses must not be attacked)
        if (!p.stm) begin
            if (p.bd[4*4 +: 4] == {1'b0, T_K}) begin
                if (p.castle[0] && p.bd[4*7 +: 4] == {1'b0, T_R} && !occ[5] && !occ[6] && !them[4] && !them[5] && !them[6])
                    mv[4][6] = 1'b1;
                if (p.castle[1] && p.bd[4*0 +: 4] == {1'b0, T_R} && !occ[1] && !occ[2] && !occ[3] && !them[2] && !them[3] && !them[4])
                    mv[4][2] = 1'b1;
            end
        end else begin
            if (p.bd[4*60 +: 4] == {1'b1, T_K}) begin
                if (p.castle[2] && p.bd[4*63 +: 4] == {1'b1, T_R} && !occ[61] && !occ[62] && !them[60] && !them[61] && !them[62])
                    mv[60][62] = 1'b1;
                if (p.castle[3] && p.bd[4*56 +: 4] == {1'b1, T_R} && !occ[57] && !occ[58] && !occ[59] && !them[58] && !them[59] && !them[60])
                    mv[60][58] = 1'b1;
            end
        end
    end

    logic [63:0] mvT_c [64];
    logic [2:0]  vr_c [64];
    logic [63:0] am_c [6];
    always_comb begin
        for (int t = 0; t < 64; t++) begin
            for (int f = 0; f < 64; f++) mvT_c[t][f] = mv[f][t];
            vr_c[t] = occ[t] ? vrank(p.bd[4*t +: 4]) : (p.ep_v && p.ep == 6'(t)) ? 3'd4 : 3'd5;
        end
        for (int a = 0; a < 6; a++)
            for (int s = 0; s < 64; s++) am_c[a][s] = p.bd[4*s +: 3] == 3'(a + 1);
    end
    always_ff @(posedge clk) begin
        by_r[0] <= by_w;
        by_r[1] <= by_b;
        chk_r   <= {|(by_w & kb), |(by_b & kw)};
        mvT_r   <= mvT_c;
        vr_r    <= vr_c;
        am_r    <= am_c;
    end

    // ---------------- stage 3
    logic [383:0] tv_r, tv_c;
    always_comb
        for (int v = 0; v < 6; v++)
            for (int t = 0; t < 64; t++)
                tv_c[v*64 + t] = (|mvT_r[t]) && vr_r[t] == 3'(v);
    always_ff @(posedge clk) tv_r <= tv_c;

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
    function automatic logic [383:0] by_attacker(input logic [63:0] col, input logic [63:0] am [6]);
        logic [383:0] o;
        for (int a = 0; a < 6; a++) o[64*a +: 64] = col & am[a];
        return o;
    endfunction

    // ---------------- iterator stage I1
    logic [63:0]  colA;
    logic [383:0] tmask;
    logic [9:0]   nA, nT, lbA, lbT;
    always_comb begin
        colA  = mvT_r[it_last.t];
        lbA   = 10'(it_last.ar) * 10'd64 + 10'(it_last.f) + 10'd1;
        nA    = ffs384(by_attacker(colA, am_r) & from_bound(lbA));
        lbT   = it_first ? 10'(it_start) * 10'd64 : 10'(it_last.vr) * 10'd64 + 10'(it_last.t) + 10'd1;
        tmask = from_bound(lbT) & ~from_bound(10'(it_max) * 10'd64 + 10'd64);
        nT    = ffs384(tv_r & tmask);
    end

    logic          s1_v, s1_chk, s1_promo, s1_quiet;
    logic [9:0]    s1_A, s1_T;
    okey_t         s1_last;
    move_t         s1_q;
    always_ff @(posedge clk) begin
        s1_v     <= it_req;
        s1_chk   <= it_chk;
        s1_last  <= it_last;
        s1_q     <= it_q;
        s1_quiet <= it_quiet;
        s1_promo <= !it_first && it_last.ar == 3'd0 && is_last_rank(it_last.t) && it_last.pr != 2'd3;
        s1_A     <= it_first ? 10'd0 : nA;
        s1_T     <= nT;
    end

    // ---------------- iterator stage I2
    logic [63:0] colB;
    logic [9:0]  nB;
    logic [5:0]  tB;
    always_comb begin
        tB   = s1_chk ? s1_q.t : s1_T[5:0];
        colB = mvT_r[tB];
        nB   = ffs384(by_attacker(colB, am_r));
    end

    always_ff @(posedge clk) begin
        it_done <= s1_v;
        if (s1_chk) begin
            it_found <= colB[s1_q.f] && (!s1_quiet || vr_r[s1_q.t] == 3'd5) &&
                        ((am_r[0][s1_q.f] && is_last_rank(s1_q.t)) || s1_q.pr == 2'd0);
            it_key   <= '0;
        end else if (s1_promo) begin
            it_found <= 1'b1;
            it_key   <= '{vr: s1_last.vr, t: s1_last.t, ar: s1_last.ar, f: s1_last.f, pr: s1_last.pr + 2'd1};
        end else if (s1_A[9]) begin
            it_found <= 1'b1;
            it_key   <= '{vr: s1_last.vr, t: s1_last.t, ar: s1_A[8:6], f: s1_A[5:0], pr: 2'd0};
        end else if (s1_T[9]) begin
            it_found <= 1'b1;
            it_key   <= '{vr: s1_T[8:6], t: s1_T[5:0], ar: nB[8:6], f: nB[5:0], pr: 2'd0};
        end else begin
            it_found <= 1'b0;
            it_key   <= '0;
        end
    end
endmodule

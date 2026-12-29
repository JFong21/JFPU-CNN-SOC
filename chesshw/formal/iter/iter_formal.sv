// Formal harness for ch_iter, the "next move" iterator. For ANY move matrix, board pieces and
// last move (all chosen by the solver and held), the answer 4 clocks after a request is:
//   p_sound    a real move of the matrix (from-square in the target's column, attacker and
//              victim ranks as on the board, promotion index 0 unless a pawn reaches the last
//              rank), with a key after the last one (or at victim rank >= start on a first
//              request) and victim rank <= max
//   p_minimal  no move in that range has a smaller key: for any move w the solver picks that
//              is in the matrix and in range, a move is found and its key is <= w's
//   p_check    a check request answers exactly "q is a move here (and quiet, if asked)"
// p_sound + p_minimal: the iterator walks the moves in key order without skipping or
// repeating one, which is what makes the search's move order (and the perft counts) right.
// The solver's world is consistent: each square holds at most one piece rank, a move starts
// on a square holding a piece, tv is derived from the matrix and the victim ranks, and the
// last move (unless first) is itself a move of the matrix, inside the walk's victim range.
module iter_formal (
    input logic          clk,
    input logic [63:0]   mvT [64],
    input logic [2:0]    vr [64],
    input logic [63:0]   am [6],
    input logic          chk,
    input logic          first,
    input logic [2:0]    start,
    input logic [2:0]    maxv,
    input ch_pkg::okey_t last,
    input ch_pkg::move_t q,
    input logic          quiet,
    input ch_pkg::okey_t w
);
    import ch_pkg::*;
    logic [2:0] age = 3'd0;                 // clocks since the start (inputs held throughout)
    always @(posedge clk) if (age != 3'd7) age <= age + 3'd1;

    always @(posedge clk) if (age != 3'd0) begin
        assume (mvT == $past(mvT) && vr == $past(vr) && am == $past(am) && chk == $past(chk) &&
                first == $past(first) && start == $past(start) && maxv == $past(maxv) &&
                last == $past(last) && q == $past(q) && quiet == $past(quiet) && w == $past(w));
    end

    logic [383:0] tv;
    always_comb
        for (int v = 0; v < 6; v++)
            for (int t = 0; t < 64; t++)
                tv[v*64 + t] = (|mvT[t]) && vr[t] == 3'(v);

    // a move key is "in the matrix"
    function automatic logic is_move(input okey_t k);
        logic promo;
        promo = am[0][k.f] && is_last_rank(k.t);
        return mvT[k.t][k.f] && am[k.ar][k.f] && k.ar <= 3'd5 && vr[k.t] == k.vr && (promo || k.pr == 2'd0);
    endfunction
    function automatic logic in_range(input okey_t k);
        logic lo;
        lo = first ? k.vr >= start : k > last;
        return lo && k.vr <= maxv;
    endfunction

    always_comb begin
        for (int s = 0; s < 64; s++) begin
            assume ($onehot0({am[5][s], am[4][s], am[3][s], am[2][s], am[1][s], am[0][s]}));
            assume (vr[s] <= 3'd5);
        end
        for (int t = 0; t < 64; t++)
            assume ((mvT[t] & ~(am[0] | am[1] | am[2] | am[3] | am[4] | am[5])) == 64'd0);
        // the last move came from this walk: a move of the matrix, within the walk's range
        if (!first) assume (is_move(last) && last.vr <= maxv && last.vr >= start);
        assume (maxv <= 3'd5 && start <= 3'd5);
    end

    logic        done, found;
    okey_t       key;
    ch_iter dut (
        .clk, .mvT, .tv, .vr, .am, .it_req (1'b1), .it_chk (chk), .it_first (first), .it_start (start),
        .it_max (maxv), .it_last (last), .it_q (q), .it_quiet (quiet), .it_done (done), .it_found (found),
        .it_key (key));

    always_comb if (age >= 3'd4) begin
        if (!chk) begin
            p_sound:   assert (!found || (is_move(key) && in_range(key)));
            p_minimal: assert (!(is_move(w) && in_range(w)) || (found && key <= w));
        end else begin
            p_check:   assert (found == (mvT[q.t][q.f] && (!quiet || vr[q.t] == 3'd5) &&
                                         ((am[0][q.f] && is_last_rank(q.t)) || q.pr == 2'd0)));
        end
    end
endmodule

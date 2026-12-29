// The chess engine: alpha-beta search in hardware (ch_model.Search, exactly).
//
// No CPU and no program: one state machine walks the search tree with an explicit stack.
// The board lives in registers (pos); everything about it (attacks, moves, evaluation) is
// recomputed by logic in a few clocks after every change (ch_gen, ch_eval). Going down the
// tree is copy-make: the parent position is pushed on the board stack and the move is made
// in the registers in one clock; going back up pops it. Each ply's search state (window,
// best score, where the move iterator is) is a "frame", pushed on the frame stack.
//
// Per node: pick the next move (by phase: previous best at the root, captures, two killer
// moves, quiet moves), make it, wait 2 clocks for the attack matrix of the new position,
// drop it if it leaves the mover's king attacked, else count the node and go down.
// Depth 0 drops into quiescence search: stand pat on the evaluation, captures only.
// Every node but the root first checks for a draw (ch_model.Search.is_draw): halfmove clock
// at 100, a dead position (ch_dead), or a repetition of an earlier position. The candidates
// are 4, 6, ... plies back, no further than the halfmove clock: on the line from the root
// (the board stack) and then in the game before the root (gh_*: the game's history memory,
// read one clock after the address), two clocks per candidate.
//
// mode 0: search with iterative deepening, limits max_depth, node_lim, cyc_lim (0 = none;
//         active from iteration 2) and stop; an info pulse per finished iteration.
// mode 1: perft: count the leaf nodes at depth max_depth (a check of the move generator).
//         At depth 1 the legal moves are also written out in generator order (list_*).
module ch_engine (
    input  logic          clk,
    input  logic          rst_n,
    input  logic          start,
    input  logic          mode,
    input  ch_pkg::pos_t  root,
    input  logic [5:0]    max_depth,
    input  logic [31:0]   node_lim,
    input  logic [39:0]   cyc_lim,
    input  logic          stop,
    // the game before the root: gh_n positions, the latest at gh_wp - 1 (8-bit index wraps)
    input  logic [7:0]    gh_n,
    input  logic [7:0]    gh_wp,
    output logic          gh_re,
    output logic [7:0]    gh_ra,
    input  ch_pkg::pos_t  gh_q,            // the position at gh_ra, one clock after gh_re
    output logic          busy,
    output logic          done,
    output ch_pkg::move_t res_move,
    output logic          res_mv_v,        // 0: no legal move (mate or stalemate)
    output logic signed [15:0] res_score,
    output logic [5:0]    res_depth,
    output logic          res_chk,         // side to move at the root is in check
    output logic [31:0]   nodes,
    output logic [39:0]   cycles,
    output logic [39:0]   pcount,
    output logic          info_v,          // an iteration finished: res_* hold its result
    output logic          list_we,
    output logic [7:0]    list_idx,
    output ch_pkg::move_t list_mv
);
    import ch_pkg::*;
    localparam int MAXPLY = 64;
    localparam logic signed [15:0] INF  = 16'sd32000;
    localparam logic signed [15:0] MATE = 16'sd30000;
    localparam logic [2:0] PH_PV = 3'd0, PH_CAP = 3'd1, PH_K1 = 3'd2, PH_K2 = 3'd3,
                           PH_QUIET = 3'd4, PH_ALL = 3'd5, PH_END = 3'd6;

    typedef struct packed {
        logic signed [7:0]  depth;
        logic signed [15:0] alpha, beta, best;
        move_t              bm;
        okey_t              last;          // iterator position in this phase
        logic               first;         // iterator not started in this phase
        logic [2:0]         phase;
        logic               legal, chk, qs;
        logic               pvt, k1t, k2t; // previous best / killer 1 / killer 2 tried
        move_t              cur;           // the move being searched
        logic               curq;          // it is quiet
    } frame_t;

    typedef enum logic [3:0] {
        S_IDLE, S_ITER, S_ENTER, S_REP, S_SEL, S_WAITC, S_WAITI, S_MAKE, S_LEGAL, S_PUSH,
        S_NODEDONE, S_RET, S_UPD, S_ITDONE, S_ABORT, S_FIN
    } st_t;
    st_t st;

    pos_t   pos;
    logic [2:0] stab;                      // clocks since pos last changed (saturates at 7)
    frame_t fr;
    logic [5:0] ply;
    logic [5:0] d;
    logic       perft_m, armed, stop_q, it_have;
    move_t      pvm, it_best, cand;
    logic       pvv;
    logic signed [15:0] it_score, ret_v;
    logic [31:0] nlim;
    logic [39:0] clim;
    logic [5:0]  maxd;
    // draw check
    logic        rchk, rph, rsrc, dead_r;
    logic [7:0]  rd;                       // plies back of the candidate
    pos_t        rep_q;                    // the candidate from the board stack
    // the next candidate's checks and addresses are worked out a clock ahead, into registers
    // (S_ENTER for 4 plies back, then each compare clock for 2 more)
    logic        rd_ok, rsrc_n;
    logic [5:0]  rd_ba;                    // its board stack address (ply - rd)
    logic [7:0]  rd_ga;                    // its history address (gh_wp - (rd - ply))
    wire  [7:0]  rn   = st == S_ENTER ? 8'd4 : rd + 8'd2;
    wire  [7:0]  rn_g = rn - 8'(ply);      // ... this many plies before the root
    assign gh_re = st == S_REP && !rph;
    // a candidate 4 plies back exists (else no repetition is possible)
    // (registered: ply and pos have settled for a clock by the time S_ENTER reaches stab 5)
    logic        rep4;
    always_ff @(posedge clk) rep4 <= pos.hm >= 7'd4 && (ply >= 6'd4 || 8'd4 - 8'(ply) <= gh_n);
    assign gh_ra = rd_ga;

    // ---------------- position logic
    logic [63:0] by_r [2];
    logic [1:0]  chk_r;
    logic [2:0]  vr_r [64];
    logic signed [15:0] ev;
    logic        it_req, it_chk, it_first, it_quiet, it_done, it_found;
    logic [2:0]  it_start, it_max;
    okey_t       it_key;
    move_t       it_q;
    pos_t        made;

    ch_gen u_gen (
        .clk, .p (pos), .by_r, .chk_r, .vr_r, .it_req, .it_chk, .it_first, .it_start, .it_max,
        .it_last (fr.last), .it_q, .it_quiet, .it_done, .it_found, .it_key);
    ch_eval u_eval (.clk, .p (pos), .by_r, .ev);
    // fifty-move rule: a draw at once unless the side to move is in check (it might be mated:
    // FIDE 9.3, the mate stands); in check, the node is searched and scores 0 at the end if
    // it had a legal move. Never a quiescence node: the check extension keeps a checked node
    // in the main search, and quiescence moves are captures, which reset the clock.
    wire         fifty    = ply != 6'd0 && pos.hm >= 7'd100;
    wire         fifty_nc = pos.hm >= 7'd100 && !chk_r[pos.stm];
    ch_make u_make (.p (pos), .m (cand), .q (made));
    ch_dead u_dead (.clk, .bd (pos.bd), .dead (dead_r));     // valid 2 clocks after pos changes

    // ---------------- stacks (distributed RAM: written in one clock, read without a clock)
    pos_t   bstk [MAXPLY];
    frame_t fstk [MAXPLY];
    move_t  kst1 [MAXPLY], kst2 [MAXPLY];
    logic [MAXPLY-1:0] kv1, kv2;
    logic   bstk_we, fstk_we, kst_we, kill_upd;
    logic [5:0] fstk_ra;
    move_t  k1, k2;
    // the killer tables are written a clock after S_UPD decides (from registers, so the
    // write enables don't hang off the score compares); that ply's killers aren't read
    // again before then (S_UPD goes on to S_RET or S_SEL, and S_RET leaves the ply)
    logic       kw_q;
    logic [5:0] kw_a;
    move_t      kw_d;
    always_ff @(posedge clk) begin
        kw_q <= kst_we;
        kw_a <= ply;
        kw_d <= fr.cur;
        if (bstk_we) bstk[ply] <= pos;
        if (fstk_we) fstk[ply] <= fr;
        if (kw_q) begin
            kst1[kw_a] <= kw_d;
            kst2[kw_a] <= kst1[kw_a];
        end
    end
    assign k1 = kst1[ply];
    assign k2 = kst2[ply];
    assign fstk_ra = ply - 6'd1;
    // writes happen at the end of the state's clock, from the values of that clock
    assign bstk_we = st == S_MAKE;             // the parent position, at ply
    assign fstk_we = st == S_PUSH;             // the parent frame, at ply
    assign kst_we  = st == S_UPD && kill_upd;

    // ---------------- iterator requests (combinational from the state)
    always_comb begin
        it_req   = 1'b0;
        it_chk   = 1'b0;
        it_first = fr.first;
        it_start = fr.phase == PH_QUIET ? 3'd5 : 3'd0;
        it_max   = fr.phase == PH_CAP ? 3'd4 : 3'd5;
        it_quiet = fr.phase != PH_PV;
        it_q     = fr.phase == PH_PV ? pvm : fr.phase == PH_K1 ? k1 : k2;
        if (st == S_SEL && stab >= 3'd3) begin
            case (fr.phase)
                PH_PV:                    begin it_req = 1'b1; it_chk = 1'b1; end
                PH_K1:                    begin it_req = kv1[ply]; it_chk = 1'b1; end
                PH_K2:                    begin it_req = kv2[ply]; it_chk = 1'b1; end
                PH_CAP, PH_QUIET, PH_ALL: it_req = 1'b1;
                default: ;
            endcase
        end
    end

    wire   lim_hit = armed && ((nlim != 32'd0 && nodes >= nlim) || (clim != 40'd0 && cycles >= clim) || stop_q);
    move_t itm;
    assign itm = '{f: it_key.f, t: it_key.t, pr: it_key.pr};
    wire signed [15:0] s_child = -ret_v;
    // a quiet move caused a beta cutoff: it becomes killer 1 (unless it already is)
    assign kill_upd = !perft_m && s_child > fr.best && s_child > fr.alpha && s_child >= fr.beta &&
                      !fr.qs && fr.curq && !(kv1[ply] && k1 == fr.cur);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; busy <= 1'b0; done <= 1'b0; info_v <= 1'b0; list_we <= 1'b0;
            pos <= '0; stab <= '0; fr <= '0; ply <= '0; d <= '0; perft_m <= 1'b0; armed <= 1'b0;
            stop_q <= 1'b0; it_have <= 1'b0; pvm <= '0; pvv <= 1'b0; it_best <= '0; cand <= '0;
            it_score <= '0; ret_v <= '0; nlim <= '0; clim <= '0; maxd <= '0; kv1 <= '0; kv2 <= '0;
            rchk <= 1'b0; rph <= 1'b0; rsrc <= 1'b0; rd <= '0; rep_q <= '0;
            rd_ok <= 1'b0; rsrc_n <= 1'b0; rd_ba <= '0; rd_ga <= '0;
            res_move <= '0; res_mv_v <= 1'b0; res_score <= '0; res_depth <= '0; res_chk <= 1'b0;
            nodes <= '0; cycles <= '0; pcount <= '0; list_idx <= '0; list_mv <= '0;
        end else begin
            done    <= 1'b0;
            info_v  <= 1'b0;
            list_we <= 1'b0;
            if (stab != 3'd7) stab <= stab + 3'd1;
            if (st == S_ENTER || (st == S_REP && rph)) begin
                rd_ok  <= rn <= {1'b0, pos.hm} && (rn <= 8'(ply) || rn_g <= gh_n);
                rsrc_n <= rn <= 8'(ply);
                rd_ba  <= ply - rn[5:0];
                rd_ga  <= gh_wp - rn_g;
            end
            if (kw_q) begin                    // the killer update decided last clock
                kv1[kw_a] <= 1'b1;
                kv2[kw_a] <= kv1[kw_a];
            end
            if (busy) cycles <= cycles + 40'd1;
            if (stop) stop_q <= 1'b1;

            case (st)
            S_IDLE: if (start) begin
                pos <= root; stab <= '0; busy <= 1'b1; perft_m <= mode; stop_q <= 1'b0;
                nodes <= '0; cycles <= '0; pcount <= '0; kv1 <= '0; kv2 <= '0; pvv <= 1'b0;
                nlim <= node_lim; clim <= cyc_lim; maxd <= max_depth; d <= mode ? max_depth : 6'd1;
                res_mv_v <= 1'b0; res_score <= '0; res_depth <= '0;
                if (mode && max_depth == 6'd0) begin
                    pcount <= 40'd1;
                    st <= S_FIN;
                end else
                    st <= S_ITER;
            end

            S_ITER: begin
                ply <= '0;
                fr  <= '0;
                fr.depth <= 8'(d);
                fr.alpha <= -INF;
                fr.beta  <= INF;
                fr.best  <= -INF;
                fr.first <= 1'b1;
                armed    <= !perft_m && d > 6'd1;
                it_have  <= 1'b0;
                rchk     <= 1'b0;
                st       <= S_ENTER;
            end

            S_ENTER: if (stab >= 3'd5 && !perft_m && ply != 6'd0 && !rchk && (fifty_nc || dead_r || rep4)) begin
                // draw check first (once per node; no clock spent when there is nothing to check)
                if (fifty_nc || dead_r) begin
                    ret_v <= '0;
                    st    <= S_RET;
                end else begin
                    rd  <= 8'd4;
                    rph <= 1'b0;
                    st  <= S_REP;
                end
            end else if (stab >= 3'd5) begin
                if (ply == 6'd0) res_chk <= chk_r[pos.stm];
                fr.first <= 1'b1;
                if (perft_m) begin
                    fr.phase <= PH_ALL;
                    st <= S_SEL;
                end else if (ply >= 6'(MAXPLY - 1)) begin
                    ret_v <= ev;
                    st <= S_RET;
                end else begin
                    logic signed [7:0] dep;
                    logic c;
                    c   = chk_r[pos.stm];
                    dep = fr.depth + ((c && ply != 6'd0) ? 8'sd1 : 8'sd0);
                    if (dep <= 8'sd0) begin
                        if (ev >= fr.beta) begin
                            ret_v <= ev;
                            st <= S_RET;
                        end else begin
                            if (ev > fr.alpha) fr.alpha <= ev;
                            fr.best  <= ev;
                            fr.qs    <= 1'b1;
                            fr.phase <= PH_CAP;
                            st <= S_SEL;
                        end
                    end else begin
                        fr.depth <= dep;
                        fr.chk   <= c;
                        fr.best  <= -INF;
                        fr.phase <= (ply == 6'd0 && pvv) ? PH_PV : PH_CAP;
                        st <= S_SEL;
                    end
                end
            end

            S_REP: begin
                if (!rph) begin
                    if (!rd_ok) begin              // no more candidates: not a draw
                        rchk <= 1'b1;
                        st   <= S_ENTER;
                    end else begin
                        rep_q <= bstk[rd_ba];
                        rsrc  <= rsrc_n;
                        rph   <= 1'b1;
                    end
                end else begin
                    rph <= 1'b0;
                    rd  <= rd + 8'd2;
                    if (same_pos(rsrc ? rep_q : gh_q, pos)) begin
                        ret_v <= '0;
                        st    <= S_RET;
                    end
                end
            end

            S_SEL: if (stab >= 3'd3) begin
                case (fr.phase)
                    PH_PV, PH_CAP, PH_QUIET, PH_ALL: st <= fr.phase == PH_PV ? S_WAITC : S_WAITI;
                    PH_K1: if (kv1[ply]) st <= S_WAITC; else fr.phase <= PH_K2;
                    PH_K2: if (kv2[ply]) st <= S_WAITC; else begin fr.phase <= PH_QUIET; fr.first <= 1'b1; end
                    default: st <= S_NODEDONE;
                endcase
            end

            S_WAITC: if (it_done) begin
                st <= S_SEL;
                case (fr.phase)
                    PH_PV: begin
                        fr.phase <= PH_CAP;
                        fr.first <= 1'b1;
                        if (it_found) begin cand <= pvm; fr.pvt <= 1'b1; st <= S_MAKE; end
                    end
                    PH_K1: begin
                        fr.phase <= PH_K2;
                        if (it_found && !(fr.pvt && k1 == pvm)) begin cand <= k1; fr.k1t <= 1'b1; st <= S_MAKE; end
                    end
                    default: begin     // PH_K2
                        fr.phase <= PH_QUIET;
                        fr.first <= 1'b1;
                        if (it_found && !(fr.pvt && k2 == pvm) && !(fr.k1t && k2 == k1)) begin
                            cand <= k2; fr.k2t <= 1'b1; st <= S_MAKE;
                        end
                    end
                endcase
            end

            S_WAITI: if (it_done) begin
                if (!it_found) begin
                    fr.first <= 1'b1;
                    if (fr.phase == PH_CAP && !fr.qs) fr.phase <= PH_K1;
                    else                              fr.phase <= PH_END;
                    st <= S_SEL;
                end else begin
                    fr.last  <= it_key;
                    fr.first <= 1'b0;
                    if ((fr.phase != PH_ALL && fr.pvt && itm == pvm) ||
                        (fr.phase == PH_QUIET && ((fr.k1t && itm == k1) || (fr.k2t && itm == k2))))
                        st <= S_SEL;               // tried already
                    else begin
                        cand <= itm;
                        st <= S_MAKE;
                    end
                end
            end

            S_MAKE: begin
                pos     <= made;
                stab    <= '0;
                fr.cur  <= cand;
                fr.curq <= vr_r[cand.t] == 3'd5;
                st      <= S_LEGAL;
            end

            S_LEGAL: if (stab >= 3'd2) begin
                if (chk_r[!pos.stm]) begin     // the side that moved left its king attacked
                    pos  <= bstk[ply];
                    stab <= '0;
                    st   <= S_SEL;
                end else if (lim_hit) begin
                    st <= S_ABORT;
                end else begin
                    nodes    <= nodes + 32'd1;
                    fr.legal <= 1'b1;
                    if (perft_m && fr.depth == 8'sd1) begin
                        if (ply == 6'd0) begin
                            list_we  <= 1'b1;
                            list_idx <= pcount[7:0];
                            list_mv  <= fr.cur;
                        end
                        pcount <= pcount + 40'd1;
                        pos    <= bstk[ply];
                        stab   <= '0;
                        st     <= S_SEL;
                    end else
                        st <= S_PUSH;
                end
            end

            S_PUSH: begin                      // fstk[ply] <= fr happens this clock
                ply      <= ply + 6'd1;
                rchk     <= 1'b0;
                fr       <= '0;
                fr.depth <= fr.depth - 8'sd1;
                fr.alpha <= -fr.beta;
                fr.beta  <= -fr.alpha;
                fr.best  <= -INF;
                fr.first <= 1'b1;
                st       <= S_ENTER;
            end

            S_NODEDONE: begin
                if (fr.legal && fifty)  ret_v <= '0;     // in check but not mate: fifty-move draw
                else if (fr.qs || fr.legal) ret_v <= fr.best;
                else                   ret_v <= fr.chk ? -(MATE - 16'(ply)) : 16'sd0;
                st <= S_RET;
            end

            S_RET: if (ply == 6'd0) begin
                st <= S_ITDONE;
            end else begin
                fr   <= fstk[fstk_ra];
                pos  <= bstk[fstk_ra];
                ply  <= ply - 6'd1;
                stab <= '0;
                st   <= S_UPD;
            end

            S_UPD: begin
                st <= S_SEL;
                if (!perft_m) begin
                    if (ply == 6'd0 && s_child > fr.best) begin
                        it_have  <= 1'b1;
                        it_best  <= fr.cur;
                        it_score <= s_child;
                    end
                    if (s_child > fr.best) begin
                        fr.best <= s_child;
                        fr.bm   <= fr.cur;
                        if (s_child > fr.alpha) begin
                            fr.alpha <= s_child;
                            if (s_child >= fr.beta) begin
                                ret_v <= fifty ? 16'sd0 : s_child;
                                st    <= S_RET;
                            end
                        end
                    end
                end
            end

            S_ITDONE: begin
                if (perft_m) begin
                    st <= S_FIN;
                end else begin
                    res_depth <= d;
                    res_score <= ret_v;
                    res_move  <= fr.bm;
                    res_mv_v  <= fr.legal;
                    info_v    <= 1'b1;
                    pvm       <= fr.bm;
                    pvv       <= fr.legal;
                    if (!fr.legal || d == maxd || d == 6'd48 || ret_v >= MATE - 16'sd64 || ret_v <= -(MATE - 16'sd64))
                        st <= S_FIN;
                    else begin
                        d  <= d + 6'd1;
                        st <= S_ITER;
                    end
                end
            end

            S_ABORT: begin
                if (it_have) begin
                    res_move  <= it_best;
                    res_score <= it_score;
                    res_mv_v  <= 1'b1;
                end
                pos  <= root;
                stab <= '0;
                st   <= S_FIN;
            end

            S_FIN: begin
                busy <= 1'b0;
                done <= 1'b1;
                st   <= S_IDLE;
            end

            default: st <= S_IDLE;
            endcase
        end
    end
endmodule

// The search engine: takes a query from dn_cmd, runs the array over the reference (each strand
// asked for), picks the best hit, runs the window pass and the traceback, writes the alignment
// into the screen's text memory and hands the result to dn_tx. dna/model/dn_model.py search() is
// the specification; the comments name its steps.
//
//   COPY    the query's bases from dn_cmd's buffer into aq (dn_cmd can take the next one)
//   LOAD    NPE clocks: the strand's bases into the array (the reverse strand reads aq backwards and
//           complements), and into sq (the bases of the strand, row order) for the traceback
//   SCAN    the reference columns fs .. fe-1, one a clock (the read is pipelined RL clocks), and
//           the tracker on the column bests coming out of the last PE; done after the last column
//   (both strands: LOAD + SCAN twice, then the winner)
//   WLOAD + WSCAN  the window pass: the winner strand again over j0 .. j1, every clock's
//           direction bits into dmem, the window's bases into wref
//   TRACE   dn_trace: the alignment's runs into the run buffer (backwards)
//   REND    dn_render: the alignment's first 2 x 76 columns into the text memory
//   REPLY   result valid until dn_tx has sent it (it reads the run buffer)
//   COV     the coverage bin of a good hit + 1
module dn_engine #(
    parameter int REF_AW = 20,                  // reference capacity 2^REF_AW bases
    parameter int RL     = 3                    // reference memory read latency
)(
    input  logic                 clk,
    input  logic                 rst_n,
    // the pending query (dn_cmd)
    input  logic                 q_pend,
    output logic                 q_take,
    output logic [6:0]           q_ra,
    input  logic [2:0]           q_rd,
    input  logic [7:0]           q_m,
    input  dn_pkg::score_t       q_sc,
    input  logic [3:0]           q_ma,
    input  logic [2:0]           q_flags,
    input  logic [15:0]          q_id,
    input  logic [31:0]          q_rs,
    input  logic [31:0]          q_rlen,
    input  logic [31:0]          q_ip,
    input  logic [15:0]          q_port,
    input  logic [REF_AW:0]      reflen,
    // the reference memory
    output logic [REF_AW-3:0]    rf_ra,
    input  logic [7:0]           rf_rd,
    // the result (to dn_tx)
    output logic                 res_v,
    input  logic                 res_done,
    output logic [4:0]           res_flags,     // {aligned, trunc, clipped, rev, found}
    output logic [15:0]          res_id,
    output logic [dn_pkg::SB-1:0] res_s1,
    output logic [dn_pkg::SB-1:0] res_s2,
    output logic [31:0]          res_rs,
    output logic [31:0]          res_re,
    output logic [6:0]           res_qs,
    output logic [6:0]           res_qe,
    output logic [31:0]          res_clk,
    output logic [9:0]           res_n,         // runs sent
    output logic [9:0]           res_nall,      // runs in the buffer
    output logic [31:0]          res_ip,
    output logic [15:0]          res_port,
    input  logic [9:0]           tx_ra,         // the run buffer, read by dn_tx while res_v
    output logic [15:0]          op_rd,
    // the screen
    output logic                 txt_we,
    output logic [9:0]           txt_wa,
    output logic [7:0]           txt_wd,
    input  logic                 cov_clr,       // clear the coverage (a new reference length)
    output logic [8:0]           cv_a,
    output logic                 cv_we,
    output logic [15:0]          cv_wd,
    input  logic [15:0]          cv_rd,         // a clock after cv_a
    output logic [8:0]           last_bin,
    output logic                 last_bin_v,
    output logic [4:0]           cov_sh,        // bin = position >> cov_sh (for the plot's axis)
    // counters
    output logic [31:0]          n_query,
    output logic [31:0]          n_good,
    output logic [31:0]          n_clip,
    output logic [47:0]          n_cells,
    output logic [31:0]          n_busy,
    output logic                 busy
);
    import dn_pkg::*;

    typedef enum logic [3:0] {S_IDLE, S_CLR, S_COPY, S_LOAD, S_SCAN, S_PICK, S_TRACE, S_REND, S_REPLY,
                              S_COV1, S_COV2, S_COV3} st_t;
    st_t st;

    // ---- the active query ------------------------------------------------------------------------
    logic [2:0]    aq [NPE];
    logic [2:0]    sq [NPE];
    logic [7:0]    m;
    score_t        sc;
    logic [3:0]    ma;
    logic          do_f, do_r, no_al;
    logic [REF_AW:0] rs, re;
    logic [31:0]     rlen_r;               // the region length, for re (worked out a clock later)
    logic          strand, wpass;           // the pass: reverse strand, window pass
    logic [7:0]    k;                       // COPY / LOAD counter

    // LOAD: the base of row k on this strand (k past the query's end: N, disabled)
    logic [6:0]  ai;
    logic [2:0]  ab, bq;
    logic        kin;
    assign kin = {1'b0, k[6:0]} < m && !k[7];
    assign ai  = strand ? 7'(m - 8'd1 - k) : k[6:0];
    assign ab  = aq[ai];
    assign bq  = !kin ? 3'd4 : (strand && !ab[2]) ? {1'b0, ~ab[1:0]} : ab;

    // ---- the reference feed: columns fj .. fj + fn - 1, one a clock ------------------------------------
    logic [REF_AW:0] fj, fs, fe;
    logic          feeding;
    logic [RL-1:0] pv, pf;
    logic [1:0]    psel [RL];
    logic [9:0]    pjr [RL];
    logic [9:0]    jrel;
    assign rf_ra = fj[REF_AW-1:2];
    assign jrel  = 10'(fj - fs);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin pv <= '0; pf <= '0; end
        else begin
            pv <= {pv[RL-2:0], feeding};
            pf <= {pf[RL-2:0], feeding && fj == fs};
        end
    end
    always_ff @(posedge clk) begin
        psel[0] <= fj[1:0];
        pjr[0]  <= jrel;
        for (int s = 1; s < RL; s++) begin psel[s] <= psel[s-1]; pjr[s] <= pjr[s-1]; end
    end
    // to the array: registered
    logic       a_v, a_first;
    logic [1:0] a_r;
    logic [1:0] base;
    assign base = rf_rd[3'd6 - {psel[RL-1], 1'b0} +: 2];
    logic [1:0] wref [1024];
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) a_v <= 1'b0;
        else        a_v <= pv[RL-1];
    always_ff @(posedge clk) begin
        a_first <= pf[RL-1];
        a_r     <= base;
        if (pv[RL-1] && wpass) wref[pjr[RL-1]] <= base;
    end

    // ---- the array ----------------------------------------------------------------------------------
    logic                ld;
    logic                o_v, p0_v, p0_first;
    logic [SB-1:0]       o_m;
    logic [IW-1:0]       o_i;
    logic [4*NPE-1:0]    dir;
    dn_array u_arr (
        .clk, .rst_n, .ld, .ld_q (bq), .ld_en (kin), .sc,
        .v (a_v), .first (a_first), .r (a_r),
        .o_v, .o_m, .o_i, .p0_v, .p0_first, .dir
    );

    // ---- the direction memory: written every clock of the window pass ----------------------------------
    logic [4*NPE-1:0] dmem [DIRD];
    logic [DAW:0]     dt;                  // the next address (DIRD: stop)
    logic             dwe, dfirst;
    logic [DAW-1:0]   dwa, dra;
    logic [4*NPE-1:0] drd;
    assign dfirst = wpass && st == S_SCAN && p0_v && p0_first;
    assign dwe    = dfirst || (wpass && st == S_SCAN && dt != (DAW+1)'(DIRD) && dt != '0);
    assign dwa    = dfirst ? '0 : dt[DAW-1:0];
    always_ff @(posedge clk) begin
        if (dwe) dmem[dwa] <= dir;
        drd <= dmem[dra];
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                     dt <= '0;
        else if (dfirst)                dt <= (DAW+1)'(1);
        else if (st != S_SCAN)          dt <= '0;
        else if (dwe)                   dt <= dt + 1'b1;

    // ---- the tracker (search pass) and the window's last column -----------------------------------------
    logic [SB-1:0]   t_s1, t_s2;
    logic [IW-1:0]   t_i1;
    logic [REF_AW:0] t_j1, t_jm;        // t_jm = t_j1 + m (the "far" test)
    logic [REF_AW:0] ocnt;                  // columns out of the array this pass
    logic [SB-1:0]   f_s1, f_s2;            // the forward strand's result
    logic [IW-1:0]   f_i1;
    logic [REF_AW:0] f_j1;
    logic            have_f;
    logic [SB-1:0]   lb;                    // the window pass's last column best

    // ---- the traceback and the renderer ------------------------------------------------------------------
    logic            tr_go, tr_done, rd_go, rd_done;
    logic [9:0]      tr_nr;
    logic [7:0]      tr_is;
    logic [10:0]     tr_js;
    logic [6:0]      tr_i, rn_i;
    logic [9:0]      tr_j, rn_j;
    logic            op_we;
    logic [9:0]      op_wa, rn_ra;
    logic [15:0]     op_wd;
    logic [15:0]     opbuf [1024];
    logic [9:0]      op_ra;
    always_ff @(posedge clk) begin
        if (op_we) opbuf[op_wa] <= op_wd;
        op_rd <= opbuf[op_ra];
    end
    assign op_ra = (st == S_REPLY) ? tx_ra : rn_ra;
    dn_trace u_tr (
        .clk, .rst_n, .go (tr_go), .i1 (res_qe), .jn (10'(res_re - 32'(fs))), .done (tr_done),
        .dra, .drd, .q_i (tr_i), .q_b (sq[tr_i]), .r_j (tr_j), .r_b (wref[tr_j]),
        .op_we, .op_wa, .op_wd, .nruns (tr_nr), .i_s (tr_is), .j_s (tr_js)
    );
    dn_render u_rd (
        .clk, .rst_n, .go (rd_go), .aligned (res_flags[4]), .nruns (tr_nr), .i_s (7'(tr_is)), .j_s (10'(tr_js)),
        .op_ra (rn_ra), .op_rd, .q_i (rn_i), .q_b (sq[rn_i]), .r_j (rn_j), .r_b (wref[rn_j]),
        .txt_we, .txt_wa, .txt_wd, .done (rd_done)
    );

    // ---- coverage bin: j >> sh, sh so the reference fits 512 bins ------------------------------------------
    logic [4:0] sh;
    always_comb begin
        automatic logic [REF_AW:0] l1 = reflen - 1'b1;
        automatic int bl = 0;
        for (int b = 0; b <= REF_AW; b++) if (l1[b]) bl = b + 1;
        sh = (reflen <= (REF_AW+1)'(512)) ? 5'd0 : 5'(bl - 9);
    end
    assign cov_sh = sh;
    logic [8:0] bin;
    assign bin = 9'(res_re >> sh);
    logic       good;
    assign good = res_flags[0] && {res_s1, 1'b0} >= (SB+1)'(m * ma);
    logic       cov_pend;

    // ---- the FSM ---------------------------------------------------------------------------------------
    logic [31:0] clocks;
    logic [9:0]  cc;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; q_take <= 1'b0; q_ra <= '0; k <= '0; m <= 8'd1; sc <= '0; ma <= '0;
            do_f <= 1'b0; do_r <= 1'b0; no_al <= 1'b0; rs <= '0; re <= '0; rlen_r <= '0; strand <= 1'b0; wpass <= 1'b0;
            fj <= '0; fs <= '0; fe <= '0; feeding <= 1'b0; ld <= 1'b0;
            t_s1 <= '0; t_s2 <= '0; t_i1 <= '0; t_j1 <= '0; t_jm <= '0; ocnt <= '0;
            f_s1 <= '0; f_s2 <= '0; f_i1 <= '0; f_j1 <= '0; have_f <= 1'b0; lb <= '0;
            tr_go <= 1'b0; rd_go <= 1'b0; res_v <= 1'b0; res_flags <= '0; res_id <= '0; res_s1 <= '0;
            res_s2 <= '0; res_rs <= '0; res_re <= '0; res_qs <= '0; res_qe <= '0; res_clk <= '0;
            res_n <= '0; res_nall <= '0; res_ip <= '0; res_port <= '0;
            cv_a <= '0; cv_we <= 1'b0; cv_wd <= '0; last_bin <= '0; last_bin_v <= 1'b0; cov_pend <= 1'b0;
            n_query <= '0; n_good <= '0; n_clip <= '0; n_cells <= '0; n_busy <= '0; clocks <= '0; cc <= '0;
        end else begin
            q_take <= 1'b0; tr_go <= 1'b0; rd_go <= 1'b0; cv_we <= 1'b0;
            if (cov_clr) cov_pend <= 1'b1;
            if (st != S_IDLE) begin n_busy <= n_busy + 1'b1; clocks <= clocks + 1'b1; end
            case (st)
                S_IDLE: begin
                    clocks <= '0;
                    if (cov_pend) begin
                        st <= S_CLR; cc <= '0; cov_pend <= 1'b0; last_bin_v <= 1'b0;
                    end else if (q_pend) begin
                        st <= S_COPY; k <= '0; q_ra <= '0; clocks <= 32'd1;
                        m <= q_m; sc <= q_sc; ma <= q_ma; no_al <= q_flags[2];
                        do_f <= q_flags[0] || !q_flags[1]; do_r <= q_flags[1];
                        res_id <= q_id; res_ip <= q_ip; res_port <= q_port;
                        // the region: rs = min(start, length) here, re = min(length, rs + region
                        // length) (0 = to the end) on the first copy clock, from the registered rs
                        // (reflen can't change while a query runs: dn_cmd holds W/L)
                        rs <= (33'(q_rs) > 33'(reflen)) ? reflen : (REF_AW+1)'(q_rs);
                        rlen_r <= q_rlen;
                    end
                end
                S_CLR: begin                     // coverage bins to 0, one a clock
                    cv_a <= cc[8:0]; cv_we <= 1'b1; cv_wd <= '0; cc <= cc + 1'b1;
                    if (cc == 10'd511) st <= S_IDLE;
                end
                S_COPY: begin                    // aq[k] = the pending query's base k (async read)
                    aq[k[6:0]] <= q_rd;
                    if (k == '0) begin
                        automatic logic [33:0] e0 = 34'(rs) + 34'(rlen_r);
                        re <= (rlen_r == '0 || e0 > 34'(reflen)) ? reflen : (REF_AW+1)'(e0);
                    end
                    q_ra <= q_ra + 1'b1; k <= k + 1'b1;
                    if (k + 1'b1 == m) begin
                        q_take <= 1'b1; n_query <= n_query + 1'b1; have_f <= 1'b0;
                        strand <= !do_f; wpass <= 1'b0;
                        st <= S_LOAD; k <= 8'(NPE - 1); ld <= 1'b1;
                    end
                end
                S_LOAD: begin                    // ld is high: row k's base goes in this clock
                    sq[k[6:0]] <= bq;
                    k <= k - 1'b1;
                    if (k == 8'd0) begin
                        ld <= 1'b0; st <= S_SCAN;
                        t_s1 <= '0; t_s2 <= '0; t_i1 <= '0; t_j1 <= '0; t_jm <= (REF_AW+1)'(m); ocnt <= '0;
                        if (wpass) begin
                            // j0 = max(rs, j1 - WIN + 1); the tracker restarts (only lb is used)
                            fs <= (res_re >= 32'(rs) + 32'(WIN - 1)) ? (REF_AW+1)'(res_re - 32'(WIN - 1)) : rs;
                            fj <= (res_re >= 32'(rs) + 32'(WIN - 1)) ? (REF_AW+1)'(res_re - 32'(WIN - 1)) : rs;
                            fe <= (REF_AW+1)'(res_re + 1);
                            feeding <= 1'b1;
                        end else begin
                            fs <= rs; fj <= rs; fe <= re; feeding <= re != rs;
                        end
                    end
                end
                S_SCAN: begin
                    if (feeding) begin
                        fj <= fj + 1'b1;
                        if (fj + 1'b1 == fe) feeding <= 1'b0;
                    end
                    if (o_v) begin
                        ocnt <= ocnt + 1'b1;
                        if (!wpass) n_cells <= n_cells + 48'(m);
                        lb <= o_m;
                        begin
                            automatic logic [REF_AW:0] j = fs + ocnt;
                            automatic logic far = j > t_jm;
                            if (o_m > t_s1) begin
                                if (far) t_s2 <= t_s1;
                                t_s1 <= o_m; t_i1 <= o_i; t_j1 <= j; t_jm <= j + (REF_AW+1)'(m);
                            end else if (far && o_m > t_s2) t_s2 <= o_m;
                        end
                    end
                    if ((o_v && ocnt + 1'b1 == fe - fs) || fe == fs) begin
                        st <= S_PICK;
                    end
                end
                S_PICK: begin
                    // after the window pass: clipped when the last column's best isn't s1
                    if (wpass) begin
                        res_flags[2] <= lb != res_s1;
                        if (lb != res_s1) n_clip <= n_clip + 1'b1;
                        st <= S_TRACE; tr_go <= 1'b1;
                    end else if (!strand && do_r) begin
                        // the forward pass is done; now the reverse strand
                        f_s1 <= t_s1; f_s2 <= t_s2; f_i1 <= t_i1; f_j1 <= t_j1; have_f <= 1'b1;
                        strand <= 1'b1; st <= S_LOAD; k <= 8'(NPE - 1); ld <= 1'b1;
                    end else begin
                        // the winner (this pass, or the forward pass when the reverse one isn't
                        // strictly better); s2 = max(the winner's s2, the other strand's s1)
                        automatic logic wr = have_f ? t_s1 > f_s1 : strand;
                        automatic logic tk = !have_f || wr;          // this pass wins
                        automatic logic [SB-1:0] s1 = tk ? t_s1 : f_s1;
                        automatic logic [SB-1:0] s2w = tk ? t_s2 : f_s2;
                        automatic logic [SB-1:0] s1l = !have_f ? '0 : (tk ? f_s1 : t_s1);
                        res_s1 <= s1;
                        res_s2 <= (s1l > s2w) ? s1l : s2w;
                        res_qe <= tk ? t_i1 : f_i1;
                        res_re <= 32'(tk ? t_j1 : f_j1);
                        res_qs <= '0; res_rs <= '0;
                        res_flags <= {1'b0, 1'b0, 1'b0, wr, s1 != '0};
                        strand <= wr;
                        if (s1 != '0 && !no_al) begin
                            wpass <= 1'b1; st <= S_LOAD; k <= 8'(NPE - 1); ld <= 1'b1;
                        end else begin
                            st <= S_REND; rd_go <= 1'b1;
                        end
                    end
                end
                S_TRACE: if (tr_done) begin
                    res_flags[4] <= 1'b1;
                    res_flags[3] <= tr_nr > 10'(RMAX);
                    res_qs <= 7'(tr_is);
                    res_rs <= 32'(fs) + 32'(tr_js);
                    res_nall <= tr_nr;
                    res_n <= (tr_nr > 10'(RMAX)) ? 10'(RMAX) : tr_nr;
                    st <= S_REND; rd_go <= 1'b1;
                end
                S_REND: if (rd_done) begin
                    st <= S_REPLY; res_v <= 1'b1; res_clk <= clocks;
                    if (!res_flags[4]) begin res_n <= '0; res_nall <= '0; end
                end
                S_REPLY: if (res_done) begin
                    res_v <= 1'b0;
                    if (good) begin
                        st <= S_COV1; cv_a <= bin; n_good <= n_good + 1'b1;
                        last_bin <= bin; last_bin_v <= 1'b1;
                    end else st <= S_IDLE;
                end
                S_COV1: st <= S_COV2;            // cv_rd: a clock after cv_a
                S_COV2: begin
                    cv_we <= 1'b1;
                    if (res_flags[1]) cv_wd <= {cv_rd[15:8] == 8'hFF ? 8'hFF : cv_rd[15:8] + 1'b1, cv_rd[7:0]};
                    else              cv_wd <= {cv_rd[15:8], cv_rd[7:0] == 8'hFF ? 8'hFF : cv_rd[7:0] + 1'b1};
                    st <= S_COV3;
                end
                default: st <= S_IDLE;
            endcase
        end
    end
    assign busy = st != S_IDLE;
endmodule

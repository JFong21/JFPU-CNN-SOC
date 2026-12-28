// Formal harness for accel_engine: the sequencer keeps the contracts its datapath needs.
//
// The solver plays the CSR block and the memories: start, abort, every config field and
// all read data are free inputs. pe_array and requant are replaced by empty stubs
// (stubs.sv), because this proof is about control.
//
// Assumed (what accel_top guarantees, proved in ../accel_top):
//   - START only arrives while the engine is idle
//   - the config does not change from the START cycle until the run ends
//
// Proved:
//   p_load_drained  pe_array's one requirement: in the ARRAY_LAT-2 cycles before every
//                   LOAD the array was fed nothing but zeros, so no product from an
//                   earlier tile (or an aborted run) lands on top of the new bias
//   p_drain_settled when DRAIN reads kernel f's accumulators, the last 8+f feeds were
//                   zero, so every PE in that column holds its finished dot product
//   p_wr_busy       the output buffer and SCORE are only written while BUSY; once BUSY
//                   drops (DONE or SOFT_RST) the bus owns the buffers and nothing from
//                   the engine is still on its way to them
//   p_rd_busy       the engine reads its buffers only while BUSY (BIG: or the cycle
//                   after, as it registers the request; a read changes nothing)
//   p_raw_nowrite   a raw (SCORE) run never writes the activation buffers
//   p_done          DONE is a single-cycle pulse, at the moment BUSY drops
//   p_err           ERR comes only with DONE, from a rejected config, before any feed
// WCACHE = 1 (the DDR2 build; wgnt and wgnt_addr are free inputs, the weight ring's grant):
//   p_feed_taken    no weight read in a column tile before the engine took that tile's grant
//   p_wt_block      every weight read is inside the tile's block: ring address gnt_addr + k,
//                   k < K, for the grant the engine took for this tile
//   p_take          the engine takes a grant only at the end of BIAS
//   p_wreq_stable   while it asks, the block it asks for doesn't change, and it is the column
//   p_wreq_tile     tile's own: W_BASE + nt*K, K words
//
// ZSKIP = 1 (zero skipping, MODE[5] = cfg_zs a free input frozen with the config; bounded
// check from reset only, bmc_big_zs / cover_big_zs, on BIG with COLS = 8). The FEED loop is a row reader, a FIFO and a feeder,
// so the PIPE helpers that count k don't apply; the PIPE contracts above all still must hold
// (p_first_gap as "FIRSTs at least P_MIN apart"), and:
//   p_zs_k      every weight read is inside the column tile's block (k < K)
//   p_zs_fifo   the FIFO never overflows: its entries plus the slots in flight stay <= ZD
//   p_zs_nt     the feeder only feeds a slot of the column tile whose bias is loaded
//   p_zs_idle   once a run ends, the reader is stopped and the FIFO and its pipeline empty
//
// The h_* asserts are helpers: true facts that k-induction needs spelled out, because it
// starts from any state that satisfied the properties for a few cycles, reachable or not.
module accel_engine_formal #(
    parameter bit BIG  = 0,
    parameter int COLS = 8,
    parameter bit PIPE = BIG,
    parameter bit WCACHE = 0,
    parameter bit ZSKIP = 0
)(
    input logic clk,
    input logic rst_n,
    input logic start_in,
    input logic abort,
    input logic [7:0] cfg_h_in, cfg_w_in,
    input logic [8:0] cfg_c_in,
    input logic [3:0] cfg_kh_in, cfg_kw_in,
    input logic [7:0] cfg_cout_in,
    input logic cfg_in_buf_in, cfg_out_buf_in, cfg_raw_in, cfg_s2_in, cfg_pad_in, cfg_zs_in,
    input logic [15:0] cfg_wb_in,
    input logic [9:0]  cfg_bb_in,
    input logic [255:0] act_rd_data_in,
    input logic [127:0] wt_rd_data_in,
    input logic [31:0]  bias_rd_data,
    input logic         wgnt_in,
    input logic [10:0]  wgnt_addr_in
);
    localparam int WDEPTH = 2048;
    localparam int WB_DEPTH  = (BIG ? 32768 : 1024) * 8 / COLS;
    localparam int ACT_AW    = BIG ? 16 : 13;
    localparam int WB_AW     = $clog2(WB_DEPTH);
    localparam int RD_AW     = WCACHE ? $clog2(WDEPTH) : WB_AW;
    localparam int B_AW      = BIG ? 9 : 6;
    localparam int BANKS     = BIG ? 16 : 8;
    localparam int ARRAY_LAT = (8 - 1) + (COLS - 1) + 2;
    localparam int RD_LAT    = BIG ? 4 : 2;
    localparam int WAIT_CYC  = RD_LAT + ARRAY_LAT - 1;
    localparam int QUIET_MIN = (WAIT_CYC > COLS + 1) ? WAIT_CYC - COLS - 1 : 0;   // as in the RTL
    // accel_engine's state_t, in declaration order (read_slang can't reach S_WAIT)
    localparam logic [3:0] S_IDLE = 0, S_CHECK = 4, S_BIAS = 5, S_LOAD = 6,
                           S_FEED = 7, S_WAIT = 8, S_DRAIN = 9, S_FLUSH = 10, S_PAD = 11, S_PUSH = 12;
    localparam int N         = 8;
    localparam int P_MIN     = (COLS > RD_LAT + N - 1) ? COLS : RD_LAT + N - 1;   // as in the RTL
    localparam int DL        = RD_LAT + N;
    localparam int RQ_LAT    = 4 + (BIG ? 1 : 0);                             // as in the RTL

    // reset: low in cycle 0, then whatever the solver likes
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume(!rst_n);

    logic busy, done, err;
    // accel_top: START is ignored while BUSY, never comes with SOFT_RST (one CTRL write
    // with both bits is a SOFT_RST only), and so can't come in the cycle right after one
    // either (the engine was still BUSY when that START was written)
    logic start, abort_q;
    always @(posedge clk) abort_q <= abort;
    assign start = start_in && !busy && !abort && !abort_q;

    // ---- config: free while idle, frozen from START until the run ends ---------------
    logic [7:0] cfg_h, cfg_w, cfg_cout;
    logic [8:0] cfg_c;
    logic [3:0] cfg_kh, cfg_kw;
    logic cfg_in_buf, cfg_out_buf, cfg_raw, cfg_s2, cfg_pad, cfg_zs;
    logic [WB_AW-1:0] cfg_w_base;
    logic [B_AW-1:0]  cfg_b_base;
    logic frozen_q;
    always @(posedge clk) frozen_q <= start || busy;
    localparam int CFG_W = 47 + WB_AW + B_AW;   // every field below, packed
    logic [CFG_W-1:0] cfg_now, cfg_q;
    assign cfg_now = {cfg_h_in, cfg_w_in, cfg_c_in, cfg_kh_in, cfg_kw_in, cfg_cout_in,
                      cfg_in_buf_in, cfg_out_buf_in, cfg_raw_in, cfg_s2_in && BIG, cfg_pad_in && BIG, cfg_zs_in && ZSKIP,
                      WB_AW'(cfg_wb_in), B_AW'(cfg_bb_in)} ;
    always @(posedge clk) cfg_q <= cfg_now;
    always @(*) if (frozen_q && (start || busy)) assume(cfg_now == cfg_q);
`ifdef ZS_SMALL_CFG
    // bmc_big_zs / cover_big_zs: small layers, so the solver reaches whole tiles and runs (two
    // output tiles per row, two column tiles, every kernel shape up to 3x3, stride, padding and
    // MODE[5] still free)
    always @(*) assume(cfg_h_in <= 8'd3 && cfg_w_in <= 8'd12 && cfg_c_in <= 9'd2 &&
                       cfg_kh_in <= 4'd3 && cfg_kw_in <= 4'd3 && cfg_cout_in <= 8'd16);
`endif
    assign {cfg_h, cfg_w, cfg_c, cfg_kh, cfg_kw, cfg_cout,
            cfg_in_buf, cfg_out_buf, cfg_raw, cfg_s2, cfg_pad, cfg_zs, cfg_w_base, cfg_b_base} = cfg_now;

    logic act_rd_en, act_wr_en, wt_rd_en, bias_rd_en, score_we;
    logic [ACT_AW-1:0] act_rd_addr, act_wr_addr;
    logic [7:0] act_wr_mask;
    logic [63:0] act_wr_data;
    logic [RD_AW-1:0] wt_rd_addr;
    logic wreq, wtake, wwait;
    logic [WB_AW-1:0] wreq_base;
    logic [16:0] wreq_len;
    logic [B_AW-1:0] bias_rd_addr;
    logic [3:0] score_idx;
    logic [31:0] score_data;

    accel_engine #(.BIG(BIG), .COLS(COLS), .PIPE(PIPE), .WCACHE(WCACHE), .WDEPTH(WDEPTH), .ZSKIP(ZSKIP)) dut (
        .clk(clk), .rst_n(rst_n), .start(start), .abort(abort),
        .busy(busy), .done(done), .err(err),
        .cfg_h(cfg_h), .cfg_w(cfg_w), .cfg_c(cfg_c), .cfg_kh(cfg_kh), .cfg_kw(cfg_kw),
        .cfg_cout(cfg_cout), .cfg_in_buf(cfg_in_buf), .cfg_out_buf(cfg_out_buf),
        .cfg_raw(cfg_raw), .cfg_s2(cfg_s2), .cfg_pad(cfg_pad), .cfg_zs(cfg_zs),
        .cfg_w_base(cfg_w_base), .cfg_b_base(cfg_b_base),
        .cfg_m(16'd0), .cfg_s(5'd0), .cfg_relu(1'b0),
        .act_rd_en(act_rd_en), .act_rd_addr(act_rd_addr), .act_rd_data(act_rd_data_in[8*BANKS-1:0]),
        .act_wr_en(act_wr_en), .act_wr_addr(act_wr_addr), .act_wr_mask(act_wr_mask),
        .act_wr_data(act_wr_data),
        .wt_rd_en(wt_rd_en), .wt_rd_addr(wt_rd_addr), .wt_rd_data(wt_rd_data_in[8*COLS-1:0]),
        .bias_rd_en(bias_rd_en), .bias_rd_addr(bias_rd_addr), .bias_rd_data(bias_rd_data),
        .score_we(score_we), .score_idx(score_idx), .score_data(score_data),
        .wreq(wreq), .wreq_base(wreq_base), .wreq_len(wreq_len),
        .wgnt(WCACHE && wgnt_in), .wgnt_addr(RD_AW'(wgnt_addr_in)), .wtake(wtake), .wwait(wwait)
    );

    // ---- WCACHE: the weight ring's side --------------------------------------------------
    // g_v: this column tile's grant was taken (cleared when the tile's BIAS starts asking)
    logic             g_v;
    logic [RD_AW-1:0] g_addr;
    logic [16:0]      g_len;
    logic             wreq_q;
    logic [WB_AW-1:0] wreq_base_q;
    logic [16:0]      wreq_len_q;
    always @(posedge clk) begin
        wreq_q      <= wreq && rst_n && !abort;
        wreq_base_q <= wreq_base;
        wreq_len_q  <= wreq_len;
        if (!rst_n || !busy || (wreq && !wreq_q)) g_v <= 1'b0;
        if (rst_n && wtake && !abort) begin
            g_v    <= 1'b1;
            g_addr <= RD_AW'(wgnt_addr_in);
            g_len  <= wreq_len;
        end
    end
    // the address the FEED cycle computes (BIG registers it on the way to the buffer)
    logic [RD_AW-1:0] wt_rd_addr_d;
    assign wt_rd_addr_d = dut.wt_addr_d;
    if (WCACHE) begin : g_wc_props
        always @(*) begin
            if (rst_n && !init) begin
                if (dut.feed) p_feed_taken: assert(g_v);
                if (dut.feed) p_wt_block: assert(RD_AW'(wt_rd_addr_d - g_addr) < g_len && g_len == dut.k_len);
                if (wtake) p_take: assert(4'(dut.st) == S_BIAS && 32'(dut.bcnt) == COLS);
                if (wreq && wreq_q)
                    p_wreq_stable: assert(wreq_base == wreq_base_q && wreq_len == wreq_len_q);
                if (wreq)
                    p_wreq_tile: assert(wreq_len == dut.k_len &&
                                        wreq_base == WB_AW'(23'(cfg_w_base) + 23'(dut.k_len) * 23'(dut.nt)));
                // helpers
                if (4'(dut.st) == S_FEED || 4'(dut.st) == S_PAD || 4'(dut.st) == S_LOAD)
                    h_gv: assert(g_v && g_len == dut.k_len);
                if (g_v && 4'(dut.st) != S_BIAS && busy) h_gtile: assert(dut.wt_tile == g_addr);
                if (4'(dut.st) == S_FEED) h_wk: assert(dut.k < g_len);
                if (4'(dut.st) >= S_BIAS) h_nt: assert(6'(dut.nt) < dut.n_nt && dut.n_nt <= 6'd32 && dut.k_len <= 17'(WDEPTH));
                if (4'(dut.st) >= S_BIAS) h_wglob: assert(dut.wt_glob == WB_AW'(23'(cfg_w_base) + 23'(dut.k_len) * 23'(dut.nt)));
            end
        end
        always @(*) c_wait:  cover(rst_n && wwait && busy);
        always @(*) c_take2: cover(rst_n && wtake && dut.nt == 5'd1);
    end

    // ---- what the array saw ------------------------------------------------------------
    // fed[k]: the array's inputs were nonzero k+1 cycles ago
    logic fed_now;
    assign fed_now = (dut.edge_act != 0) || (dut.edge_wt != 0);
    logic [ARRAY_LAT-1:0] fed;
    always @(posedge clk) fed <= {fed[ARRAY_LAT-2:0], fed_now};

    logic [5:0] age = 0;                            // history is only real after a few cycles
    always @(posedge clk) if (age != 6'h3f) age <= age + 1'b1;

    // since: cycles since the engine last issued a read (st == FEED), saturating
    // (reset counts as a feed: the array has no reset, so it may still hold data)
    logic [6:0] since = 7'h0;
    always @(posedge clk) since <= (dut.feed || !rst_n) ? 7'd0 : (since == 7'h7f ? since : since + 7'd1);

    // the BIG build registers its read requests, so a read may trail BUSY by a cycle
    logic busy_q;
    always @(posedge clk) busy_q <= busy && rst_n;

    always @(*) begin
        if (rst_n && !init && !PIPE) begin
            if (dut.load && age > 6'(ARRAY_LAT - 2))
                p_load_drained: assert(fed[ARRAY_LAT-3:0] == 0);
            // column f's PEs are i+f cycles from the edge (i up to 7): they need the
            // last 8+f feeds to have been zero
            if (dut.drain && age > 6'(ARRAY_LAT - 1))
                p_drain_settled: assert((fed & ((ARRAY_LAT)'(1) << (8 + dut.f)) - 1'b1) == 0);
        end
    end
    always @(*) begin
        if (rst_n && !init) begin
            p_wr_busy:     assert(!(act_wr_en || score_we) || busy);
            p_rd_busy:     assert(!(act_rd_en || wt_rd_en || bias_rd_en) || busy || busy_q);
            p_raw_nowrite: assert(!(act_wr_en && cfg_raw));
            if (done) p_done: assert(!busy);
            if (err)  p_err:  assert(!busy);
        end
    end
    // DONE is one cycle long
    logic done_q;
    always @(posedge clk) done_q <= done && rst_n;
    always @(*) if (rst_n && done_q) p_done_pulse: assert(!done);

    // ---- helpers for the induction ---------------------------------------------------
    always @(*) begin
        if (rst_n && !init) begin
            // the edge registers only carry read data, RD_LAT cycles after the read
            if (fed_now) h_fed: assert(since <= 7'(RD_LAT));
            if (!PIPE) begin
                if (4'(dut.st) == S_WAIT)  h_wait:  assert(since == 7'(dut.wcnt));
                if (4'(dut.st) == S_DRAIN) h_drain: assert(since == 7'(WAIT_CYC) + 7'(dut.f));
                if (4'(dut.st) == S_FLUSH) h_flush: assert(since >= 7'(WAIT_CYC + COLS));
                if (4'(dut.st) == S_WAIT)  h_wcnt:  assert(dut.wcnt < 6'(WAIT_CYC));
                if (4'(dut.st) == S_BIAS)  h_bias:  assert(since >= 7'(QUIET_MIN) + 7'(dut.bcnt));
                if (4'(dut.st) == S_LOAD)  h_load:  assert(since >= 7'(WAIT_CYC));
                h_no_pipe_st: assert(4'(dut.st) != S_PAD && 4'(dut.st) != S_PUSH);
            end
            if (4'(dut.st) == S_BIAS) h_bcnt: assert(dut.bcnt <= COLS);
            // the tile-end compares' precomputed ends (set in CFG2, guide 58), from CFG3 on
            if (4'(dut.st) >= 4'd3) h_last: assert(dut.k_last == dut.k_len - 17'd1 && dut.p_last == dut.p_len - 17'd1);
            if (!busy) h_sb: assert(dut.sb_we[0] == 0);
            h_quiet: assert(dut.quiet_cnt == ((since > 7'd63) ? 6'd63 : 6'(since)));
        end
    end

    // ---- PIPE: the contracts of pe_array_pipe -----------------------------------------
    // si / si2: cycles since the latest / the one before the latest FIRST was issued
    // (with the read), hp / hp2: whether that FIRST closed a tile that gets drained.
    // sf / sf2: the same for FIRST reaching the array edge (edge_first).
    // SI_MAX means "none in this run": reset and SOFT_RST set it.
    localparam logic [16:0] SI_MAX = 17'h1ffff;
    logic [16:0] si, si2, sf, sf2;
    logic        hp, hp2;
    always @(posedge clk) begin
        if (!rst_n || abort) begin
            si <= SI_MAX; si2 <= SI_MAX; hp <= 1'b0; hp2 <= 1'b0;
        end else if (dut.first_issue) begin
            si <= 17'd1; si2 <= (si == SI_MAX) ? SI_MAX : si + 17'd1;
            hp <= dut.have_prev; hp2 <= hp;
        end else begin
            if (si  != SI_MAX) si  <= si  + 17'd1;
            if (si2 != SI_MAX) si2 <= si2 + 17'd1;
        end
        if (!rst_n) begin
            sf <= SI_MAX; sf2 <= SI_MAX;
        end else if (dut.edge_first) begin
            sf <= 17'd1; sf2 <= (sf == SI_MAX) ? SI_MAX : sf + 17'd1;
        end else begin
            if (sf  != SI_MAX) sf  <= sf  + 17'd1;
            if (sf2 != SI_MAX) sf2 <= sf2 + 17'd1;
        end
    end
    logic [16:0] f_col;                            // column being drained, N+1 cycles back
    assign f_col = 17'(dut.pf);
    logic running;                                 // past CHECK: the config was accepted
    assign running = 4'(dut.st) >= S_BIAS;

    // the last FIRST of a run is the PUSH, so every tile's sums reach the shadows
    logic last_push;
    always @(posedge clk) if (dut.first_issue) last_push <= 4'(dut.st) == S_PUSH;
    if (PIPE) begin : g_pipe_props
        always @(*) begin
            if (rst_n && !init) begin
                if (done && !err) p_all_pushed: assert(last_push && hp);
                // tiles are at least one period apart, so a tile's K reads all go in before
                // the FIRST that closes it, and P >= P_MIN keeps drains and BIAS apart
                if (dut.first_issue && dut.have_prev && !ZSKIP)
                    p_first_gap: assert(si >= dut.p_len && dut.p_len >= 17'(P_MIN));
                if (dut.first_issue && dut.have_prev && ZSKIP)
                    p_first_gap_zs: assert(si >= 17'(P_MIN));
                // pe_array_pipe: column f's shadows hold tile t from E+N+1+f (E = the FIRST
                // that closed it) until E'+f+1 (E' = the next FIRST). The drain reads column f
                // exactly N+1+f cycles after E, and the next FIRST, if any, is late enough
                if (dut.dr_active)
                    p_drain_window: assert(sf == 17'(N + 1) + f_col ||
                                           (sf2 == 17'(N + 1) + f_col && sf <= f_col + 17'd1));
                // a drain reads every one of the COLS columns before the next one starts
                if (dut.dl_v[DL-1])
                    p_drain_complete: assert(!dut.dr_active || f_col == 17'(COLS - 1));
                // pe_array_pipe: PE(i,j) reads bias[j] from E+j+1 to E+N+j. BIAS between two
                // tiles of one run must not change it before the last tile's FIRST has passed
                if (dut.bias_v && dut.have_prev)
                    p_bias_safe: assert(sf >= 17'(N) + 17'(dut.bias_j) && dut.first_sr == '0
                                        && !dut.edge_first);
            end
        end
        // ---- helpers for the induction ----
        always @(*) begin
            if (rst_n && !init) begin
                if (running) h_plen: assert(dut.p_len >= 17'(P_MIN) && dut.p_len >= dut.k_len &&
                                            (dut.p_len == dut.k_len || dut.p_len == 17'(P_MIN)) &&
                                            dut.k_len != 0 && dut.k_len <= 17'(WB_DEPTH));
                if (!ZSKIP && 4'(dut.st) == S_FEED && dut.k != 0)
                    h_feed: assert(si == dut.k && dut.have_prev && dut.k < dut.k_len);
                if (!ZSKIP && 4'(dut.st) == S_FEED) h_feed_k: assert(dut.k < dut.k_len);
                h_no_load_st: assert(4'(dut.st) != S_WAIT && 4'(dut.st) != S_DRAIN && 4'(dut.st) <= S_PUSH);
                if (!ZSKIP && 4'(dut.st) == S_PAD)
                    h_pad: assert(si == dut.k && dut.have_prev && dut.k >= dut.k_len && dut.k < dut.p_len);
                // (WCACHE: BIAS may also wait for the grant, so at least that long)
                if (!ZSKIP && 4'(dut.st) == S_BIAS && dut.have_prev && !WCACHE) h_bias_si: assert(si == dut.p_len + 17'(dut.bcnt));
                if (!ZSKIP && 4'(dut.st) == S_BIAS && dut.have_prev && WCACHE)  h_bias_si_w: assert(si >= dut.p_len + 17'(dut.bcnt));
                if (!ZSKIP && 4'(dut.st) == S_LOAD && dut.have_prev && !WCACHE) h_load_si: assert(si == dut.p_len + 17'(COLS + 1));
                if (!ZSKIP && 4'(dut.st) == S_LOAD && dut.have_prev && WCACHE)  h_load_si_w: assert(si >= dut.p_len + 17'(COLS + 1));
                if (!ZSKIP && 4'(dut.st) == S_PUSH) h_push: assert(si == dut.p_len && dut.have_prev);
                if (!busy) h_idle: assert(!dut.dr_active && !dut.dl_any);
                if (si2 != SI_MAX) h_si2: assert(si2 >= si + 17'(P_MIN));
                // FIRST in the read pipeline and at the edge belongs to the latest issue
                h_fsr: assert(dut.first_sr == ((si >= 17'd1 && si <= 17'(RD_LAT - 1)) ?
                                               (RD_LAT-1)'(1) << (si - 17'd1) : '0));
                h_edge: assert(dut.edge_first == (si == 17'(RD_LAT)));
                // once the latest FIRST reached the edge, sf/sf2 follow si/si2; before that
                // (still in the read pipeline) sf is the one before it
                if (si != SI_MAX && si > 17'(RD_LAT)) begin
                    h_sf: assert(sf == si - 17'(RD_LAT));
                    if (si2 != SI_MAX) h_sf2: assert(sf2 == si2 - 17'(RD_LAT));
                end
                if (si >= 17'd1 && si <= 17'(RD_LAT) && si2 != SI_MAX)
                    h_sf_fl: assert(sf == si2 - 17'(RD_LAT));
                h_dr: assert(dut.dr_active ==
                             ((hp  && si  > 17'(DL) && si  <= 17'(DL + COLS)) ||
                              (hp2 && si2 > 17'(DL) && si2 <= 17'(DL + COLS))));
                if (hp && si > 17'(DL) && si <= 17'(DL + COLS))   h_pf:  assert(f_col == si - 17'(DL + 1));
                if (hp2 && si2 > 17'(DL) && si2 <= 17'(DL + COLS)) h_pf2: assert(f_col == si2 - 17'(DL + 1));
                if (4'(dut.st) == S_FLUSH) h_flush_p: assert(si >= 17'd1 && hp && last_push);
                if (4'(dut.st) == S_FLUSH)
                    h_flush_w: assert(17'(dut.wcnt) == ((si > 17'(DL + COLS)) ? si - 17'(DL + COLS + 1) : 17'd0)
                                      && dut.wcnt <= 6'(RQ_LAT + 1));
            end
        end
        for (genvar t = 0; t < DL; t++) begin : g_dl
            // (the small build's period, 9, is shorter than its delay line, 10: two can be in it)
            always @(*) if (rst_n && !init) h_dl: assert(dut.dl_v[t] == ((hp && si == 17'(t + 1)) ||
                                                                        (hp2 && si2 == 17'(t + 1))));
        end
    end

    // ---- ZSKIP: the reader, the FIFO and the feeder ----------------------------------------
    if (ZSKIP) begin : g_zs_props
        always @(*) begin
            if (rst_n && !init) begin
                if (dut.zc_feed) p_zs_k: assert(dut.zc_k < dut.k_len);
                p_zs_fifo: assert(dut.g_zs.z_used <= 5'(dut.ZD) && 5'(dut.g_zs.f_cnt) <= dut.g_zs.z_used);
                if (dut.zc_feed) p_zs_nt: assert(dut.g_zs.h.nt == dut.nt);
                if (!busy) p_zs_idle: assert(!dut.g_zs.p_run && dut.g_zs.f_cnt == 0 && !dut.g_zs.sv[0]
                                             && !dut.g_zs.sv[1] && !dut.g_zs.sv[2] && !dut.g_zs.s4v);
                if (4'(dut.st) == S_PUSH || 4'(dut.st) == S_FLUSH) h_zs_end: assert(!dut.g_zs.p_run);
            end
        end
        always @(*) c_zs_skip: cover(rst_n && cfg_zs && dut.g_zs.z_drop);
        always @(*) c_zs_nt:   cover(rst_n && cfg_zs && dut.zc_bias);
        always @(*) c_zs_push: cover(rst_n && cfg_zs && 4'(dut.st) == S_PUSH);
    end

    // a full run is reachable, so none of the above is vacuous
    // (a full run on the BIG build is too deep to cover, so cover_big stops at the
    // first DRAIN: every property above has been live by then)
    always @(*) c_drain: cover(rst_n && dut.drain);
`ifndef COVER_DRAIN_ONLY
    // PIPE: a second column tile's BIAS (where p_bias_safe applies) and a PUSH
    if (PIPE) begin : g_pipe_cov
        always @(*) c_nt_bias: cover(rst_n && dut.bias_v && dut.have_prev);
        always @(*) c_push:    cover(rst_n && 4'(dut.st) == S_PUSH);
    end
    always @(*) c_run:   cover(rst_n && done && !err && !cfg_raw);
    always @(*) c_raw:   cover(rst_n && done && !err && cfg_raw);
`endif
endmodule

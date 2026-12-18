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
//
// The h_* asserts are helpers: true facts that k-induction needs spelled out, because it
// starts from any state that satisfied the properties for a few cycles, reachable or not.
module accel_engine_formal #(
    parameter bit BIG  = 0,
    parameter int COLS = 8
)(
    input logic clk,
    input logic rst_n,
    input logic start_in,
    input logic abort,
    input logic [7:0] cfg_h_in, cfg_w_in,
    input logic [8:0] cfg_c_in,
    input logic [3:0] cfg_kh_in, cfg_kw_in,
    input logic [7:0] cfg_cout_in,
    input logic cfg_in_buf_in, cfg_out_buf_in, cfg_raw_in, cfg_s2_in, cfg_pad_in,
    input logic [15:0] cfg_wb_in,
    input logic [9:0]  cfg_bb_in,
    input logic [255:0] act_rd_data_in,
    input logic [127:0] wt_rd_data_in,
    input logic [31:0]  bias_rd_data
);
    localparam int WB_DEPTH  = (BIG ? 32768 : 1024) * 8 / COLS;
    localparam int ACT_AW    = BIG ? 16 : 13;
    localparam int WB_AW     = $clog2(WB_DEPTH);
    localparam int B_AW      = BIG ? 9 : 6;
    localparam int BANKS     = BIG ? 16 : 8;
    localparam int ARRAY_LAT = (8 - 1) + (COLS - 1) + 2;
    localparam int RD_LAT    = BIG ? 4 : 2;
    localparam int WAIT_CYC  = RD_LAT + ARRAY_LAT - 1;
    localparam int QUIET_MIN = (WAIT_CYC > COLS + 1) ? WAIT_CYC - COLS - 1 : 0;   // as in the RTL
    // accel_engine's state_t, in declaration order (read_slang can't reach S_WAIT)
    localparam logic [3:0] S_IDLE = 0, S_CHECK = 4, S_BIAS = 5, S_LOAD = 6, S_FEED = 7,
                           S_WAIT = 8, S_DRAIN = 9, S_FLUSH = 10;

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
    logic cfg_in_buf, cfg_out_buf, cfg_raw, cfg_s2, cfg_pad;
    logic [WB_AW-1:0] cfg_w_base;
    logic [B_AW-1:0]  cfg_b_base;
    logic frozen_q;
    always @(posedge clk) frozen_q <= start || busy;
    localparam int CFG_W = 46 + WB_AW + B_AW;   // every field below, packed
    logic [CFG_W-1:0] cfg_now, cfg_q;
    assign cfg_now = {cfg_h_in, cfg_w_in, cfg_c_in, cfg_kh_in, cfg_kw_in, cfg_cout_in,
                      cfg_in_buf_in, cfg_out_buf_in, cfg_raw_in, cfg_s2_in && BIG, cfg_pad_in && BIG,
                      WB_AW'(cfg_wb_in), B_AW'(cfg_bb_in)} ;
    always @(posedge clk) cfg_q <= cfg_now;
    always @(*) if (frozen_q && (start || busy)) assume(cfg_now == cfg_q);
    assign {cfg_h, cfg_w, cfg_c, cfg_kh, cfg_kw, cfg_cout,
            cfg_in_buf, cfg_out_buf, cfg_raw, cfg_s2, cfg_pad, cfg_w_base, cfg_b_base} = cfg_now;

    logic act_rd_en, act_wr_en, wt_rd_en, bias_rd_en, score_we;
    logic [ACT_AW-1:0] act_rd_addr, act_wr_addr;
    logic [7:0] act_wr_mask;
    logic [63:0] act_wr_data;
    logic [WB_AW-1:0] wt_rd_addr;
    logic [B_AW-1:0] bias_rd_addr;
    logic [3:0] score_idx;
    logic [31:0] score_data;

    accel_engine #(.BIG(BIG), .COLS(COLS)) dut (
        .clk(clk), .rst_n(rst_n), .start(start), .abort(abort),
        .busy(busy), .done(done), .err(err),
        .cfg_h(cfg_h), .cfg_w(cfg_w), .cfg_c(cfg_c), .cfg_kh(cfg_kh), .cfg_kw(cfg_kw),
        .cfg_cout(cfg_cout), .cfg_in_buf(cfg_in_buf), .cfg_out_buf(cfg_out_buf),
        .cfg_raw(cfg_raw), .cfg_s2(cfg_s2), .cfg_pad(cfg_pad),
        .cfg_w_base(cfg_w_base), .cfg_b_base(cfg_b_base),
        .cfg_m(16'd0), .cfg_s(5'd0), .cfg_relu(1'b0),
        .act_rd_en(act_rd_en), .act_rd_addr(act_rd_addr), .act_rd_data(act_rd_data_in[8*BANKS-1:0]),
        .act_wr_en(act_wr_en), .act_wr_addr(act_wr_addr), .act_wr_mask(act_wr_mask),
        .act_wr_data(act_wr_data),
        .wt_rd_en(wt_rd_en), .wt_rd_addr(wt_rd_addr), .wt_rd_data(wt_rd_data_in[8*COLS-1:0]),
        .bias_rd_en(bias_rd_en), .bias_rd_addr(bias_rd_addr), .bias_rd_data(bias_rd_data),
        .score_we(score_we), .score_idx(score_idx), .score_data(score_data)
    );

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
        if (rst_n && !init) begin
            if (dut.load && age > 6'(ARRAY_LAT - 2))
                p_load_drained: assert(fed[ARRAY_LAT-3:0] == 0);
            // column f's PEs are i+f cycles from the edge (i up to 7): they need the
            // last 8+f feeds to have been zero
            if (dut.drain && age > 6'(ARRAY_LAT - 1))
                p_drain_settled: assert((fed & ((ARRAY_LAT)'(1) << (8 + dut.f)) - 1'b1) == 0);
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
            if (4'(dut.st) == S_WAIT)  h_wait:  assert(since == 7'(dut.wcnt));
            if (4'(dut.st) == S_DRAIN) h_drain: assert(since == 7'(WAIT_CYC) + 7'(dut.f));
            if (4'(dut.st) == S_FLUSH) h_flush: assert(since >= 7'(WAIT_CYC + COLS));
            if (4'(dut.st) == S_WAIT)  h_wcnt:  assert(dut.wcnt < 6'(WAIT_CYC));
            if (4'(dut.st) == S_BIAS) h_bias: assert(dut.bcnt <= COLS && since >= 7'(QUIET_MIN) + 7'(dut.bcnt));
            if (4'(dut.st) == S_LOAD) h_load: assert(since >= 7'(WAIT_CYC));
            if (!busy) h_sb: assert(dut.sb_we[0] == 0);
            h_quiet: assert(dut.quiet_cnt == ((since > 7'd63) ? 6'd63 : 6'(since)));
        end
    end

    // a full run is reachable, so none of the above is vacuous
    // (a full run on the BIG build is too deep to cover, so cover_big stops at the
    // first DRAIN: every property above has been live by then)
    always @(*) c_drain: cover(rst_n && 4'(dut.st) == S_DRAIN);
`ifndef COVER_DRAIN_ONLY
    always @(*) c_run:   cover(rst_n && done && !err && !cfg_raw);
    always @(*) c_raw:   cover(rst_n && done && !err && cfg_raw);
`endif
endmodule

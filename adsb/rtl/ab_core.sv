// The ADS-B receiver without the network (ab_model.Receiver, ab_model.cells, ab_model.screen):
// samples -> magnitude -> preamble detector (+ the sample ring) -> candidate FIFO -> engine ->
// tracker; the accepted messages also go out (r_push), and the screen reads the table.
module ab_core import ab_pkg::*; #(
    parameter int N0M = 0                     // the sample count after reset, in 2^20s (tests only: the wrap)
)(
    input  logic          clk,
    input  logic          rst_n,
    input  cfg_t          cfg,
    input  logic          cfg_upd,
    // samples
    input  logic          smp_valid,
    output logic          smp_ready,
    input  logic [7:0]    smp_i,
    input  logic [7:0]    smp_q,
    input  logic          smp_zero,
    // accepted messages, as they go to the tracker
    output logic          r_push,
    output msg_t          r_msg,
    // table reads
    input  logic          d_req,
    input  logic [5:0]    d_slot,
    output logic          d_ack,
    output rec_t          d_rec,
    output logic          d_live,
    output logic [TW-1:0] now,
    // VGA
    output logic [3:0]    vga_r, vga_g, vga_b,
    output logic          vga_hs, vga_vs,
    // counters
    output logic [NW-1:0] wcount,
    output logic [31:0]   n_cand, n_skip, n_tries, n_acc0, n_acc1, n_acc2,
    output logic [31:0]   n_pos, n_cprfail, n_created, n_full,
    output logic [15:0]   rate,
    output logic          busy
);
    // ---- magnitude, detector --------------------------------------------------------------------
    logic       mg_valid, mg_ready;
    logic [8:0] mg;
    ab_mag u_mag (
        .clk, .rst_n, .in_valid (smp_valid), .in_ready (smp_ready), .in_i (smp_i), .in_q (smp_q), .in_zero (smp_zero),
        .out_valid (mg_valid), .out_ready (mg_ready), .out_m (mg)
    );
    logic          rw_en, c_valid, c_pop, eng_busy, lo_valid;
    logic [10:0]   rw_addr;
    logic [8:0]    rw_data;
    cand_t         c_in, c_head;
    logic [NW-1:0] eng_lo, lo_n;
    logic [8:0]    c_free;
    ab_pre #(.N0M (N0M)) u_pre (
        .clk, .rst_n, .m_valid (mg_valid), .m_ready (mg_ready), .m (mg), .ratio (cfg.ratio), .hmin (cfg.hmin),
        .lo_valid, .lo_n, .rw_en, .rw_addr, .rw_data, .wcount, .c_valid, .c_data (c_in), .c_free
    );

    // ---- the candidate FIFO (256) -----------------------------------------------------------------
    // Big enough that the detector never stops for it while the engine waits for samples: the
    // engine's candidate reads at most ab_model.Receiver.SAFE = 1600 ticks on, and two candidates
    // are at least W + 1 = 9 ticks apart (a peak beats the 8 positions before it), so at most
    // ~180 candidates lie between the one the engine has and the newest sample it can need. (With
    // 16 entries, dense fruit filled the FIFO, the detector stopped taking samples and the engine
    // waited for one forever.)
    cand_t      cf [256];
    logic [8:0] cf_w, cf_r;
    wire  [8:0] cf_used = cf_w - cf_r;
    assign c_free = 9'd256 - cf_used;
    assign c_head = cf[cf_r[7:0]];
    always_ff @(posedge clk) if (c_valid) cf[cf_w[7:0]] <= c_in;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin cf_w <= '0; cf_r <= '0; end
        else begin
            if (c_valid) cf_w <= cf_w + 1'b1;
            if (c_pop)   cf_r <= cf_r + 1'b1;
        end
    end
    // the oldest sample anyone may still read: the engine's candidate, or the FIFO's head
    always_comb begin
        lo_valid = eng_busy || cf_used != 9'd0;
        if (eng_busy) lo_n = eng_lo;
        else lo_n = (c_head.ph >= 3'd2) ? c_head.n : (c_head.n == '0 ? '0 : c_head.n - 1'b1);
    end

    // ---- engine, tracker ---------------------------------------------------------------------------------
    logic          lk_req, lk_ack, lk_known, a_valid, a_ready, m_ready;
    logic [23:0]   lk_icao;
    logic [TW-1:0] lk_now;
    msg_t          a_msg;
    ab_eng u_eng (
        .clk, .rst_n, .cfg, .rw_en, .rw_addr, .rw_data, .wcount,
        .c_valid (cf_used != 9'd0), .c_pop, .c_data (c_head), .busy (eng_busy), .lo_n (eng_lo),
        .lk_req, .lk_icao, .lk_now, .lk_ack, .lk_known, .a_valid, .a_ready, .a_msg,
        .n_cand, .n_skip, .n_tries, .n_acc0, .n_acc1, .n_acc2
    );

    // the messages-per-second count (ab_model.Receiver.count_rate): a message past the current
    // second closes it; the tracker waits while the seconds roll
    logic [NW-1:0] sec_end;
    logic [15:0]   sec_cnt;
    logic          rolled;
    // (sample counts compare by their difference: the 40-bit count wraps after 5.3 days, and a
    // plain >= there rolled forever near the wrap, the tracker never got the message and the
    // whole receiver stopped)
    wire [NW-1:0]  sec_d = a_msg.n - sec_end;
    wire           roll = a_valid && !sec_d[NW-1];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin sec_end <= (NW'(N0M) << 20) + NW'(SEC); sec_cnt <= '0; rate <= '0; rolled <= 1'b0; end
        else if (roll) begin
            rate <= rolled ? 16'd0 : sec_cnt; sec_cnt <= '0; rolled <= 1'b1; sec_end <= sec_end + NW'(SEC);
        end else begin
            if (a_valid && a_ready) begin sec_cnt <= sec_cnt + 1'b1; rolled <= 1'b0; end
        end
    end
    assign a_ready = m_ready;
    assign r_push  = m_ready;
    assign r_msg   = a_msg;

    rec_t           rb_data;
    logic [5:0]     rb_addr;
    logic [NAC-1:0] valid;
    logic           tw_en, t_clr, t_busy, drawing;
    logic [17:0]    tw_addr;
    assign now = wcount[TSH +: TW];
    ab_trk u_trk (
        .clk, .rst_n, .cfg, .cfg_upd, .s_now (now), .m_valid (a_valid && !roll), .m_ready, .m_msg (a_msg),
        .lk_req, .lk_icao, .lk_now, .lk_ack, .lk_known,
        .d_req, .d_slot, .d_now (now), .d_ack, .d_rec, .d_live,
        .rb_addr, .rb_data, .valid_o (valid), .tw_en, .tw_addr, .t_clr, .t_busy,
        .n_pos, .n_cprfail, .n_created, .n_full
    );

    // ---- the screen --------------------------------------------------------------------------------------
    logic pix_en;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) pix_en <= 1'b0;
        else        pix_en <= !pix_en;
    ab_disp u_disp (
        .clk, .rst_n, .pix_en, .now, .rate, .range_nm (cfg.range_nm), .rb_addr, .rb_data, .valid,
        .tw_en, .tw_addr, .t_clr, .t_busy, .drawing, .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs
    );
    assign busy = eng_busy || cf_used != 9'd0 || a_valid;
endmodule

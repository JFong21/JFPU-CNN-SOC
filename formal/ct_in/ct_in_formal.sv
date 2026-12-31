// ct_in (ct/rtl/ct_in.sv, guide 85): the CT scanner's pair buffer control, for any run of view
// headers (air, first, last, plain, in any order), data bytes at any pace and banks freed whenever
// ct_filt likes (k-induction, so for every length of run):
//   - no sample is ever written into a bank that is full (handed to ct_filt and not yet freed)
//   - go starts a view's data only when it has somewhere to go: an air view, or a bank not full
//   - a half-filled bank (one view waiting for its partner) is never full
//   - a full bank's record (angles, scan, sender, flags) does not change until it is freed, and a
//     bank stops being full only when ct_filt frees it
// The environment: ct_filt frees only full banks; ct_udp holds a header until go.
module ct_in_formal import ct_pkg::*; (
    input logic        clk,
    input logic        hdr_v,
    input vhdr_t       hdr,
    input logic        vin_valid,
    input logic [7:0]  vin_data,
    input logic        free_v,
    input logic        free_b,
    input logic [31:0] now,
    input cfg_t        cfg
);
    localparam int VB = 4;               // a view's data bytes, 512 on the board (only the count differs)
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;
    logic        go, pb_we_re, pb_we_im, sg_we, idle;
    logic [8:0]  pb_wa;
    logic [17:0] pb_wd;
    logic [1:0]  full;
    pair_t       meta [2];
    logic [15:0] sg_wa;
    logic [3:0]  sg_wd;
    logic [31:0] n_views, n_air, n_lost;
    ct_in #(.VB (VB)) dut (.clk, .rst_n, .now, .cfg, .hdr_v, .hdr, .go, .vin_valid, .vin_data, .pb_we_re,
               .pb_we_im, .pb_wa, .pb_wd, .full, .meta, .free_v, .free_b, .sg_we, .sg_wa, .sg_wd,
               .n_views, .n_air, .n_lost, .idle);

    always_comb if (rst_n && free_v) assume (full[free_b]);
    // ct_udp holds the header until go takes it
    vhdr_t hq;
    logic  hv = 1'b0;
    always_ff @(posedge clk) begin hv <= rst_n && hdr_v && !go; hq <= hdr; end
    always_comb if (rst_n && hv) assume (hdr_v && hdr == hq);

    // the meta check: last clock's records and full bits
    logic [1:0] fq = '0;
    pair_t      mq [2];
    logic       fv = 1'b0, fb = 1'b0;
    always_ff @(posedge clk) begin
        fq <= full; mq[0] <= meta[0]; mq[1] <= meta[1]; fv <= rst_n && free_v; fb <= free_b;
    end

    localparam logic [1:0] S_IDLE = 2'd0, S_WAIT = 2'd1, S_DATA = 2'd2, S_END = 2'd3;
    wire [1:0] st = dut.st;
    wire       wb = dut.wb;
    wire       air = dut.air;
    always_comb if (rst_n) begin
        // the claims
        if ((pb_we_re || pb_we_im)) assert (!full[pb_wa[8]]);
        if (go) assert (st == S_DATA && dut.nb == '0 && (air || !full[wb]));
        if (dut.half) assert (!full[wb]);
        for (int b = 0; b < 2; b++) begin
            if (fq[b] && full[b]) assert (meta[b] == mq[b]);
            if (fq[b] && !full[b]) assert (fv && fb == 1'(b));
        end
        // the invariants that carry the induction
        if (st == S_IDLE || st == S_WAIT) assert (!dut.v0 && !dut.v1 && !dut.v2 && !dut.v3 && !go);
        if (st == S_WAIT) assert (!dut.half && dut.nb == '0);
        if ((st == S_DATA || st == S_END) && !air) assert (!full[wb]);
        if (st == S_DATA && dut.half && !air) assert (dut.slotb);
        if (st == S_DATA) assert (dut.nb <= 10'(VB - 1));
        if (st == S_DATA && dut.nb < 10'd2) assert (!dut.v0 && !dut.v1 && !dut.v2 && !dut.v3);
        if (st == S_END) begin
            assert (dut.drain <= 3'd4);
            if (dut.drain != 3'd0) assert (!dut.v0);
            if (dut.drain > 3'd1) assert (!dut.v1);
            if (dut.drain > 3'd2) assert (!dut.v2);
            if (dut.drain > 3'd3) assert (!dut.v3);
        end
    end
`ifdef COVER
    // both banks full while a view waits; a pair's second view filling while the other bank is
    // full; a lone view closed by the next scan's first view, then freed
    always_comb cover (rst_n && full == 2'b11 && st == S_WAIT);
    always_comb cover (rst_n && st == S_DATA && dut.slotb && full[!wb]);
    always_comb cover (rst_n && dut.half && st == S_IDLE && hdr_v && hdr.flags[0] && !go);
`endif
endmodule

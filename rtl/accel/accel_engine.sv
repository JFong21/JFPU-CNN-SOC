// Sequencer/AGU, PE array, requant and writeback for one layer run (spec 6.3-6.5).
//
// Output-stationary: array row i = output x0+i of the current output row, column
// j = kernel nt*8+j. Per tile:
//   LOAD   1 cycle    every acc <= bias of its kernel
//   FEED   K cycles   one act read (8 bytes at c*H*W + (y+r)*W + x0+s) and one
//                     weight read (word W_BASE + nt*K + k) per cycle
//   WAIT   WAIT_CYC   read pipeline (2) + array LATENCY - 1
//   DRAIN  8 cycles   kernel f's 8 accumulators -> 8 requant units -> one banked
//                     write at (nt*8+f)*Ho*Wo + y*Wo + x0, byte mask = valid rows.
//                     Raw mode: acc[0][f] -> SCORE[nt*8+f] instead
// Tiles run back to back; the requant/writeback tail of one tile overlaps the
// next tile's LOAD/FEED, which is safe because it only touches the output buffer.
// Bias for the 8 kernels of a column tile is read once per nt (BIAS, 9 cycles).
//
// BIG (the detector build, fw/detect.c) has bigger memories and adds, for convs:
//   MODE[3] stride 2 on both axes: lane i reads input column x0*2 + s + 2*i, which is why
//           act buffers have 16 banks there, so the 8 lanes span 16 consecutive bytes
//   MODE[4] zero padding of 1 on every side, for 3x3 kernels only: reads outside the
//           input feed zeros (which is activation 0, since the zero point is 0)
// and pipeline stages for its larger BRAM arrays: RD_LAT 4 and one more on the write.
//
// COLS kernels run side by side (array columns), so a weight word holds COLS bytes and a
// column tile nt covers kernels nt*COLS .. +COLS-1. The 8 rows are fixed by the act buffers.
// The weight buffer holds the same bytes whatever COLS is: WB_DEPTH words of COLS bytes.
//
// PIPE = 1 (the default in the BIG build) swaps pe_array for pe_array_pipe, where a FIRST
// flag rides with element 0 of each tile and every PE moves its finished sum into a shadow
// register as the next tile arrives (guide 17). Tiles then run back to back:
//   FEED   K cycles   as above; the first read of a tile also issues FIRST
//   PAD    P-K cycles only when K < P_MIN: zeros, so tiles stay P = max(K, P_MIN) apart
//   (no LOAD, WAIT or DRAIN states: the next tile's FEED starts at once)
// The drain of tile t runs by itself, N+1 cycles after tile t+1's FIRST reaches the
// array, reading the shadows one kernel per cycle while tile t+1 is being fed. Its output
// address, valid rows/columns and nt ride along with that FIRST in a delay line. After
// the last tile of a run a PUSH (a FIRST with no data) closes it. At an nt boundary BIAS
// runs between two tiles; the old tile's bias is already in its sums, so that is safe.
// Per tile: max(K, P_MIN) cycles instead of K + WAIT_CYC + COLS + 1.
//
// WCACHE = 1 (the DDR2 build, accel_top WMEM = 1, guide 22): the weights are not in a
// weight buffer but in DDR2 behind wcache.sv, a ring of WDEPTH words that streams them in.
// At the end of BIAS the engine asks for its column tile's block (wreq: words wt_glob ..
// +K-1) and waits there for the grant, which says where in the ring the block starts. The
// tile's reads then go to that ring address + k (wrapping). Everything else is unchanged.
// K > WDEPTH is rejected (ERR), since a block must fit the ring.
//
// ZSKIP = 1 (BIG, PIPE only; on in the detector build, guide 30) adds zero skipping, turned
// on per run by MODE[5] (cfg_zs). A feed cycle whose 8 activation bytes are all zero adds
// nothing to any sum, and after ReLU most of the detector's later layers are zeros, so such
// cycles are dropped. The FEED loop is split in two, joined by a small FIFO:
//   row reader  walks tile, c, r and reads one slot per cycle: the 16 bytes at
//               in_tile + c*H*W + r*W + s0. They hold the 8 lanes of up to 3 feed cycles
//               s0..s0+2 at stride 1 (lane i of s is byte s-s0+i), 2 at stride 2 (byte
//               s-s0+2i). The lanes of each are cut out and tested for zero, and the slot
//               goes into the FIFO with a bit per non-zero cycle, or not at all if all are
//               zero. The first slot of a tile always goes in: it carries the tile's output
//               address, valid rows/columns and nt, and starts the tile. An END closes a run.
//   feeder      the old FEED state: takes one non-zero cycle a cycle from the FIFO head and
//               issues its weight read (wt_tile + k) with its lanes, which wait in a delay
//               line for the weights. A tile's first cycle issues FIRST, and only once P_MIN
//               cycles have passed since the last FIRST; a slot of a new nt sends it to BIAS
//               first, and END to PUSH. BIAS goes straight on to FEED (no LOAD).
// With cfg_zs = 0 every cycle is non-zero and RUN_CYCLES is exactly the PIPE count (the
// missing LOAD pays for the cycle the feeder needs to see END or a new nt at the FIFO head).
// With cfg_zs = 1 the sums and outputs are the same, bit for bit, in fewer cycles. The
// reader needs a free FIFO entry for every slot it has in flight, so a run of slots with
// one cycle each (stride 2, s = 2) is limited to one a cycle, like before.
module accel_engine #(
    parameter bit BIG    = 0,
    parameter int COLS   = 8,
    parameter bit PIPE   = BIG,
    parameter bit WCACHE = 0,
    parameter int WDEPTH = 2048,
    parameter bit ZSKIP  = 0,
    localparam int WB_DEPTH = (BIG ? 32768 : 1024) * 8 / COLS,
    localparam int ACT_AW = BIG ? 16 : 13,
    localparam int WB_AW  = $clog2(WB_DEPTH),
    localparam int RD_AW  = WCACHE ? $clog2(WDEPTH) : WB_AW,
    localparam int B_AW   = BIG ? 9 : 6,
    localparam int BANKS  = BIG ? 16 : 8
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,          // one-cycle pulse, config must be stable
    input  logic        abort,          // SOFT_RST
    output logic        busy,
    output logic        done,           // one-cycle pulse at the end of a run
    output logic        err,            // with done: the config was rejected, nothing ran

    // configuration, held stable by the CSR block while busy
    input  logic [7:0]  cfg_h, cfg_w,
    input  logic [8:0]  cfg_c,
    input  logic [3:0]  cfg_kh, cfg_kw,
    input  logic [7:0]  cfg_cout,
    input  logic        cfg_in_buf, cfg_out_buf, cfg_raw,
    input  logic        cfg_s2, cfg_pad,   // BIG only
    input  logic        cfg_zs,            // ZSKIP only: skip all-zero feed cycles
    input  logic [WB_AW-1:0] cfg_w_base,
    input  logic [B_AW-1:0]  cfg_b_base,
    input  logic [15:0] cfg_m,
    input  logic [4:0]  cfg_s,
    input  logic        cfg_relu,

    // input activation buffer read (port B of whichever buffer is IN_BUF)
    output logic        act_rd_en,
    output logic [ACT_AW-1:0] act_rd_addr,
    input  logic [8*BANKS-1:0] act_rd_data,
    // output activation buffer write (port B of OUT_BUF)
    output logic        act_wr_en,
    output logic [ACT_AW-1:0] act_wr_addr,
    output logic [7:0]  act_wr_mask,
    output logic [63:0] act_wr_data,
    // weight buffer and bias RAM reads
    output logic        wt_rd_en,
    output logic [RD_AW-1:0] wt_rd_addr,
    input  logic [8*COLS-1:0] wt_rd_data,
    // WCACHE: the column tile's weight block (wcache.sv)
    output logic        wreq,
    output logic [WB_AW-1:0] wreq_base,
    output logic [16:0] wreq_len,
    input  logic        wgnt,
    input  logic [RD_AW-1:0] wgnt_addr,
    output logic        wtake,
    output logic        wwait,          // waiting for weights (a stall cycle, for WSTALL)
    output logic        bias_rd_en,
    output logic [B_AW-1:0]  bias_rd_addr,
    input  logic [31:0] bias_rd_data,
    // raw-mode results
    output logic        score_we,
    output logic [3:0]  score_idx,
    output logic [31:0] score_data
);
    localparam int N         = 8;
    localparam int ARRAY_LAT = (N - 1) + (COLS - 1) + 2;    // pe_array LATENCY
    localparam int FB        = $clog2(COLS);
    localparam int RECIP     = (65536 + COLS - 1) / COLS;  // ceil(x / COLS) = (x * RECIP) >> 16 for x < 512
    localparam int RD_LAT    = BIG ? 4 : 2;        // [addr reg] BRAM read [data reg] edge register
    localparam int WAIT_CYC  = RD_LAT + ARRAY_LAT - 1;
    localparam int RQ_REQ    = 4;                  // requant LATENCY
    localparam int RQ_LAT    = RQ_REQ + (BIG ? 1 : 0);
    // PIPE: shortest tile period. COLS so two drains never overlap (and >= N, the shadow
    // read window); RD_LAT+N-1 so BIAS can't overwrite a bias the last tile still reads
    localparam int P_MIN     = (COLS > RD_LAT + N - 1) ? COLS : RD_LAT + N - 1;
    localparam int DL        = RD_LAT + N;        // issue of FIRST -> drain starts DL+1 later

    typedef enum logic [3:0] {
        IDLE, CFG1, CFG2, CFG3, CHECK, BIAS, LOAD, FEED, WAIT, DRAIN, FLUSH, PAD, PUSH
    } state_t;
    state_t st;

    // ---- derived configuration ------------------------------------------------
    logic [7:0]  ho, wo;
    logic [15:0] hw, howo;
    logic [7:0]  khkw;
    logic [16:0] k_len;
    logic [16:0] p_len;                    // PIPE: tile period, max(k_len, P_MIN)
    // k_len - 1 and p_len - 1, set in CFG2 (a cycle after the lengths): the tile-end compares
    // then need no subtractor in front, which was a 10.5-11 ns (estimated) path into next_tile()'s
    // resets in the small builds (guide 58)
    logic [16:0] k_last, p_last;
    logic [23:0] in_bytes, out_bytes;
    logic [5:0]  n_nt;                     // column tiles = ceil(cout / COLS)
    logic [22:0] w_end;
    logic [1:0]  pad2;                     // total padding per axis, 0 or 2
    logic [8:0]  w_step;                   // input bytes per output row
    logic [9:0]  b_end;
    logic        bad;

    // ---- loop state -----------------------------------------------------------
    logic [4:0]  nt;
    logic [7:0]  y, x0;
    logic [16:0] k;
    logic [8:0]  c;
    logic [3:0]  r, s;
    logic [15:0] in_tile;                  // y*W + x0
    logic [15:0] in_row;                   // y*W
    logic [15:0] c_off;                    // c*H*W
    logic [11:0] r_off;                    // r*W
    logic [15:0] out_tile;                 // y*Wo + x0
    logic [15:0] out_row;                  // y*Wo
    logic [23:0] nt_out;                   // nt*COLS*Ho*Wo
    logic [23:0] drain_addr;
    logic [RD_AW-1:0] wt_tile;             // W_BASE + nt*K (WCACHE: the block's ring address)
    logic [WB_AW-1:0] wt_glob;             // WCACHE: W_BASE + nt*K, the block wcache fetches
    logic [FB:0] bcnt;
    logic [5:0]  wcnt;
    logic [FB-1:0] f;
    logic [3:0]  vrows;                    // 1..8
    logic [FB:0] vcols;                    // 1..COLS
    logic        load;
    logic        first_issue;              // PIPE: FIRST goes out with this cycle's read

    // keep: one copy in fabric. Left free, Vivado copies it into every PE's DSP C register, and
    // the bias RAM's output then has to reach 64 DSPs across the chip in one clock (-0.84 ns)
    (* keep = "true" *) logic signed [31:0] bias_reg [COLS];

    // ---- feed pipeline ----------------------------------------------------------
    logic        feed;                     // a read issued this cycle
    logic [RD_LAT-2:0] feed_sr;            // feed_sr[RD_LAT-2]: this cycle's read data feeds the array
    logic [63:0] edge_act, lane_act;       // read data in array lane order
    logic [8*COLS-1:0] edge_wt, lane_wt;

    // ZSKIP: the feeder's cycle (from the FIFO head) and the reader's act read
    logic        zc_feed, zc_first, zc_bias, zc_push;
    logic [16:0] zc_k;
    logic [63:0] zc_lanes;
    logic [ACT_AW-1:0] zc_addr;
    logic [3:0]  zc_vrows;
    logic [FB:0] zc_vcols;
    logic        zp_rd;
    logic [ACT_AW-1:0] zp_addr;
    logic        zs_go;                    // CHECK passed: the reader starts
    logic [63:0] zs_lane_act;              // the feeder's lanes, delayed to meet the weights

    assign feed = ZSKIP ? zc_feed : (st == FEED);
    logic [ACT_AW-1:0] act_addr_d;
    logic [RD_AW-1:0]  wt_addr_d;
    assign act_addr_d = ACT_AW'(in_tile + c_off + 16'(r_off) + 16'(s));
    assign wt_addr_d  = RD_AW'(wt_tile + RD_AW'(ZSKIP ? zc_k : k));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) feed_sr <= '0;
        else        feed_sr <= (RD_LAT-1)'({feed_sr, feed});
    end

    // Cycles since the last read, saturating. pe_array needs zeros on its inputs for
    // ARRAY_LAT-2 cycles before a LOAD, or a product still travelling through the skew
    // registers lands on top of the new bias. Inside a run WAIT and DRAIN give that time,
    // but a SOFT_RST in the middle of FEED followed straight away by a START used to reach
    // LOAD one cycle too early, corrupting PE(7,7) of the new run's first tile (found by
    // formal/accel_engine). CHECK now waits until the read pipeline and the array have
    // emptied. Outside that case the counter has long saturated and costs no cycles.
    // Reset counts as a feed: the array has no reset, so whatever a run interrupted by
    // reset left in it is still in flight (and at power-up it holds whatever it holds).
    localparam int QUIET_MAX = 63;
    logic [5:0] quiet_cnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)                 quiet_cnt <= '0;
        else if (feed)              quiet_cnt <= '0;
        else if (quiet_cnt != 6'(QUIET_MAX)) quiet_cnt <= quiet_cnt + 6'd1;
    end
    // BIAS spends COLS+1 more feed-free cycles before LOAD, so CHECK only needs the
    // rest of WAIT_CYC. A START soon after SOFT_RST (or reset) can add up to QUIET_MIN
    // cycles to RUN_CYCLES; any other START costs nothing.
    localparam int QUIET_MIN = (WAIT_CYC > COLS + 1) ? WAIT_CYC - COLS - 1 : 0;
    logic array_quiet;
    assign array_quiet = quiet_cnt >= 6'(QUIET_MIN);
    always_ff @(posedge clk) begin
        edge_act <= feed_sr[RD_LAT-2] ? lane_act : 64'd0;
        edge_wt  <= feed_sr[RD_LAT-2] ? lane_wt  : '0;
    end
    // PIPE: FIRST follows its read through the same RD_LAT stages to the array edge.
    // SOFT_RST drops any still on the way (one already in the array is harmless: the sums
    // it closes are never drained, and the next run's first FIRST restarts every PE)
    logic [RD_LAT-2:0] first_sr;
    logic              edge_first;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            first_sr   <= '0;
            edge_first <= 1'b0;
        end else if (abort) begin
            first_sr   <= '0;
            edge_first <= 1'b0;
        end else begin
            first_sr   <= (RD_LAT-1)'({first_sr, first_issue});
            edge_first <= first_sr[RD_LAT-2];
        end
    end

    if (BIG) begin : g_big_rd
        // stride, padding: 8 lane enables computed with the address, then carried along
        logic signed [10:0] yy, xb;
        logic [7:0] ok_d, ok_q [3];
        logic [63:0] act_lanes;
        logic [8*COLS-1:0] wt_q;
        logic        sq [3];
        assign yy = 11'($signed({1'b0, y, 2'b00}) >> (cfg_s2 ? 1 : 2)) + 11'(r) - (cfg_pad ? 11'sd1 : 11'sd0);
        assign xb = 11'($signed({1'b0, x0, 2'b00}) >> (cfg_s2 ? 1 : 2)) + 11'(s) - (cfg_pad ? 11'sd1 : 11'sd0);
        logic row_ok;
        assign row_ok = yy >= 0 && yy < $signed({3'b000, cfg_h});
        for (genvar i = 0; i < 8; i++) begin : g_ok
            logic signed [11:0] xx;
            assign xx = 12'(xb) + (cfg_s2 ? 12'(2 * i) : 12'(i));
            assign ok_d[i] = row_ok && xx >= 0 && xx < $signed({4'b0000, cfg_w});
        end
        always_ff @(posedge clk) begin
            act_rd_en   <= ZSKIP ? zp_rd   : feed;
            act_rd_addr <= ZSKIP ? zp_addr : act_addr_d;
            wt_rd_en    <= feed;
            wt_rd_addr  <= wt_addr_d;
            ok_q[0]     <= ok_d;
            ok_q[1]     <= ok_q[0];
            ok_q[2]     <= ok_q[1];
            wt_q        <= wt_rd_data;
        end
        always_comb begin
            for (int i = 0; i < 8; i++)
                act_lanes[8*i +: 8] = (ok_q[2][i]) ? act_rd_data[8*(cfg_s2 ? 2*i : i) +: 8] : 8'd0;
        end
        assign lane_act = ZSKIP ? zs_lane_act : act_lanes;
        assign lane_wt  = wt_q;
    end else begin : g_small_rd
        assign act_rd_en   = feed;
        assign act_rd_addr = act_addr_d;
        assign wt_rd_en    = feed;
        assign wt_rd_addr  = wt_addr_d;
        assign lane_act    = act_rd_data[63:0];
        assign lane_wt     = wt_rd_data;
    end

    logic signed [31:0] acc [N][COLS];      // PIPE=0: the sums; PIPE=1: the shadows
    if (PIPE) begin : g_pipe
        pe_array_pipe #(.N(N), .M(COLS)) u_array (
            .clk    (clk),
            .rst_n  (rst_n),
            .first  (edge_first),
            .bias   (bias_reg),
            .act    (edge_act),
            .wt     (edge_wt),
            .shadow (acc)
        );
    end else begin : g_load
        pe_array #(.N(N), .M(COLS)) u_array (
            .clk  (clk),
            .load (load),
            .bias (bias_reg),
            .act  (edge_act),
            .wt   (edge_wt),
            .acc  (acc)
        );
    end

    // ---- PIPE: the drain sequencer ---------------------------------------------------
    // A tile's parameters are captured when its own FIRST is issued (cur_*), copied to
    // prev_* there, and sent down the delay line with the NEXT FIRST, which is the one
    // that moves the tile's sums into the shadows. DL cycles later dl_v[DL-1] starts
    // the drain: kernel f is read N+1+f cycles after that FIRST reached the array.
    logic [ACT_AW-1:0] cur_addr;
    assign cur_addr = ACT_AW'(nt_out + 24'(out_tile));
    logic              have_prev;          // this run has fed a tile (cleared in CHECK)
    logic [ACT_AW-1:0] prev_addr;
    logic [3:0]        prev_vrows;
    logic [FB:0]       prev_vcols;
    logic [4:0]        prev_nt;
    logic              dl_v    [DL];
    logic [ACT_AW-1:0] dl_addr [DL];
    logic [3:0]        dl_vrows[DL];
    logic [FB:0]       dl_vcols[DL];
    logic [4:0]        dl_nt   [DL];
    logic              dr_active;
    logic [FB-1:0]     pf;                 // the kernel being drained
    logic [23:0]       p_drain_addr;
    logic [3:0]        d_vrows;
    logic [FB:0]       d_vcols;
    logic [4:0]        d_nt;
    logic              dl_any;             // a drain is on its way
    always_comb begin
        dl_any = 1'b0;
        for (int t = 0; t < DL; t++) if (dl_v[t]) dl_any = 1'b1;
    end

    if (PIPE) begin : g_drain_seq
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                for (int t = 0; t < DL; t++) dl_v[t] <= 1'b0;
                dr_active <= 1'b0;
            end else if (abort) begin
                for (int t = 0; t < DL; t++) dl_v[t] <= 1'b0;
                dr_active <= 1'b0;
            end else begin
                dl_v[0] <= first_issue && have_prev;
                for (int t = 1; t < DL; t++) dl_v[t] <= dl_v[t-1];
                if (dl_v[DL-1])                       dr_active <= 1'b1;
                else if (pf == FB'(COLS - 1))         dr_active <= 1'b0;
            end
        end
        always_ff @(posedge clk) begin
            dl_addr[0]  <= prev_addr;
            dl_vrows[0] <= prev_vrows;
            dl_vcols[0] <= prev_vcols;
            dl_nt[0]    <= prev_nt;
            for (int t = 1; t < DL; t++) begin
                dl_addr[t]  <= dl_addr[t-1];
                dl_vrows[t] <= dl_vrows[t-1];
                dl_vcols[t] <= dl_vcols[t-1];
                dl_nt[t]    <= dl_nt[t-1];
            end
            if (dl_v[DL-1]) begin
                pf           <= '0;
                p_drain_addr <= 24'(dl_addr[DL-1]);
                d_vrows    <= dl_vrows[DL-1];
                d_vcols    <= dl_vcols[DL-1];
                d_nt       <= dl_nt[DL-1];
            end else if (dr_active) begin
                pf           <= pf + 1'b1;
                p_drain_addr <= p_drain_addr + 24'(howo);
            end
        end
        always_ff @(posedge clk) begin
            if (first_issue && st == FEED) begin
                prev_addr  <= ZSKIP ? zc_addr  : cur_addr;
                prev_vrows <= ZSKIP ? zc_vrows : vrows;
                prev_vcols <= ZSKIP ? zc_vcols : vcols;
                prev_nt    <= nt;
            end
        end
    end else begin : g_no_drain_seq
        for (genvar t = 0; t < DL; t++) begin : g_dl
            assign dl_v[t] = 1'b0;
        end
        assign dr_active = 1'b0;
        assign pf        = '0;
        assign p_drain_addr = '0;
        assign d_vrows   = vrows;
        assign d_vcols   = vcols;
        assign d_nt      = nt;
    end

    // ---- drain + requant + writeback -------------------------------------------------
    logic               drain;
    logic [FB-1:0]      df;                // kernel (array column) being drained
    logic [23:0]        d_addr;
    assign df     = PIPE ? pf : f;
    assign d_addr = PIPE ? p_drain_addr : drain_addr;
    logic signed [31:0] drain_acc [N];
    always_comb begin
        for (int i = 0; i < N; i++) drain_acc[i] = acc[i][df];
    end
    assign drain = PIPE ? dr_active : (st == DRAIN);

    logic [N-1:0]       rq_v;
    logic signed [7:0]  rq_y [N];
    for (genvar i = 0; i < N; i++) begin : g_rq
        requant u_rq (
            .clk       (clk),
            .in_valid  (drain),
            .acc       (drain_acc[i]),
            .m         (cfg_m),
            .s         (cfg_s),
            .relu      (cfg_relu),
            .out_valid (rq_v[i]),
            .y         (rq_y[i])
        );
    end

    // sideband that travels alongside the requant pipeline
    logic        sb_we   [RQ_LAT];
    logic [ACT_AW-1:0] sb_addr [RQ_LAT];
    logic [7:0]  sb_mask [RQ_LAT];
    logic        drain_wr;
    assign drain_wr = drain && !cfg_raw && ((FB+1)'(df) < d_vcols);

    // SOFT_RST also empties the pipeline: BUSY drops at once, so the bus may own the
    // buffers on the very next cycle and a late write here would land on top of it
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int t = 0; t < RQ_LAT; t++) sb_we[t] <= 1'b0;
        end else if (abort) begin
            for (int t = 0; t < RQ_LAT; t++) sb_we[t] <= 1'b0;
        end else begin
            sb_we[0] <= drain_wr;
            for (int t = 1; t < RQ_LAT; t++) sb_we[t] <= sb_we[t-1];
        end
    end
    always_ff @(posedge clk) begin
        sb_addr[0] <= d_addr[ACT_AW-1:0];
        sb_mask[0] <= 8'((9'd1 << d_vrows) - 9'd1);
        for (int t = 1; t < RQ_LAT; t++) begin
            sb_addr[t] <= sb_addr[t-1];
            sb_mask[t] <= sb_mask[t-1];
        end
    end

    assign act_wr_en   = sb_we[RQ_LAT-1];
    assign act_wr_addr = sb_addr[RQ_LAT-1];
    assign act_wr_mask = sb_mask[RQ_LAT-1];
    logic [63:0] rq_all;
    always_comb begin
        for (int i = 0; i < N; i++) rq_all[8*i +: 8] = rq_y[i];
    end
    if (BIG) begin : g_big_wr
        always_ff @(posedge clk) act_wr_data <= rq_all;
    end else begin : g_small_wr
        assign act_wr_data = rq_all;
    end

    // raw mode: kernel f of tile nt, output position 0
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) score_we <= 1'b0;
        else        score_we <= drain && cfg_raw && ((FB+1)'(df) < d_vcols) && !abort;
    end
    always_ff @(posedge clk) begin
        score_idx  <= 4'(10'(d_nt) * 10'(COLS) + 10'(df));
        score_data <= acc[0][df];
    end

    // ---- bias read for a column tile ---------------------------------------------
    assign bias_rd_en   = (st == BIAS);
    assign bias_rd_addr = B_AW'(10'(cfg_b_base) + 10'(nt) * 10'(COLS) + 10'(bcnt));
    logic       bias_v;
    logic [FB-1:0] bias_j;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) bias_v <= 1'b0;
        else        bias_v <= (st == BIAS) && bcnt < (FB+1)'(COLS);
    end
    always_ff @(posedge clk) begin
        bias_j <= bcnt[FB-1:0];
        if (bias_v) bias_reg[bias_j] <= bias_rd_data;
    end

    // ---- control ---------------------------------------------------------------------
    function automatic logic [FB:0] minc(logic [8:0] v);
        return (v >= 9'(COLS)) ? (FB+1)'(COLS) : v[FB:0];
    endfunction
    function automatic logic [3:0] min8(logic [8:0] v);
        return (v >= 9'd8) ? 4'd8 : v[3:0];
    endfunction

    // the next tile: x0, then y, then nt. PIPE goes straight on to the tile's FEED (the
    // tile counters restart here, which LOAD does otherwise) and ends a run with PUSH
    task automatic next_tile();
        if (9'(x0) + 9'd8 < 9'(wo)) begin
            x0       <= x0 + 8'd8;
            in_tile  <= in_tile + (cfg_s2 ? 16'd16 : 16'd8);
            out_tile <= out_tile + 16'd8;
            vrows    <= min8(9'(wo) - 9'(x0) - 9'd8);
            st       <= PIPE ? FEED : LOAD;
        end else if (y != ho - 8'd1) begin
            y        <= y + 8'd1;
            x0       <= '0;
            in_row   <= in_row + 16'(w_step);
            in_tile  <= in_row + 16'(w_step) - (cfg_pad ? 16'd1 : 16'd0);
            out_row  <= out_row + 16'(wo);
            out_tile <= out_row + 16'(wo);
            vrows    <= min8({1'b0, wo});
            st       <= PIPE ? FEED : LOAD;
        end else if (6'(nt) != n_nt - 6'd1) begin
            nt      <= nt + 5'd1;
            wt_tile <= wt_tile + RD_AW'(k_len);
            wt_glob <= wt_glob + WB_AW'(k_len);
            nt_out  <= nt_out + 24'(howo) * 24'(COLS);
            bcnt    <= '0;
            st      <= BIAS;
        end else begin
            wcnt <= '0;
            st   <= PIPE ? PUSH : FLUSH;
        end
        if (PIPE) begin
            k <= '0; c <= '0; r <= '0; s <= '0;
            c_off <= '0; r_off <= '0;
        end
    endtask

    // WCACHE: ask for the tile's weights all through BIAS; the bias reads take COLS+1 cycles,
    // long enough for a block that is already on chip to be granted with no stall
    assign wreq      = WCACHE && st == BIAS;
    assign wreq_base = wt_glob;
    assign wreq_len  = k_len;
    assign wwait     = WCACHE && st == BIAS && bcnt == (FB+1)'(COLS) && !wgnt;
    assign wtake     = WCACHE && st == BIAS && bcnt == (FB+1)'(COLS) && wgnt;

    // ---- ZSKIP: row reader -> FIFO -> feeder (see the top of the file) ---------------
    localparam int ZD = 8;                 // FIFO entries; the reader's loop is 6 cycles
    if (ZSKIP && !(BIG && PIPE)) begin : g_zs_bad
        $error("accel_engine: ZSKIP needs BIG and PIPE");
    end
    if (ZSKIP) begin : g_zs
        // -- the reader's loop: tile (x0, y, nt as before), then c, r, s0 ----------------
        logic        p_run, p_endp;        // reading slots; the next issue is END
        logic [4:0]  p_nt;
        logic [7:0]  p_y, p_x0;
        logic [8:0]  p_c;
        logic [3:0]  p_r, p_s0;
        logic [15:0] p_in_tile, p_in_row, p_c_off;
        logic [11:0] p_r_off;
        logic [15:0] p_out_tile, p_out_row;
        logic [23:0] p_nt_out;
        logic [16:0] p_kb;                 // k of the slot's first cycle
        logic        p_first;
        logic [3:0]  p_vrows;
        logic [FB:0] p_vcols;
        logic [3:0]  step, p_n;            // cycles per slot: 3 (stride 1) or 2, fewer at the row end
        logic        p_last_s, p_last_r, p_last_c;
        logic [4:0]  z_used;               // FIFO entries plus slots in flight
        logic        z_pop, z_drop, z_push;
        logic        issue;
        assign step     = cfg_s2 ? 4'd2 : 4'd3;
        assign p_last_s = 5'(p_s0) + 5'(step) >= 5'(cfg_kw);
        assign p_n      = p_last_s ? cfg_kw - p_s0 : step;
        assign p_last_r = p_r == cfg_kh - 4'd1;
        assign p_last_c = p_c == cfg_c - 9'd1;
        assign issue    = p_run && z_used < 5'(ZD);
        assign zp_rd    = issue && !p_endp;
        assign zp_addr  = ACT_AW'(p_in_tile + p_c_off + 16'(p_r_off) + 16'(p_s0));

        // the lanes each of the slot's cycles may read: stride, padding, as g_big_rd
        logic signed [10:0] p_yy, p_xb;
        logic        p_row_ok;
        logic [7:0]  p_ok [3];
        assign p_yy = 11'($signed({1'b0, p_y, 2'b00}) >> (cfg_s2 ? 1 : 2)) + 11'(p_r) - (cfg_pad ? 11'sd1 : 11'sd0);
        assign p_xb = 11'($signed({1'b0, p_x0, 2'b00}) >> (cfg_s2 ? 1 : 2)) + 11'(p_s0) - (cfg_pad ? 11'sd1 : 11'sd0);
        assign p_row_ok = p_yy >= 0 && p_yy < $signed({3'b000, cfg_h});
        for (genvar j = 0; j < 3; j++) begin : g_okj
            for (genvar i = 0; i < 8; i++) begin : g_oki
                logic signed [11:0] xx;
                assign xx = 12'(p_xb) + 12'(j) + (cfg_s2 ? 12'(2 * i) : 12'(i));
                // and only the tile's valid rows: a lane past the end of the output row may
                // read real input bytes, which must not keep a cycle from being skipped
                assign p_ok[j][i] = p_row_ok && xx >= 0 && xx < $signed({4'b0000, cfg_w}) && 4'(i) < p_vrows;
            end
        end

        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                p_run  <= 1'b0;
                p_endp <= 1'b0;
            end else if (abort) begin
                p_run  <= 1'b0;
                p_endp <= 1'b0;
            end else if (zs_go) begin
                p_run  <= 1'b1;
                p_endp <= 1'b0;
            end else if (issue) begin
                if (p_endp) p_run <= 1'b0;
                else if (p_last_s && p_last_r && p_last_c && !(9'(p_x0) + 9'd8 < 9'(wo))
                         && p_y == ho - 8'd1 && 6'(p_nt) == n_nt - 6'd1)
                    p_endp <= 1'b1;
            end
        end
        always_ff @(posedge clk) begin
            if (zs_go) begin
                p_nt <= '0; p_y <= '0; p_x0 <= '0;
                p_c <= '0; p_r <= '0; p_s0 <= '0;
                p_c_off <= '0; p_r_off <= '0;
                p_in_row   <= cfg_pad ? -16'(cfg_w)        : '0;
                p_in_tile  <= cfg_pad ? -16'(cfg_w) - 16'd1 : '0;
                p_out_row  <= '0;
                p_out_tile <= '0;
                p_nt_out   <= '0;
                p_kb       <= '0;
                p_first    <= 1'b1;
                p_vrows    <= min8({1'b0, wo});
                p_vcols    <= minc(9'(cfg_cout));
            end else if (issue && !p_endp) begin
                p_first <= 1'b0;
                p_kb    <= p_kb + 17'(p_n);
                p_s0    <= p_s0 + step;
                if (p_last_s) begin
                    p_s0 <= '0;
                    if (p_last_r) begin
                        p_r     <= '0;
                        p_r_off <= '0;
                        p_c     <= p_c + 9'd1;
                        p_c_off <= p_c_off + hw;
                    end else begin
                        p_r     <= p_r + 4'd1;
                        p_r_off <= p_r_off + 12'(cfg_w);
                    end
                end
                if (p_last_s && p_last_r && p_last_c) begin      // the next tile
                    p_c <= '0; p_c_off <= '0; p_kb <= '0;
                    p_first <= 1'b1;
                    if (9'(p_x0) + 9'd8 < 9'(wo)) begin
                        p_x0       <= p_x0 + 8'd8;
                        p_in_tile  <= p_in_tile + (cfg_s2 ? 16'd16 : 16'd8);
                        p_out_tile <= p_out_tile + 16'd8;
                        p_vrows    <= min8(9'(wo) - 9'(p_x0) - 9'd8);
                    end else begin
                        p_x0    <= '0;
                        p_vrows <= min8({1'b0, wo});
                        if (p_y != ho - 8'd1) begin
                            p_y        <= p_y + 8'd1;
                            p_in_row   <= p_in_row + 16'(w_step);
                            p_in_tile  <= p_in_row + 16'(w_step) - (cfg_pad ? 16'd1 : 16'd0);
                            p_out_row  <= p_out_row + 16'(wo);
                            p_out_tile <= p_out_row + 16'(wo);
                        end else begin
                            p_nt       <= p_nt + 5'd1;
                            p_y        <= '0;
                            p_in_row   <= cfg_pad ? -16'(cfg_w)        : '0;
                            p_in_tile  <= cfg_pad ? -16'(cfg_w) - 16'd1 : '0;
                            p_out_row  <= '0;
                            p_out_tile <= '0;
                            p_nt_out   <= p_nt_out + 24'(howo) * 24'(COLS);
                            p_vcols    <= minc(9'(cfg_cout) - 9'((10'(p_nt) + 10'd1) * 10'(COLS)));
                        end
                    end
                end
            end
        end

        // -- the slot's way to the FIFO: 3 stages to the read data, 1 to cut and test -----
        typedef struct packed {
            logic              last_end;   // END
            logic              first;
            logic [16:0]       kb;
            logic [1:0]        n;
            logic [2:0][7:0]   ok;
            logic [ACT_AW-1:0] addr;
            logic [3:0]        vrows;
            logic [FB:0]       vcols;
            logic [4:0]        nt;
        } slot_t;
        logic  sv [3];
        slot_t sm [3];
        slot_t sm_d;
        always_comb begin
            sm_d.last_end = p_endp;
            sm_d.first    = p_first;
            sm_d.kb       = p_kb;
            sm_d.n        = 2'(p_n);
            for (int j = 0; j < 3; j++) sm_d.ok[j] = p_ok[j];
            sm_d.addr     = ACT_AW'(p_nt_out + 24'(p_out_tile));
            sm_d.vrows    = p_vrows;
            sm_d.vcols    = p_vcols;
            sm_d.nt       = p_nt;
        end
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                for (int t = 0; t < 3; t++) sv[t] <= 1'b0;
            end else if (abort) begin
                for (int t = 0; t < 3; t++) sv[t] <= 1'b0;
            end else begin
                sv[0] <= issue;
                sv[1] <= sv[0];
                sv[2] <= sv[1];
            end
        end
        always_ff @(posedge clk) begin
            sm[0] <= sm_d;
            sm[1] <= sm[0];
            sm[2] <= sm[1];
        end
        // sm[2] meets its 16 bytes: cut out each cycle's 8 lanes and test them
        logic [2:0][63:0] cut;
        logic [2:0]       cut_nz;
        always_comb begin
            for (int j = 0; j < 3; j++) begin
                for (int i = 0; i < 8; i++)
                    cut[j][8*i +: 8] = sm[2].ok[j][i] ? act_rd_data[8*(cfg_s2 ? j + 2*i : j + i) +: 8] : 8'd0;
                cut_nz[j] = 2'(j) < sm[2].n && (!cfg_zs || cut[j] != 64'd0);
            end
        end
        logic             s4v;
        slot_t            s4m;
        logic [2:0][63:0] s4l;
        logic [2:0]       s4nz;
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n)     s4v <= 1'b0;
            else if (abort) s4v <= 1'b0;
            else            s4v <= sv[2];
        end
        always_ff @(posedge clk) begin
            s4m  <= sm[2];
            s4l  <= cut;
            s4nz <= sm[2].last_end ? 3'd0 : cut_nz;
        end
        // kept: END, a tile's first slot, or any non-zero cycle
        assign z_push = s4v && (s4m.last_end || s4m.first || s4nz != 3'd0);
        assign z_drop = s4v && !z_push;

        // -- the FIFO ----------------------------------------------------------------------
        slot_t            f_m  [ZD];
        logic [2:0][63:0] f_l  [ZD];
        logic [2:0]       f_nz [ZD];
        logic [$clog2(ZD)-1:0] f_wr, f_rd;
        logic [$clog2(ZD):0]   f_cnt;
        always_ff @(posedge clk) begin
            if (z_push) begin
                f_m[f_wr]  <= s4m;
                f_l[f_wr]  <= s4l;
                f_nz[f_wr] <= s4nz;
            end
        end
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                f_wr <= '0; f_rd <= '0; f_cnt <= '0; z_used <= '0;
            end else if (abort || zs_go) begin
                f_wr <= '0; f_rd <= '0; f_cnt <= '0; z_used <= '0;
            end else begin
                if (z_push) f_wr <= f_wr + 1'b1;
                if (z_pop)  f_rd <= f_rd + 1'b1;
                f_cnt  <= f_cnt + ($clog2(ZD)+1)'(z_push) - ($clog2(ZD)+1)'(z_pop);
                z_used <= z_used + 5'(issue) - 5'(z_pop) - 5'(z_drop);
            end
        end

        // -- the feeder: one non-zero cycle of the head slot per cycle ------------------
        logic        hv;
        slot_t       h;
        logic [2:0]  done_m, rem, pick, rest;
        logic [1:0]  j;
        logic        tile_start, may;
        logic [6:0]  pcnt;                  // cycles since the last FIRST, saturating
        assign hv   = f_cnt != '0;
        assign h    = f_m[f_rd];
        assign rem  = f_nz[f_rd] & ~done_m;
        assign j    = rem[0] ? 2'd0 : rem[1] ? 2'd1 : rem[2] ? 2'd2 : 2'd0;
        assign pick = rem == 3'd0 ? 3'd0 : 3'(1) << j;
        assign rest = rem & ~pick;
        assign tile_start = h.first && done_m == 3'd0;
        assign may  = !have_prev || pcnt >= 7'(P_MIN);
        assign zc_push  = st == FEED && hv && h.last_end && may;
        assign zc_bias  = st == FEED && hv && !h.last_end && tile_start && h.nt != nt && may;
        assign zc_feed  = st == FEED && hv && !h.last_end && (!tile_start || (h.nt == nt && may));
        assign zc_first = zc_feed && tile_start;
        assign zc_k     = h.kb + 17'(j);
        assign zc_lanes = rem == 3'd0 ? 64'd0 : f_l[f_rd][j];   // an all-zero first slot: one zero cycle
        assign zc_addr  = h.addr;
        assign zc_vrows = h.vrows;
        assign zc_vcols = h.vcols;
        assign z_pop    = zc_push || (zc_feed && rest == 3'd0);
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                done_m <= '0;
                pcnt   <= '0;
            end else if (abort || zs_go) begin
                done_m <= '0;
                pcnt   <= '0;
            end else begin
                if (z_pop)        done_m <= '0;
                else if (zc_feed) done_m <= done_m | pick;
                if (first_issue)  pcnt <= 7'd1;
                else if (pcnt != 7'h7F) pcnt <= pcnt + 7'd1;
            end
        end

        // the lanes wait for their weights: issue -> weight address register -> RAM -> wt_q
        logic [63:0] ld [3];
        always_ff @(posedge clk) begin
            ld[0] <= zc_feed ? zc_lanes : 64'd0;
            ld[1] <= ld[0];
            ld[2] <= ld[1];
        end
        assign zs_lane_act = ld[2];
    end else begin : g_no_zs
        assign zc_feed = 1'b0;  assign zc_first = 1'b0;
        assign zc_bias = 1'b0;  assign zc_push  = 1'b0;
        assign zc_k = '0;       assign zc_lanes = '0;
        assign zc_addr = '0;    assign zc_vrows = '0;   assign zc_vcols = '0;
        assign zp_rd = 1'b0;    assign zp_addr = '0;
        assign zs_lane_act = '0;
    end

    assign load = (st == LOAD);
    assign busy = (st != IDLE);
    assign first_issue = PIPE && ((ZSKIP ? zc_first : (st == FEED && k == '0)) || st == PUSH);
    assign zs_go = st == CHECK && !bad && array_quiet;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st   <= IDLE;
            done <= 1'b0;
            err  <= 1'b0;
        end else begin
            done <= 1'b0;
            if (abort) begin
                st  <= IDLE;
                err <= 1'b0;
            end else case (st)
            IDLE: if (start) begin
                err  <= 1'b0;
                ho   <= 8'(((9'(cfg_h) + (cfg_pad ? 9'd2 : 9'd0) - 9'(cfg_kh)) >> cfg_s2) + 9'd1);
                wo   <= 8'(((9'(cfg_w) + (cfg_pad ? 9'd2 : 9'd0) - 9'(cfg_kw)) >> cfg_s2) + 9'd1);
                pad2 <= cfg_pad ? 2'd2 : 2'd0;
                w_step <= cfg_s2 ? {cfg_w, 1'b0} : {1'b0, cfg_w};
                hw   <= cfg_h * cfg_w;
                khkw <= cfg_kh * cfg_kw;
                n_nt <= 6'(((24'(cfg_cout) + 24'(COLS - 1)) * 24'(RECIP)) >> 16);
                st   <= CFG1;
            end
            CFG1: begin
                howo     <= ho * wo;
                k_len    <= 17'(cfg_c) * 17'(khkw);
                in_bytes <= 24'(cfg_c) * 24'(hw);
                b_end    <= 10'(cfg_b_base) + 10'(n_nt) * 10'(COLS);
                p_len    <= (17'(cfg_c) * 17'(khkw) > 17'(P_MIN)) ? 17'(cfg_c) * 17'(khkw) : 17'(P_MIN);
                st       <= CFG2;
            end
            CFG2: begin
                k_last    <= k_len - 17'd1;
                p_last    <= p_len - 17'd1;
                out_bytes <= 24'(howo) * 24'(cfg_cout);
                w_end     <= 23'(cfg_w_base) + 23'(k_len) * 23'(n_nt);
                st        <= CFG3;
            end
            CFG3: begin
                bad <= cfg_kh == 4'd0 || cfg_kw == 4'd0 || cfg_c == 9'd0 || cfg_cout == 8'd0
                    || 9'(cfg_kh) > 9'(cfg_h) + 9'(pad2) || 9'(cfg_kw) > 9'(cfg_w) + 9'(pad2)
                    || (cfg_pad && (cfg_kh != 4'd3 || cfg_kw != 4'd3))
                    || in_bytes > 24'(1 << ACT_AW)
                    || w_end > 23'(WB_DEPTH) || b_end > 10'(1 << B_AW)
                    || (WCACHE && k_len > 17'(WDEPTH))
                    || (!cfg_raw && (cfg_in_buf == cfg_out_buf || out_bytes > 24'(1 << ACT_AW)))
                    || ( cfg_raw && (howo != 16'd1 || cfg_cout > 8'd16));
                st  <= CHECK;
            end
            CHECK: begin
                if (bad) begin
                    err  <= 1'b1;
                    done <= 1'b1;
                    st   <= IDLE;
                end else if (array_quiet) begin   // else wait here, see quiet_cnt
                    nt      <= '0;
                    wt_tile <= RD_AW'(cfg_w_base);
                    wt_glob <= cfg_w_base;
                    nt_out  <= '0;
                    bcnt    <= '0;
                    have_prev <= 1'b0;
                    st      <= BIAS;
                end
            end
            BIAS: begin                  // issue COLS reads, the next cycle lands the last
                if (!wwait) bcnt <= bcnt + 1'b1;
                if (wtake) wt_tile <= wgnt_addr;
                if (bcnt == (FB+1)'(COLS) && !wwait) begin
                    y        <= '0;
                    x0       <= '0;
                    in_row   <= cfg_pad ? -16'(cfg_w)        : '0;
                    in_tile  <= cfg_pad ? -16'(cfg_w) - 16'd1 : '0;
                    out_row  <= '0;
                    out_tile <= '0;
                    vcols    <= minc(9'(cfg_cout) - 9'(10'(nt) * 10'(COLS)));
                    vrows    <= min8({1'b0, wo});
                    st       <= ZSKIP ? FEED : LOAD;
                end
            end
            LOAD: begin
                k <= '0; c <= '0; r <= '0; s <= '0;
                c_off <= '0; r_off <= '0;
                st <= FEED;
            end
            FEED: if (ZSKIP) begin
                // the feeder: zc_* come from the FIFO head (g_zs)
                if (zc_first) have_prev <= 1'b1;
                if (zc_push) begin
                    wcnt <= '0;
                    st   <= PUSH;
                end else if (zc_bias) begin
                    nt      <= nt + 5'd1;
                    wt_tile <= wt_tile + RD_AW'(k_len);
                    wt_glob <= wt_glob + WB_AW'(k_len);
                    bcnt    <= '0;
                    st      <= BIAS;
                end
            end else begin
                if (PIPE && k == '0) have_prev <= 1'b1;
                k <= k + 17'd1;
                if (s == cfg_kw - 4'd1) begin
                    s <= '0;
                    if (r == cfg_kh - 4'd1) begin
                        r     <= '0;
                        r_off <= '0;
                        c     <= c + 9'd1;
                        c_off <= c_off + hw;
                    end else begin
                        r     <= r + 4'd1;
                        r_off <= r_off + 12'(cfg_w);
                    end
                end else begin
                    s <= s + 4'd1;
                end
                // after the counter updates above, so next_tile()'s restart wins
                if (k == k_last) begin
                    wcnt <= '0;
                    if (!PIPE)               st <= WAIT;
                    else if (p_len != k_len) st <= PAD;
                    else                     next_tile();
                end
            end
            WAIT: begin
                wcnt <= wcnt + 6'd1;
                if (wcnt == 6'(WAIT_CYC - 1)) begin
                    f          <= '0;
                    drain_addr <= nt_out + 24'(out_tile);
                    st         <= DRAIN;
                end
            end
            DRAIN: begin
                f          <= f + 1'b1;
                drain_addr <= drain_addr + 24'(howo);
                if (f == FB'(COLS - 1)) next_tile();
            end
            PAD: begin                   // PIPE, K < P_MIN: zeros until the period is up
                k <= k + 17'd1;
                if (k == p_last) next_tile();
            end
            PUSH: begin                  // PIPE: a FIRST with no data closes the last tile
                wcnt <= '0;
                st   <= FLUSH;
            end
            FLUSH: begin                 // let the last writes leave the requant pipeline
                wcnt <= (dl_any || dr_active) ? 6'd0 : wcnt + 6'd1;   // PIPE: and the drain
                if (wcnt == 6'(RQ_LAT + 1)) begin
                    done <= 1'b1;
                    st   <= IDLE;
                end
            end
            default: st <= IDLE;
            endcase
        end
    end
endmodule

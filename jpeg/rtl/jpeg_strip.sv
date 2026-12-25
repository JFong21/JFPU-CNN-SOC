// The encoder's front end: RGB565 pixels in raster order -> YCbCr -> a two-slot strip buffer
// (16 lines each, the height of one row of 4:2:0 MCUs) -> 8x8 blocks of level-shifted samples
// in MCU order, 64 samples on 64 back-to-back clocks per block, for jpeg_dct.
//
// Writer (pixel side, can't be stalled: a camera doesn't wait). px_sof marks a frame's first
// pixel, px_sol each line's first pixel (px_sof implies px_sol). Pixels past the frame's width
// in a line, or past its height, are dropped. A frame is taken at px_sof only if a slot is free
// and the strip queue has room; otherwise it is skipped whole (skipped counts it). Each slot
// holds Y (one byte a pixel) and, per chroma component, the sum of each horizontal pixel pair
// (9 bits), lines kept apart by parity so the reader can add two lines in one read. When a
// strip's last pixel is written, the slot is queued for the reader and stays busy until read.
// If the next strip's slot is still busy when its first pixel comes (the encoder is behind:
// the output is backed up), the rest of the frame is dropped and the reader is told to encode
// the missing strips from whatever the slot holds ("stale"), so every frame that was started
// still becomes a complete, decodable JPEG; stale counts such frames. A frame that ends early
// (a px_sof before its last pixel) is finished the same way.
//
// Reader: takes a queued strip, then for each MCU sends Y top-left, top-right, bottom-left,
// bottom-right, Cb, Cr. A block starts only when jpeg_dct says it can take one (take); then
// all 64 samples follow on consecutive clocks, 2 clocks after the reads. At each frame's first
// strip it queues the frame's {ts, q, w16, h16} on info_* for the packetizer.
module jpeg_strip #(
    parameter int MAX_W = 640,               // widest frame, a multiple of 16
    parameter int MAX_H = 480,               // tallest frame, a multiple of 16
    localparam int W16B = $clog2(MAX_W / 16 + 1),
    localparam int H16B = $clog2(MAX_H / 16 + 1)
)(
    input  logic                    clk,
    input  logic                    rst_n,
    // frame settings, taken at each accepted px_sof
    input  logic [W16B-1:0]         cfg_w16,     // width / 16, 1..MAX_W/16
    input  logic [H16B-1:0]         cfg_h16,     // height / 16, 1..MAX_H/16
    input  logic [6:0]              cfg_q,       // quality 1..99
    input  logic [31:0]             ts_in,       // a time stamp, carried to info_ts
    // pixels
    input  logic                    px_valid,
    input  logic                    px_sof,
    input  logic                    px_sol,
    input  logic [15:0]             px_data,     // RGB565
    // blocks to the DCT
    input  logic                    take,        // jpeg_dct can take a block now
    output logic                    blk_start,   // a block's reads start (take was seen)
    output logic                    smp_valid,
    output logic signed [8:0]       smp,
    output logic                    smp_first,   // with a block's first sample: the tags below
    output logic [1:0]              smp_comp,    // 0 Y, 1 Cb, 2 Cr
    output logic                    smp_ffirst,  // the frame's first block
    output logic                    smp_flast,   // the frame's last block
    output logic [6:0]              smp_q,
    // one entry per frame, at its first strip
    output logic                    info_valid,
    input  logic                    info_ready,
    output logic [31:0]             info_ts,
    output logic [6:0]              info_q,
    output logic [W16B-1:0]         info_w16,
    output logic [H16B-1:0]         info_h16,
    // counters
    output logic [15:0]             n_frames,    // frames taken
    output logic [15:0]             n_skipped,   // frames skipped whole
    output logic [15:0]             n_stale      // frames finished with stale strips
);
    localparam int XB    = $clog2(MAX_W);
    localparam int YDEP  = 2 * 16 * MAX_W;
    localparam int CDEP  = 8 * MAX_W;          // 2 slots x 8 line pairs x MAX_W/2 pixel pairs
    localparam int YAB   = $clog2(YDEP);
    localparam int CAB   = $clog2(CDEP);

    // ---- colour conversion, 2 clocks ------------------------------------------------------------
    logic        v1, sof1, sol1, v2, sof2, sol2;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [15:0] y_acc;                        // at most 256 * 255 + 128; Y is [15:8]
    /* verilator lint_on UNUSEDSIGNAL */
    logic signed [17:0] cb_acc, cr_acc;
    logic [7:0]  y2, cb2, cr2;
    function automatic logic [7:0] clamp8(input logic signed [17:0] a);
        logic signed [17:0] t;
        t = (a >>> 8) + 18'sd128;
        if (t < 0)        return 8'd0;
        else if (t > 255) return 8'd255;
        else              return t[7:0];
    endfunction
    always_ff @(posedge clk) begin
        logic [7:0] r8, g8, b8;
        r8 = {px_data[15:11], px_data[15:13]};
        g8 = {px_data[10:5], px_data[10:9]};
        b8 = {px_data[4:0], px_data[4:2]};
        y_acc  <= 16'd77 * r8 + 16'd150 * g8 + 16'd29 * b8 + 16'd128;
        cb_acc <= -18'sd43 * $signed({1'b0, r8}) - 18'sd85 * $signed({1'b0, g8})
                  + 18'sd128 * $signed({1'b0, b8}) + 18'sd128;
        cr_acc <= 18'sd128 * $signed({1'b0, r8}) - 18'sd107 * $signed({1'b0, g8})
                  - 18'sd21 * $signed({1'b0, b8}) + 18'sd128;
        y2  <= y_acc[15:8];
        cb2 <= clamp8(cb_acc);
        cr2 <= clamp8(cr_acc);
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v1 <= 1'b0; sof1 <= 1'b0; sol1 <= 1'b0; v2 <= 1'b0; sof2 <= 1'b0; sol2 <= 1'b0;
        end else begin
            v1 <= px_valid; sof1 <= px_valid && px_sof; sol1 <= px_valid && (px_sol || px_sof);
            v2 <= v1;       sof2 <= sof1;               sol2 <= sol1;
        end
    end

    // ---- strip queue ---------------------------------------------------------------------------
    typedef struct packed {
        logic [31:0]     ts;
        logic [6:0]      q;
        logic [W16B-1:0] w16;
        logic [H16B-1:0] h16;
        logic            slot;
        logic            stale;
        logic [H16B-1:0] count;              // strips (1 unless stale)
        logic            first;              // holds the frame's first strip
        logic            last;               // holds the frame's last strip
    } desc_t;
    desc_t       q_din, q_dout;
    logic        q_wr, q_rd, q_valid;
    /* verilator lint_off UNUSEDSIGNAL */
    logic        q_full;                     // can't happen: a frame is taken only with room
    /* verilator lint_on UNUSEDSIGNAL */
    logic [2:0]  q_count;
    jpeg_fifo #(.W ($bits(desc_t)), .DEPTH (4)) u_q (
        .clk, .rst_n, .wr (q_wr), .din (q_din), .full (q_full),
        .rd (q_rd), .valid (q_valid), .dout (q_dout), .count (q_count)
    );

    // ---- strip buffer --------------------------------------------------------------------------
    logic [7:0]  ymem [YDEP];
    logic [17:0] cmem_e [CDEP];               // even lines: {Cb pair sum, Cr pair sum}
    logic [17:0] cmem_o [CDEP];               // odd lines
    logic            y_we, c_we, c_odd;
    logic [YAB-1:0]  y_wa, y_ra;
    logic [CAB-1:0]  c_wa, c_ra;
    logic [7:0]      y_wd, y_rd;
    logic [17:0]     c_wd, ce_rd, co_rd;
    always_ff @(posedge clk) begin
        if (y_we) ymem[y_wa] <= y_wd;
        if (c_we && !c_odd) cmem_e[c_wa] <= c_wd;
        if (c_we &&  c_odd) cmem_o[c_wa] <= c_wd;
        y_rd  <= ymem[y_ra];
        ce_rd <= cmem_e[c_ra];
        co_rd <= cmem_o[c_ra];
    end

    // ---- writer --------------------------------------------------------------------------------
    // One pixel a clock at most, all decisions in one place: the next state is worked out in
    // full below (n_*), then registered. At most one queue push a clock.
    typedef enum logic [1:0] {W_IDLE, W_RUN, W_DONE} wst_t;
    wst_t            wst, n_wst;
    logic [1:0]      busy, busy_now;          // slot queued or being read
    logic            busy_clr;                // from the reader: it has read a strip
    logic            busy_clr_slot;
    logic            ws, n_ws;                // slot of the strip being written
    logic [XB:0]     x, n_x;                  // next pixel in the line (stops past the width)
    logic [3:0]      line, n_line;            // line in the strip
    logic [H16B-1:0] strip, n_strip;          // strip in the frame (the next one once closed)
    logic            closed, n_closed;        // that strip is queued: wait for the next line
    logic            ffirst, n_ffirst;        // the frame's first strip isn't queued yet
    logic [31:0]     f_ts;
    logic [6:0]      f_q;
    logic [W16B-1:0] f_w16, wid16;
    logic [H16B-1:0] f_h16;
    logic [7:0]      cb_prev, cr_prev;
    logic            wr_px, accept, skip, stale_end;
    logic [XB:0]     wx;
    logic [3:0]      wline;
    logic            wslot;

    assign busy_now = busy & ~(busy_clr ? (2'b01 << busy_clr_slot) : 2'b00);

    always_comb begin
        n_wst = wst; n_ws = ws; n_x = x; n_line = line; n_strip = strip; n_closed = closed;
        n_ffirst = ffirst;
        wr_px = 1'b0; accept = 1'b0; skip = 1'b0; stale_end = 1'b0;
        wx = x; wline = line; wslot = ws; wid16 = f_w16;
        q_wr  = 1'b0;
        q_din = '{ts: f_ts, q: f_q, w16: f_w16, h16: f_h16, slot: ws, stale: 1'b0, count: 1,
                  first: ffirst, last: 1'b0};
        if (v2 && sof2) begin
            if (wst == W_RUN) begin                          // the old frame ends early
                q_wr = 1'b1; q_din.stale = 1'b1; q_din.count = f_h16 - strip; q_din.last = 1'b1;
                stale_end = 1'b1;
            end
            if (busy_now != 2'b11 && 32'(q_count) + 32'(q_wr) <= 1) begin
                accept = 1'b1;
                n_wst = W_RUN; n_strip = '0; n_closed = 1'b0; n_ffirst = 1'b1;
                wslot = busy_now[ws] ? !ws : ws;
                wx = '0; wline = '0; wid16 = cfg_w16; wr_px = 1'b1;
            end else begin
                skip  = 1'b1;
                n_wst = W_DONE;
            end
        end else if (v2 && wst == W_RUN) begin
            if (sol2) begin
                wx = '0;
                if (closed) begin                            // the next strip's first line
                    if (busy_now[ws]) begin
                        q_wr = 1'b1; q_din.stale = 1'b1; q_din.count = f_h16 - strip; q_din.last = 1'b1;
                        stale_end = 1'b1; n_wst = W_DONE;
                    end else begin
                        wline = '0; n_closed = 1'b0; wr_px = 1'b1;
                    end
                end else if (line == 4'd15) begin            // line 15 was short: queue its strip now
                    if (strip == f_h16 - 1'b1) begin
                        q_wr = 1'b1; q_din.last = 1'b1; n_ffirst = 1'b0; n_wst = W_DONE;
                    end else if (busy_now[!ws]) begin        // ...and the next slot is busy
                        q_wr = 1'b1; q_din.stale = 1'b1; q_din.count = f_h16 - strip; q_din.last = 1'b1;
                        stale_end = 1'b1; n_wst = W_DONE;
                    end else begin
                        q_wr = 1'b1; n_ffirst = 1'b0;
                        n_strip = strip + 1'b1; wslot = !ws; wline = '0; wr_px = 1'b1;
                    end
                end else begin
                    wline = line + 4'd1; wr_px = 1'b1;
                end
            end else begin
                wr_px = !closed;
            end
        end
        wr_px = wr_px && wx < (XB+1)'({wid16, 4'b0});
        if (wr_px) begin
            n_x = wx + 1'b1; n_line = wline; n_ws = wslot;
            if (wx == (XB+1)'({wid16, 4'b0}) - 1'b1 && wline == 4'd15) begin   // the strip is full
                q_wr = 1'b1; q_din.slot = wslot; q_din.first = n_ffirst;
                q_din.last = n_strip == f_h16 - 1'b1;
                n_ffirst = 1'b0;
                if (n_strip == f_h16 - 1'b1) n_wst = W_DONE;
                else begin n_strip = n_strip + 1'b1; n_ws = !wslot; n_closed = 1'b1; end
            end
        end
    end

    // memory writes
    always_comb begin
        y_we  = wr_px;
        y_wa  = YAB'(32'(wslot) * 16 * MAX_W + 32'(wline) * MAX_W + 32'(wx));
        y_wd  = y2;
        c_we  = wr_px && wx[0];
        c_odd = wline[0];
        c_wa  = CAB'(32'(wslot) * 8 * (MAX_W / 2) + 32'(wline[3:1]) * (MAX_W / 2) + 32'(wx[XB:1]));
        c_wd  = {9'(cb_prev) + 9'(cb2), 9'(cr_prev) + 9'(cr2)};
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wst <= W_IDLE; busy <= '0; ws <= 1'b0; x <= '0; line <= '0; strip <= '0;
            closed <= 1'b0; ffirst <= 1'b0; f_ts <= '0; f_q <= 7'd50; f_w16 <= '0; f_h16 <= '0;
            cb_prev <= '0; cr_prev <= '0; n_frames <= '0; n_skipped <= '0; n_stale <= '0;
        end else begin
            wst <= n_wst; ws <= n_ws; x <= n_x; line <= n_line; strip <= n_strip;
            closed <= n_closed; ffirst <= n_ffirst;
            busy <= busy_now | ((q_wr && !q_din.stale) ? (2'b01 << q_din.slot) : 2'b00);
            if (accept) begin
                f_ts <= ts_in; f_q <= cfg_q; f_w16 <= cfg_w16; f_h16 <= cfg_h16;
                n_frames <= n_frames + 1'b1;
            end
            if (skip)      n_skipped <= n_skipped + 1'b1;
            if (stale_end) n_stale   <= n_stale + 1'b1;
            if (wr_px && !wx[0]) begin cb_prev <= cb2; cr_prev <= cr2; end
        end
    end

    // ---- reader --------------------------------------------------------------------------------
    typedef enum logic [1:0] {R_IDLE, R_INFO, R_RUN} rst_t;
    rst_t            rst_s;
    desc_t           d;
    logic [5:0]      ri;                      // sample in the block
    logic [2:0]      rb;                      // block in the MCU
    logic [W16B-1:0] rm;                      // MCU in the strip
    logic [H16B-1:0] rc;                      // strip in the descriptor
    logic            issuing;
    logic            info_wr, info_full;
    assign issuing = rst_s == R_RUN && (ri != 0 || take);
    assign q_rd    = rst_s == R_IDLE && q_valid;

    logic blk_end, mcu_end, strip_end;
    assign blk_end   = issuing && ri == 6'd63;
    assign mcu_end   = blk_end && rb == 3'd5;
    assign strip_end = mcu_end && rm == d.w16 - 1'b1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_s <= R_IDLE; d <= '0; ri <= '0; rb <= '0; rm <= '0; rc <= '0;
        end else begin
            case (rst_s)
                R_IDLE: if (q_valid) begin
                    d <= q_dout; ri <= '0; rb <= '0; rm <= '0; rc <= '0;
                    rst_s <= q_dout.first ? R_INFO : R_RUN;
                end
                R_INFO: if (!info_full) rst_s <= R_RUN;
                default: if (issuing) begin
                    ri <= ri + 1'b1;
                    if (blk_end) begin
                        rb <= (rb == 3'd5) ? 3'd0 : rb + 1'b1;
                        if (mcu_end) begin
                            rm <= (rm == d.w16 - 1'b1) ? '0 : rm + 1'b1;
                            if (strip_end) begin
                                rc <= rc + 1'b1;
                                if (rc == d.count - 1'b1) rst_s <= R_IDLE;
                            end
                        end
                    end
                end
            endcase
        end
    end
    assign busy_clr      = strip_end && !d.stale;
    assign busy_clr_slot = d.slot;
    assign info_wr       = rst_s == R_INFO && !info_full;
    assign blk_start     = issuing && ri == 6'd0;

    // read addresses
    always_comb begin
        y_ra = YAB'(32'(d.slot) * 16 * MAX_W + (32'(rb[2:1]) * 8 + 32'(ri[5:3])) * MAX_W
                    + 32'(rm) * 16 + 32'(rb[0]) * 8 + 32'(ri[2:0]));
        c_ra = CAB'(32'(d.slot) * 8 * (MAX_W / 2) + 32'(ri[5:3]) * (MAX_W / 2) + 32'(rm) * 8 + 32'(ri[2:0]));
    end

    // samples: RAM data the clock after the read, the sample the clock after that
    logic       p1_v, p1_first, p1_ff, p1_fl;
    logic [2:0] p1_b;
    logic [6:0] p1_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            p1_v <= 1'b0; smp_valid <= 1'b0;
        end else begin
            p1_v      <= issuing;
            smp_valid <= p1_v;
        end
    end
    always_ff @(posedge clk) begin
        logic [9:0] csum;
        p1_first <= ri == 6'd0;
        p1_b     <= rb;
        p1_q     <= d.q;
        p1_ff    <= d.first && rc == '0 && rm == '0 && rb == 3'd0;
        p1_fl    <= d.last && rc == d.count - 1'b1 && rm == d.w16 - 1'b1 && rb == 3'd5;
        csum = (p1_b == 3'd4) ? 10'(ce_rd[17:9]) + 10'(co_rd[17:9]) : 10'(ce_rd[8:0]) + 10'(co_rd[8:0]);
        if (p1_b < 3'd4) smp <= $signed({1'b0, y_rd}) - 9'sd128;
        else             smp <= $signed({1'b0, 8'((csum + 10'd2) >> 2)}) - 9'sd128;
        smp_first  <= p1_first;
        smp_comp   <= p1_b < 3'd4 ? 2'd0 : (p1_b == 3'd4 ? 2'd1 : 2'd2);
        smp_ffirst <= p1_ff;
        smp_flast  <= p1_fl;
        smp_q      <= p1_q;
    end

    // ---- frame info for the packetizer ---------------------------------------------------------
    logic [$bits(info_ts) + 7 + W16B + H16B - 1:0] info_d;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [3:0] info_cnt;
    /* verilator lint_on UNUSEDSIGNAL */
    jpeg_fifo #(.W ($bits(info_d)), .DEPTH (8)) u_info (
        .clk, .rst_n, .wr (info_wr), .din ({d.ts, d.q, d.w16, d.h16}), .full (info_full),
        .rd (info_ready), .valid (info_valid), .dout (info_d), .count (info_cnt)
    );
    assign {info_ts, info_q, info_w16, info_h16} = info_d;
endmodule

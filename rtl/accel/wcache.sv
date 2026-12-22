// Weight cache for the DDR2 build (accel_top WMEM = 1, guide 22): the accelerator's weights live
// in DDR2, and this keeps the ones the engine is using, and the ones it will use next, on chip.
//
// Why a stream buffer: a layer reads its weights one column tile (nt) at a time, the block of
// words W_BASE + nt*K .. +K-1, and reuses that block for every output tile of the nt. The
// detector's layers sit back to back in weight memory, so over a frame the engine walks the
// weights strictly in order, one block at a time, each block read hundreds of times before the
// next. That is a stream, so the cache is a ring of DEPTH words holding a window of it:
//
//        lo                         fptr          iptr          lo + DEPTH
//        |== block in use ==|.. arrived ..|.. on the way ..|..... free .....|
//
// lo is the first word of the block the engine took last; the filler keeps fetching the words
// after it, in order, until the ring is full (iptr = lo + DEPTH). Word w sits at w mod DEPTH,
// so a block may wrap around the end of the ring: the engine's address adder wraps with it.
// When the engine moves to the next block, lo moves up and frees the old block's space, and the
// filler runs ahead again. Every weight is fetched once per frame, and while a block runs (tens
// of thousands of cycles) the next DEPTH - K words arrive: a next block of up to DEPTH - K words
// is already there when it is asked for.
//
// Engine protocol (accel_engine WCACHE = 1), once per column tile, during its BIAS state:
//   req, req_base, req_len   the block it needs, held while it waits
//   gnt, gnt_addr            registered: every word of the block has arrived; its first word
//                            is at ring address gnt_addr (= req_base mod DEPTH)
//   take                     the engine took the grant and reads gnt_addr + k from now on
// A request the window can't reach (behind lo, as at the start of every frame, or too far ahead)
// is a miss: the in-flight reads are dropped and the window restarts at req_base. The cost is
// the DDR latency plus req_len words, once a frame.
//
// The same DDR port also carries
//   bus writes   the weight window: the four 32-bit lanes of a 128-bit word are gathered in a
//                line buffer (write combining) and go out as one masked DDR write when the
//                word changes, all 16 bytes are in, or IDLE_FLUSH cycles pass without a write.
//                Any write empties the ring (the bus may only write while the engine is idle),
//                and no fill is issued while a line is still waiting, so fills see every write
//   readback     rb_start/rb_addr fetch one word for the CPU (CSRs DDR_RADDR, DDR_RDATA*)
// in issue order (the MIG is set to strict ordering), so a read always sees the writes before
// it. Priority: writes, readback, fills.
module wcache #(
    parameter int AW      = 14,              // weight word address bits (the engine's W_BASE space)
    parameter int DAW     = 23,              // DDR word address bits (readback reaches all of DDR)
    parameter int DEPTH   = 2048,            // ring words, a power of 2 >= every layer's K
    parameter int CREDITS = 32,              // reads in flight at most: ddr_bridge RSP_DEPTH
    parameter int IDLE_FLUSH = 8,
    parameter int WQ      = 16,              // lines waiting for the DDR port (a power of 2)
    localparam int RW     = $clog2(DEPTH)
)(
    input  logic           clk,
    input  logic           rst_n,
    // engine
    input  logic           req,
    input  logic [AW-1:0]  req_base,
    input  logic [16:0]    req_len,
    output logic           gnt,
    output logic [RW-1:0]  gnt_addr,
    input  logic           take,
    input  logic           rd_en,
    input  logic [RW-1:0]  rd_addr,
    output logic [127:0]   rd_data,
    // bus writes to the weight window: word, 32-bit lane, data, byte selects
    input  logic           bw_en,
    input  logic [AW-1:0]  bw_word,
    input  logic [1:0]     bw_lane,
    input  logic [31:0]    bw_data,
    input  logic [3:0]     bw_sel,
    // CPU readback and status
    input  logic           rb_start,
    input  logic [DAW-1:0] rb_addr,
    output logic           rb_valid,
    output logic [127:0]   rb_data,
    output logic           wr_idle,          // every bus write has gone to the DDR port
    output logic           ovf,              // sticky: a bus write was dropped (DDR not ready)
    input  logic           ovf_clr,
    output logic           filling,
    output logic [31:0]    fill_words,       // words fetched into the ring since reset
    // DDR port (ddr_bridge)
    input  logic           link_rst_n,
    output logic           c_valid,
    input  logic           c_ready,
    output logic           c_we,
    output logic [DAW-1:0] c_addr,
    output logic [127:0]   c_wdata,
    output logic [15:0]    c_wbe,
    input  logic           r_valid,
    input  logic [127:0]   r_data
);
    localparam int CW = $clog2(CREDITS + 1);
    localparam int PW = AW + 2;              // pointer width: word addresses up to 2^AW + DEPTH
    logic lrst_n;
    assign lrst_n = rst_n && link_rst_n;

    // ---- the window ----------------------------------------------------------------------
    logic          act;                      // the window holds something (a miss started it)
    logic [PW-1:0] lo, fptr, iptr;
    logic [PW-1:0] b, e;                     // the request: [b, e)
    assign b = PW'(req_base);
    assign e = PW'(req_base) + PW'(req_len);
    logic has, will, miss;
    assign has  = act && b >= lo && e <= fptr;
    assign will = act && b >= lo && e <= lo + PW'(DEPTH);
    assign miss = req && !will;

    // ---- DDR port: writes, then readback, then fills -------------------------------------
    logic          ln_v;                     // the line being gathered
    // lines waiting to go out, oldest first. A queue, not one register: when the CPU starts
    // writing, the port may still have DDR reads queued ahead of the first line (the filler
    // runs ahead until the ring is full), and the CPU can store a new 16-byte word every 4
    // cycles. Sixteen lines cover that backlog; OVF says if it ever didn't.
    localparam int QW = $clog2(WQ);
    logic [AW-1:0] wq_word [WQ];
    logic [127:0]  wq_data [WQ];
    logic [15:0]   wq_be   [WQ];
    logic [QW-1:0] wq_h;
    logic [QW:0]   wq_n;
    logic          pw_v;
    logic [AW-1:0] pw_word;
    logic [127:0]  pw_data;
    logic [15:0]   pw_be;
    assign pw_v    = wq_n != '0;
    assign pw_word = wq_word[wq_h];
    assign pw_data = wq_data[wq_h];
    assign pw_be   = wq_be[wq_h];
    logic          rb_pend;
    logic [DAW-1:0] rb_a;
    logic [CW-1:0] inflight;
    logic          credit, fill_more;
    assign credit    = inflight < CW'(CREDITS);
    assign fill_more = act && iptr < lo + PW'(DEPTH) && iptr < PW'(1 << AW) && !ln_v;

    logic issue_w, issue_rb, issue_f;
    assign issue_w  = pw_v;
    // a readback waits for every gathered write to reach the DDR port first, or it could read
    // the word from before a write still sitting in the line register
    assign issue_rb = !pw_v && !ln_v && rb_pend && credit;
    assign issue_f  = !pw_v && !rb_pend && fill_more && credit;
    assign c_valid  = issue_w || issue_rb || issue_f;
    assign c_we     = issue_w;
    assign c_addr   = issue_w  ? DAW'(pw_word)
                    : issue_rb ? rb_a
                    :            DAW'(iptr);
    assign c_wdata  = pw_data;
    assign c_wbe    = pw_be;
    logic fire_f, fire_rb, fire_w;
    assign fire_w  = issue_w  && c_ready;
    assign fire_rb = issue_rb && c_ready;
    assign fire_f  = issue_f  && c_ready;

    // the reads in flight, oldest first (DDR answers in order): for each, readback or fill, and
    // live. A restart (miss, bus write, new readback) marks every older read of its kind dead, so
    // its word is dropped when it comes back, however many restarts happen meanwhile.
    localparam int TD = 1 << $clog2(CREDITS);
    logic [TD-1:0] tq_rb, tq_live;
    logic [$clog2(TD)-1:0] tq_h, tq_t;
    logic        kill_f, kill_rb;
    logic        r_any, r_fill, r_rb;
    assign r_any  = r_valid && inflight != '0;
    assign r_rb   = r_any &&  tq_rb[tq_h] && tq_live[tq_h];
    assign r_fill = r_any && !tq_rb[tq_h] && tq_live[tq_h] && act;

    // ---- ring RAM: port A written by arriving words, port B read by the engine ---------------
    tdp_ram #(.WIDTH(128), .DEPTH(DEPTH)) u_ram (
        .clk     (clk),
        .a_en    (r_fill),
        .a_we    ({16{r_fill}}),
        .a_addr  (fptr[RW-1:0]),
        .a_wdata (r_data),
        .a_rdata (),
        .b_en    (rd_en),
        .b_we    ('0),
        .b_addr  (rd_addr),
        .b_wdata ('0),
        .b_rdata (rd_data)
    );

    // ---- write combining -------------------------------------------------------------------
    logic [AW-1:0] ln_word;
    logic [127:0]  ln_data;
    logic [15:0]   ln_be;
    logic [$clog2(IDLE_FLUSH+1)-1:0] ln_idle;
    logic [15:0]   bw_be16;
    logic [127:0]  bw_d128;
    assign bw_be16 = 16'(bw_sel) << (4 * bw_lane);
    assign bw_d128 = {4{bw_data}};
    assign wr_idle = !ln_v && !pw_v;

    logic          wq_push;
    logic [AW-1:0] wq_in_word;
    logic [127:0]  wq_in_data;
    logic [15:0]   wq_in_be;
    always_ff @(posedge clk) begin
        if (wq_push) begin
            wq_word[QW'(wq_h + wq_n[QW-1:0])] <= wq_in_word;
            wq_data[QW'(wq_h + wq_n[QW-1:0])] <= wq_in_data;
            wq_be  [QW'(wq_h + wq_n[QW-1:0])] <= wq_in_be;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ln_v <= 1'b0; wq_h <= '0; wq_n <= '0; ovf <= 1'b0; ln_idle <= '0;
        end else begin
            logic pw_free;
            pw_free = wq_n != (QW+1)'(WQ) || fire_w;
            wq_n <= wq_n + (QW+1)'(wq_push) - (QW+1)'(fire_w);
            if (fire_w) wq_h <= wq_h + 1'b1;
            if (ovf_clr) ovf <= 1'b0;
            if (bw_en) begin
                ln_idle <= '0;
                if (ln_v && bw_word != ln_word) begin
                    // a new word: the old line goes out first
                    if (pw_free) begin
                        ln_word <= bw_word; ln_be <= bw_be16;
                        for (int i = 0; i < 16; i++) if (bw_be16[i]) ln_data[8*i +: 8] <= bw_d128[8*i +: 8];
                    end else begin
                        ovf <= 1'b1;
                    end
                end else begin
                    ln_v    <= 1'b1;
                    ln_word <= bw_word;
                    ln_be   <= (ln_v ? ln_be : 16'd0) | bw_be16;
                    for (int i = 0; i < 16; i++) if (bw_be16[i]) ln_data[8*i +: 8] <= bw_d128[8*i +: 8];
                end
            end else if (ln_v) begin
                if (ln_idle != ($clog2(IDLE_FLUSH+1))'(IDLE_FLUSH)) ln_idle <= ln_idle + 1'b1;
                // all 16 bytes, or quiet for a while: hand the line to the port
                if ((ln_be == 16'hFFFF || ln_idle == ($clog2(IDLE_FLUSH+1))'(IDLE_FLUSH)) && pw_free)
                    ln_v <= 1'b0;
            end
        end
    end
    // the line goes into the queue: displaced by a new word, or complete / quiet
    always_comb begin
        logic pw_free;
        pw_free    = wq_n != (QW+1)'(WQ) || fire_w;
        wq_in_word = ln_word;
        wq_in_data = ln_data;
        wq_in_be   = ln_be;
        if (bw_en) wq_push = ln_v && bw_word != ln_word && pw_free;
        else       wq_push = ln_v && pw_free &&
                             (ln_be == 16'hFFFF || ln_idle == ($clog2(IDLE_FLUSH+1))'(IDLE_FLUSH));
    end

    // ---- readback ------------------------------------------------------------------------------
    always_ff @(posedge clk or negedge lrst_n) begin
        if (!lrst_n) begin
            rb_pend <= 1'b0; rb_valid <= 1'b0; rb_a <= '0;
        end else begin
            if (rb_start) begin
                rb_pend  <= 1'b1;
                rb_a     <= rb_addr;
                rb_valid <= 1'b0;
            end else if (fire_rb) begin
                rb_pend  <= 1'b0;
            end
            if (r_rb && !rb_start) rb_valid <= 1'b1;
        end
    end
    always_ff @(posedge clk) if (r_rb) rb_data <= r_data;

    // ---- reads in flight -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge lrst_n) begin
        if (!lrst_n) begin
            inflight <= '0; tq_h <= '0; tq_t <= '0; tq_rb <= '0; tq_live <= '0;
        end else begin
            logic [TD-1:0] rb_n, live_n;
            rb_n = tq_rb; live_n = tq_live;
            if (fire_rb || fire_f) begin    // a read issued in a restart's cycle is an old one
                rb_n[tq_t]   = fire_rb;
                live_n[tq_t] = 1'b1;
                tq_t <= tq_t + 1'b1;
            end
            if (kill_f)  live_n = live_n &  rb_n;
            if (kill_rb) live_n = live_n & ~rb_n;
            tq_rb   <= rb_n;
            tq_live <= live_n;
            if (r_any) tq_h <= tq_h + 1'b1;
            inflight <= inflight + CW'(fire_rb || fire_f) - CW'(r_any);
        end
    end

    // ---- the window: grant, miss, take ---------------------------------------------------------
    assign filling = fill_more;
    assign kill_f  = bw_en || miss;
    assign kill_rb = rb_start;

    always_ff @(posedge clk or negedge lrst_n) begin
        if (!lrst_n) begin
            act <= 1'b0; lo <= '0; fptr <= '0; iptr <= '0;
            gnt <= 1'b0; gnt_addr <= '0;
            fill_words <= '0;
        end else begin
            if (r_fill) begin
                fptr       <= fptr + 1'b1;
                fill_words <= fill_words + 32'd1;
            end
            if (fire_f) iptr <= iptr + 1'b1;

            // grant: registered, so it answers this cycle's request on the next
            gnt      <= req && has && !bw_en;
            gnt_addr <= req_base[RW-1:0];

            if (bw_en) begin
                act <= 1'b0;                 // the weights changed: forget the window
            end else if (miss) begin
                act  <= 1'b1;                // restart the window at the request
                lo   <= b;
                fptr <= b;
                iptr <= b;
                gnt  <= 1'b0;
            end else if (take) begin
                lo   <= b;                   // what came before this block is done with
            end
        end
    end

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (lrst_n && r_valid && inflight == '0)
            $error("wcache: DDR read data with no read in flight");
        if (lrst_n && take && !gnt)
            $error("wcache: take without a grant");
        if (lrst_n && req && 18'(req_len) > 18'(DEPTH))
            $error("wcache: a block of %0d words can't fit the %0d-word ring", req_len, DEPTH);
    end
`endif
endmodule

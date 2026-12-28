// CNN accelerator: CSR block, the four memories and the engine (spec 6).
// Five Wishbone slave ports, one per address window, each acking the next cycle.
// Port A of every memory belongs to the bus outright; port B to the engine.
//
// CSRs (word access only):
//   0x00 CTRL       W   [0] START, [1] SOFT_RST (write 1 to pulse). START is ignored
//                       while BUSY, and so is a config write; BUSY includes the cycle
//                       a START is in flight. Both bits at once: SOFT_RST only
//   0x04 STATUS     R   [0] BUSY, [1] DONE (sticky, cleared by START), [2] ERR
//   0x08 RUN_CYCLES R   cycles from START to DONE of the last run
//   0x10 SHAPE_IN   RW  [7:0] H_in, [15:8] W_in, [24:16] C_in
//   0x14 SHAPE_K    RW  [3:0] KH, [7:4] KW, [15:8] C_out
//   0x18 MODE       RW  [0] IN_BUF, [1] OUT_BUF, [2] OUT_RAW, BIG only: [3] stride 2, [4] pad 1,
//                       ZSKIP only: [5] skip feed cycles whose 8 activations are all zero
//   0x1C W_BASE     RW  [9:0], BIG [14:0]
//   0x20 B_BASE     RW  [5:0], BIG [8:0]
//   0x24 REQ_M      RW  [15:0]
//   0x28 REQ_CFG    RW  [4:0] S, [8] RELU
//   0x40-0x7C SCORE R   raw int32 results of an OUT_RAW run, kernel order
// A rejected config sets ERR together with DONE, so a DONE poll still ends.
// BUS_REG (BIG unless set): bus reads of the four memories are acked on the second cycle
// (registered read data, see act_buf); the core waits for them. The learning and language-model
// builds set it on the small accelerator, for 100 MHz (guide 58).
//
// WMEM = 1 (the DDR2 build, guide 22): no weight buffer. The weights are in DDR2, reached
// through the DDR port below (ddr_bridge.sv, then the MIG), and wcache.sv keeps the blocks the
// engine is using. The weight window then only takes writes, which go to DDR2 (16 bytes per
// DDR write, gathered by wcache); reads of it return 0. More CSRs:
//   0x80 DDR_STAT   R   [0] CALIB (DDR2 ready: wait for it before any weight write),
//                       [1] WR_IDLE (every window write has gone to the DDR port), [2] RB_VALID,
//                       [3] OVF (sticky: a window write was dropped), [4] FILLING,
//                       [31] PRESENT (this is the DDR2 build; the block RAM build reads 0)
//                   W   [3] write 1 to clear OVF
//   0x84 DDR_RADDR  RW  a write fetches DDR word [22:0] (16 bytes) into DDR_RDATA, RB_VALID when there
//   0x88 WSTALL     R   cycles the last run waited for weights (counted from START, like RUN_CYCLES)
//   0x8C WFILL      R   words fetched from DDR2 into the weight cache since reset
//   0x90-0x9C DDR_RDATA R  the fetched word, bits 31:0 first
module accel_top #(
    parameter        WEIGHT_INIT = "",
    parameter        BIAS_INIT   = "",
    parameter bit    BIG         = 0,       // 64 KB act buffers, 256 KB weights, stride + padding
    parameter int    COLS        = 8,       // array columns: kernels computed side by side
    parameter bit    PIPE        = BIG,     // pipelined array, tiles back to back (accel_engine)
    parameter bit    WMEM        = 0,       // 0: weights in block RAM; 1: in DDR2 (BIG only)
    parameter int    WDEPTH      = 2048,    // WMEM: weight cache ring, words (every K must fit)
    parameter bit    ZSKIP       = 0,       // zero skipping, MODE[5] (BIG and PIPE only, guide 30)
    parameter bit    SPEC_RD     = 0,       // the CPU may read the buffers speculatively (the
                                            // out-of-order CPU, guide 57): the BUSY check covers writes only
    parameter bit    BUS_REG     = BIG,     // bus reads of the memories registered, acked on the second cycle
    localparam int   DAW         = 23,      // WMEM: DDR word address bits (128 MB)
    localparam int   WB_DEPTH    = (BIG ? 32768 : 1024) * 8 / COLS,
    localparam int   ACT_AW      = BIG ? 16 : 13,
    localparam int   WB_AW       = $clog2(WB_DEPTH),
    localparam int   EB          = $clog2(COLS),   // a weight word sits at 2^EB bytes on the bus
    localparam int   B_AW        = BIG ? 9 : 6,
    localparam int   BANKS       = BIG ? 16 : 8,
    localparam int   RD_AW       = WMEM ? $clog2(WDEPTH) : WB_AW
)(
    input  logic        clk,
    input  logic        rst_n,
    // shared request fields
    input  logic        we,
    input  logic [31:0] adr,
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    // per-window strobes and responses
    input  logic        csr_stb,  output logic csr_ack,  output logic [31:0] csr_dat,
    input  logic        act0_stb, output logic act0_ack, output logic [31:0] act0_dat,
    input  logic        act1_stb, output logic act1_ack, output logic [31:0] act1_dat,
    input  logic        wbuf_stb, output logic wbuf_ack, output logic [31:0] wbuf_dat,
    input  logic        bias_stb, output logic bias_ack, output logic [31:0] bias_dat,
    output logic        busy,
    // WMEM: the DDR port (ddr_bridge's clk side); unused otherwise
    input  logic        ddr_link_rst_n,
    input  logic        ddr_calib,
    output logic        ddr_c_valid,
    input  logic        ddr_c_ready,
    output logic        ddr_c_we,
    output logic [DAW-1:0] ddr_c_addr,
    output logic [127:0] ddr_c_wdata,
    output logic [15:0] ddr_c_wbe,
    input  logic        ddr_r_valid,
    input  logic [127:0] ddr_r_data
);
    // ---- CSRs -----------------------------------------------------------------
    logic [31:0] shape_in, shape_k, mode, w_base, b_base, req_m, req_cfg;
    logic [31:0] run_cycles;
    logic        done_st, err_st;
    logic [31:0] score [16];
    logic        start, soft_rst;
    logic        eng_done, eng_err;
    logic        score_we;
    logic [3:0]  score_idx;
    logic [31:0] score_data;
    logic [5:0]  off;
    logic        csr_wr;
    logic        locked;
    // WMEM
    logic        rb_start, rb_valid, wr_idle, ovf, filling, eng_wwait;
    logic [DAW-1:0] rb_addr;
    logic [127:0] rb_data;
    logic [31:0] wstall, wfill;

    assign off    = adr[7:2];
    assign locked = busy || start;
    assign csr_wr = csr_stb && we;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            csr_ack  <= 1'b0;
            start    <= 1'b0;
            soft_rst <= 1'b0;
            shape_in <= '0; shape_k <= '0; mode <= '0; w_base <= '0;
            b_base   <= '0; req_m   <= '0; req_cfg <= '0;
            done_st  <= 1'b0;
            err_st   <= 1'b0;
            run_cycles <= '0;
            wstall   <= '0;
            rb_addr  <= '0;
        end else begin
            csr_ack  <= csr_stb;
            if (csr_wr && off == 6'h21) rb_addr <= DAW'(dat_w);
            // locked = busy || start: the cycle a START is in flight the engine is
            // still IDLE, but it is already committed to the config it is reading
            // a write with both bits set is a SOFT_RST only: the engine would drop the
            // START anyway (abort wins), and STATUS would then read neither BUSY nor DONE,
            // so a poll for DONE would never end (found by formal/accel_top)
            start    <= csr_wr && off == 6'h00 && dat_w[0] && !dat_w[1] && !locked;
            soft_rst <= csr_wr && off == 6'h00 && dat_w[1];
            if (csr_wr && !locked) begin
                case (off)
                    6'h04: shape_in <= dat_w;
                    6'h05: shape_k  <= dat_w;
                    6'h06: mode     <= dat_w;
                    6'h07: w_base   <= dat_w;
                    6'h08: b_base   <= dat_w;
                    6'h09: req_m    <= dat_w;
                    6'h0A: req_cfg  <= dat_w;
                    default: ;
                endcase
            end
            if (start) begin
                done_st    <= 1'b0;
                err_st     <= 1'b0;
                run_cycles <= '0;
                wstall     <= '0;
            end else if (busy) begin
                run_cycles <= run_cycles + 32'd1;
                if (eng_wwait) wstall <= wstall + 32'd1;
            end
            if (eng_done) begin
                done_st <= 1'b1;
                err_st  <= eng_err;
            end
            if (soft_rst) begin
                done_st <= 1'b0;
                err_st  <= 1'b0;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (score_we) score[score_idx] <= score_data;
    end

    always_ff @(posedge clk) begin
        if (csr_stb && !we) begin
            if (off[5:4] == 2'b01) csr_dat <= score[off[3:0]];
            else case (off)
                // START is registered, so for the one cycle it is in flight it already
                // reads as BUSY and not DONE - a poll right behind the START write must
                // not see the previous run's DONE
                // and on the cycle the engine finishes, BUSY has dropped but done_st is
                // not set yet, so DONE/ERR come straight from the engine's pulse -
                // STATUS never reads 0 between a START and the end of its run
                6'h01:   csr_dat <= {29'd0, (err_st || (eng_done && eng_err)) && !start,
                                     (done_st || eng_done) && !start, busy || start};
                6'h02:   csr_dat <= run_cycles;
                6'h04:   csr_dat <= shape_in;
                6'h05:   csr_dat <= shape_k;
                6'h06:   csr_dat <= mode;
                6'h07:   csr_dat <= w_base;
                6'h08:   csr_dat <= b_base;
                6'h09:   csr_dat <= req_m;
                6'h0A:   csr_dat <= req_cfg;
                6'h20:   csr_dat <= WMEM ? {1'b1, 26'd0, filling, ovf, rb_valid, wr_idle, ddr_calib} : 32'd0;
                6'h21:   csr_dat <= WMEM ? 32'(rb_addr) : 32'd0;
                6'h22:   csr_dat <= WMEM ? wstall : 32'd0;
                6'h23:   csr_dat <= WMEM ? wfill  : 32'd0;
                6'h24:   csr_dat <= WMEM ? rb_data[31:0]   : 32'd0;
                6'h25:   csr_dat <= WMEM ? rb_data[63:32]  : 32'd0;
                6'h26:   csr_dat <= WMEM ? rb_data[95:64]  : 32'd0;
                6'h27:   csr_dat <= WMEM ? rb_data[127:96] : 32'd0;
                default: csr_dat <= 32'd0;
            endcase
        end else begin
            csr_dat <= 32'd0;
        end
    end

    // ---- engine -------------------------------------------------------------------
    logic        act_rd_en, act_wr_en, wt_rd_en, bias_rd_en;
    logic [ACT_AW-1:0] act_rd_addr, act_wr_addr;
    logic [7:0]  act_wr_mask;
    logic [8*BANKS-1:0] act_rd_data, act0_q, act1_q;
    logic [63:0] act_wr_data;
    logic [8*COLS-1:0] wt_rd_data;
    logic [RD_AW-1:0] wt_rd_addr;
    logic        wreq, wgnt, wtake;
    logic [WB_AW-1:0] wreq_base;
    logic [16:0] wreq_len;
    logic [RD_AW-1:0] wgnt_addr;
    logic [B_AW-1:0]  bias_rd_addr;
    logic [31:0] bias_rd_data;

    accel_engine #(.BIG(BIG), .COLS(COLS), .PIPE(PIPE), .WCACHE(WMEM), .WDEPTH(WDEPTH), .ZSKIP(ZSKIP)) u_engine (
        .clk          (clk),
        .rst_n        (rst_n),
        .start        (start),
        .abort        (soft_rst),
        .busy         (busy),
        .done         (eng_done),
        .err          (eng_err),
        .cfg_h        (shape_in[7:0]),
        .cfg_w        (shape_in[15:8]),
        .cfg_c        (shape_in[24:16]),
        .cfg_kh       (shape_k[3:0]),
        .cfg_kw       (shape_k[7:4]),
        .cfg_cout     (shape_k[15:8]),
        .cfg_in_buf   (mode[0]),
        .cfg_out_buf  (mode[1]),
        .cfg_raw      (mode[2]),
        .cfg_s2       (BIG && mode[3]),
        .cfg_pad      (BIG && mode[4]),
        .cfg_zs       (ZSKIP && mode[5]),
        .cfg_w_base   (w_base[WB_AW-1:0]),
        .cfg_b_base   (b_base[B_AW-1:0]),
        .cfg_m        (req_m[15:0]),
        .cfg_s        (req_cfg[4:0]),
        .cfg_relu     (req_cfg[8]),
        .act_rd_en    (act_rd_en),
        .act_rd_addr  (act_rd_addr),
        .act_rd_data  (act_rd_data),
        .act_wr_en    (act_wr_en),
        .act_wr_addr  (act_wr_addr),
        .act_wr_mask  (act_wr_mask),
        .act_wr_data  (act_wr_data),
        .wt_rd_en     (wt_rd_en),
        .wt_rd_addr   (wt_rd_addr),
        .wt_rd_data   (wt_rd_data),
        .wreq         (wreq),
        .wreq_base    (wreq_base),
        .wreq_len     (wreq_len),
        .wgnt         (wgnt),
        .wgnt_addr    (wgnt_addr),
        .wtake        (wtake),
        .wwait        (eng_wwait),
        .bias_rd_en   (bias_rd_en),
        .bias_rd_addr (bias_rd_addr),
        .bias_rd_data (bias_rd_data),
        .score_we     (score_we),
        .score_idx    (score_idx),
        .score_data   (score_data)
    );

    // the input buffer only reads, the output buffer only writes (raw mode: no writes)
    logic in_buf_q;
    always_ff @(posedge clk) if (act_rd_en) in_buf_q <= mode[0];
    assign act_rd_data = in_buf_q ? act1_q : act0_q;

    logic        b0_en, b1_en;
    logic [ACT_AW-1:0] b0_addr, b1_addr;
    logic [7:0]  b0_mask, b1_mask;
    always_comb begin
        b0_en = 1'b0; b0_addr = act_rd_addr; b0_mask = 8'd0;
        b1_en = 1'b0; b1_addr = act_rd_addr; b1_mask = 8'd0;
        if (act_rd_en) begin
            if (mode[0]) b1_en = 1'b1; else b0_en = 1'b1;
        end
        if (act_wr_en) begin
            if (mode[1]) begin b1_en = 1'b1; b1_addr = act_wr_addr; b1_mask = act_wr_mask; end
            else         begin b0_en = 1'b1; b0_addr = act_wr_addr; b0_mask = act_wr_mask; end
        end
    end

    // ---- memories ---------------------------------------------------------------------
    act_buf #(.BANKS(BANKS), .AW(ACT_AW), .RD_REG(BIG), .A_REG(BUS_REG)) u_act0 (
        .clk (clk), .rst_n (rst_n),
        .stb (act0_stb), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
        .ack (act0_ack), .dat_r (act0_dat),
        .b_en (b0_en), .b_addr (b0_addr), .b_wmask (b0_mask), .b_wdata (act_wr_data),
        .b_rdata (act0_q)
    );
    act_buf #(.BANKS(BANKS), .AW(ACT_AW), .RD_REG(BIG), .A_REG(BUS_REG)) u_act1 (
        .clk (clk), .rst_n (rst_n),
        .stb (act1_stb), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
        .ack (act1_ack), .dat_r (act1_dat),
        .b_en (b1_en), .b_addr (b1_addr), .b_wmask (b1_mask), .b_wdata (act_wr_data),
        .b_rdata (act1_q)
    );

    // weight buffer: WB_DEPTH words of COLS bytes (1024 x 64 bits in the default build).
    // Word w is at bus byte w << EB; bus word l within it = bits 32l+31:32l
    logic [8*COLS-1:0] wbuf_a_q;
    logic [EB-3:0]     wbuf_lane, wbuf_lane_q;
    assign wbuf_lane = adr[EB-1:2];
    if (!WMEM) begin : g_wbuf
        tdp_ram #(.WIDTH(8 * COLS), .DEPTH(WB_DEPTH), .INIT(WEIGHT_INIT)) u_wbuf (
            .clk     (clk),
            .a_en    (wbuf_stb),
            .a_we    (we ? COLS'({{(COLS - 4){1'b0}}, sel} << (4 * wbuf_lane)) : '0),
            .a_addr  (adr[WB_AW+EB-1:EB]),
            .a_wdata ({(COLS / 4){dat_w}}),
            .a_rdata (wbuf_a_q),
            .b_en    (wt_rd_en),
            .b_we    ('0),
            .b_addr  (wt_rd_addr),
            .b_wdata ('0),
            .b_rdata (wt_rd_data)
        );
    end else begin : g_no_wbuf
        assign wbuf_a_q = '0;            // WMEM: window reads return 0
    end
    logic wbuf_rd_q;                     // BUS_REG: the read data is registered, ack a cycle later
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin wbuf_ack <= 1'b0; wbuf_rd_q <= 1'b0; wbuf_lane_q <= '0; end
        else begin
            wbuf_ack  <= (wbuf_stb && (we || !BUS_REG)) || wbuf_rd_q;
            wbuf_rd_q <= wbuf_stb && !we && BUS_REG;
            if (wbuf_stb) wbuf_lane_q <= wbuf_lane;
        end
    end
    logic [31:0] wbuf_word;
    assign wbuf_word = (32'(wbuf_lane_q) < COLS / 4) ? wbuf_a_q[32*wbuf_lane_q +: 32] : 32'd0;
    if (BUS_REG) begin : g_wbuf_reg
        always_ff @(posedge clk) wbuf_dat <= wbuf_word;
    end else begin : g_wbuf_comb
        assign wbuf_dat = wbuf_word;
    end

    if (WMEM) begin : g_wcache
        // the weights in DDR2: window writes go out through the cache's write combiner
        if (COLS != 16 || !BIG) begin : g_bad
            $error("accel_top: WMEM = 1 needs the BIG build with COLS = 16 (128-bit DDR words)");
        end
        assign rb_start = csr_wr && off == 6'h21;
        wcache #(.AW(WB_AW), .DAW(DAW), .DEPTH(WDEPTH)) u_wcache (
            .clk        (clk),
            .rst_n      (rst_n),
            .req        (wreq),
            .req_base   (wreq_base),
            .req_len    (wreq_len),
            .gnt        (wgnt),
            .gnt_addr   (wgnt_addr),
            .take       (wtake),
            .rd_en      (wt_rd_en),
            .rd_addr    (wt_rd_addr),
            .rd_data    (wt_rd_data),
            .bw_en      (wbuf_stb && we),
            .bw_word    (adr[WB_AW+EB-1:EB]),
            .bw_lane    (2'(wbuf_lane)),
            .bw_data    (dat_w),
            .bw_sel     (sel),
            .rb_start   (rb_start),
            .rb_addr    (DAW'(dat_w)),
            .rb_valid   (rb_valid),
            .rb_data    (rb_data),
            .wr_idle    (wr_idle),
            .ovf        (ovf),
            .ovf_clr    (csr_wr && off == 6'h20 && dat_w[3]),
            .filling    (filling),
            .fill_words (wfill),
            .link_rst_n (ddr_link_rst_n),
            .c_valid    (ddr_c_valid),
            .c_ready    (ddr_c_ready),
            .c_we       (ddr_c_we),
            .c_addr     (ddr_c_addr),
            .c_wdata    (ddr_c_wdata),
            .c_wbe      (ddr_c_wbe),
            .r_valid    (ddr_r_valid),
            .r_data     (ddr_r_data)
        );
    end
    if (!WMEM) begin : g_no_ddr
        assign ddr_c_valid = 1'b0;
        assign ddr_c_we    = 1'b0;
        assign ddr_c_addr  = '0;
        assign ddr_c_wdata = '0;
        assign ddr_c_wbe   = '0;
        assign wgnt        = 1'b0;
        assign wgnt_addr   = '0;
        assign rb_valid = 1'b0; assign rb_data = '0; assign wr_idle = 1'b1;
        assign ovf = 1'b0; assign filling = 1'b0; assign wfill = '0; assign rb_start = 1'b0;
    end

    // bias RAM: 64 x int32
    logic [31:0] bias_q;
    if (BUS_REG) begin : g_bias_reg
        always_ff @(posedge clk) bias_dat <= bias_q;
    end else begin : g_bias_comb
        assign bias_dat = bias_q;
    end
    tdp_ram #(.WIDTH(32), .DEPTH(1 << B_AW), .INIT(BIAS_INIT)) u_bias (
        .clk     (clk),
        .a_en    (bias_stb),
        .a_we    (we ? sel : 4'd0),
        .a_addr  (adr[B_AW+1:2]),
        .a_wdata (dat_w),
        .a_rdata (bias_q),
        .b_en    (bias_rd_en),
        .b_we    (4'd0),
        .b_addr  (bias_rd_addr),
        .b_wdata (32'd0),
        .b_rdata (bias_rd_data)
    );
    logic bias_rd_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin bias_ack <= 1'b0; bias_rd_q <= 1'b0; end
        else begin
            bias_ack  <= (bias_stb && (we || !BUS_REG)) || bias_rd_q;
            bias_rd_q <= bias_stb && !we && BUS_REG;
        end
    end

    // ---- simulation checks (spec 9, protocol row) -----------------------------------------
`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && csr_stb && sel != 4'hF)
            $error("accel CSR: non-word access at %h, sel=%b", adr, sel);
        // (a read while BUSY returns whatever is there and disturbs nothing, since port A is the
        // bus's own; with an in-order CPU it is still a firmware bug, so it is flagged. The
        // out-of-order CPU may read on a path it then throws away: SPEC_RD)
        if (rst_n && busy && (we || !SPEC_RD) && (act0_stb || act1_stb || wbuf_stb || bias_stb))
            $error("accel: bus access to an accelerator buffer while BUSY, adr=%h", adr);
    end
`endif
endmodule

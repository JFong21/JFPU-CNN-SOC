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
module accel_engine (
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
    input  logic [9:0]  cfg_w_base,
    input  logic [5:0]  cfg_b_base,
    input  logic [15:0] cfg_m,
    input  logic [4:0]  cfg_s,
    input  logic        cfg_relu,

    // input activation buffer read (port B of whichever buffer is IN_BUF)
    output logic        act_rd_en,
    output logic [12:0] act_rd_addr,
    input  logic [63:0] act_rd_data,
    // output activation buffer write (port B of OUT_BUF)
    output logic        act_wr_en,
    output logic [12:0] act_wr_addr,
    output logic [7:0]  act_wr_mask,
    output logic [63:0] act_wr_data,
    // weight buffer and bias RAM reads
    output logic        wt_rd_en,
    output logic [9:0]  wt_rd_addr,
    input  logic [63:0] wt_rd_data,
    output logic        bias_rd_en,
    output logic [5:0]  bias_rd_addr,
    input  logic [31:0] bias_rd_data,
    // raw-mode results
    output logic        score_we,
    output logic [3:0]  score_idx,
    output logic [31:0] score_data
);
    localparam int N         = 8;
    localparam int ARRAY_LAT = 2 * (N - 1) + 2;    // pe_array LATENCY
    localparam int RD_LAT    = 2;                  // BRAM read + edge register
    localparam int WAIT_CYC  = RD_LAT + ARRAY_LAT - 1;
    localparam int RQ_LAT    = 4;                  // requant LATENCY

    typedef enum logic [3:0] {
        IDLE, CFG1, CFG2, CFG3, CHECK, BIAS, LOAD, FEED, WAIT, DRAIN, FLUSH
    } state_t;
    state_t st;

    // ---- derived configuration ------------------------------------------------
    logic [7:0]  ho, wo;
    logic [15:0] hw, howo;
    logic [7:0]  khkw;
    logic [16:0] k_len;
    logic [23:0] in_bytes, out_bytes;
    logic [5:0]  n_nt;                     // column tiles = ceil(cout / 8)
    logic [22:0] w_end;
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
    logic [23:0] nt_out;                   // nt*8*Ho*Wo
    logic [23:0] drain_addr;
    logic [9:0]  wt_tile;                  // W_BASE + nt*K
    logic [3:0]  bcnt;
    logic [4:0]  wcnt;
    logic [2:0]  f;
    logic [3:0]  vrows, vcols;             // 1..8
    logic        load;

    logic signed [31:0] bias_reg [N];

    // ---- feed pipeline ----------------------------------------------------------
    logic        feed;                     // a read issued this cycle
    logic        feed_q;
    logic [63:0] edge_act, edge_wt;

    assign feed        = (st == FEED);
    assign act_rd_en   = feed;
    assign act_rd_addr = 13'(in_tile + c_off + 16'(r_off) + 16'(s));
    assign wt_rd_en    = feed;
    assign wt_rd_addr  = 10'(wt_tile + 10'(k));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) feed_q <= 1'b0;
        else        feed_q <= feed;
    end
    always_ff @(posedge clk) begin
        edge_act <= feed_q ? act_rd_data : 64'd0;
        edge_wt  <= feed_q ? wt_rd_data  : 64'd0;
    end

    logic signed [31:0] acc [N][N];
    pe_array #(.N(N)) u_array (
        .clk  (clk),
        .load (load),
        .bias (bias_reg),
        .act  (edge_act),
        .wt   (edge_wt),
        .acc  (acc)
    );

    // ---- drain + requant + writeback -------------------------------------------------
    logic               drain;
    logic signed [31:0] drain_acc [N];
    always_comb begin
        for (int i = 0; i < N; i++) drain_acc[i] = acc[i][f];
    end
    assign drain = (st == DRAIN);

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
    logic [12:0] sb_addr [RQ_LAT];
    logic [7:0]  sb_mask [RQ_LAT];
    logic        drain_wr;
    assign drain_wr = drain && !cfg_raw && (4'(f) < vcols);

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
        sb_addr[0] <= drain_addr[12:0];
        sb_mask[0] <= 8'((9'd1 << vrows) - 9'd1);
        for (int t = 1; t < RQ_LAT; t++) begin
            sb_addr[t] <= sb_addr[t-1];
            sb_mask[t] <= sb_mask[t-1];
        end
    end

    assign act_wr_en   = sb_we[RQ_LAT-1];
    assign act_wr_addr = sb_addr[RQ_LAT-1];
    assign act_wr_mask = sb_mask[RQ_LAT-1];
    always_comb begin
        for (int i = 0; i < N; i++) act_wr_data[8*i +: 8] = rq_y[i];
    end

    // raw mode: kernel f of tile nt, output position 0
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) score_we <= 1'b0;
        else        score_we <= drain && cfg_raw && (4'(f) < vcols) && !abort;
    end
    always_ff @(posedge clk) begin
        score_idx  <= 4'({nt, 3'b000} + 8'(f));
        score_data <= acc[0][f];
    end

    // ---- bias read for a column tile ---------------------------------------------
    assign bias_rd_en   = (st == BIAS);
    assign bias_rd_addr = 6'(cfg_b_base + {nt[2:0], 3'b000} + 6'(bcnt[2:0]));
    logic       bias_v;
    logic [2:0] bias_j;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) bias_v <= 1'b0;
        else        bias_v <= (st == BIAS) && bcnt < 4'd8;
    end
    always_ff @(posedge clk) begin
        bias_j <= bcnt[2:0];
        if (bias_v) bias_reg[bias_j] <= bias_rd_data;
    end

    // ---- control ---------------------------------------------------------------------
    function automatic logic [3:0] min8(logic [8:0] v);
        return (v >= 9'd8) ? 4'd8 : v[3:0];
    endfunction

    assign load = (st == LOAD);
    assign busy = (st != IDLE);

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
                ho   <= cfg_h - 8'(cfg_kh) + 8'd1;
                wo   <= cfg_w - 8'(cfg_kw) + 8'd1;
                hw   <= cfg_h * cfg_w;
                khkw <= cfg_kh * cfg_kw;
                n_nt <= 6'((9'(cfg_cout) + 9'd7) >> 3);
                st   <= CFG1;
            end
            CFG1: begin
                howo     <= ho * wo;
                k_len    <= 17'(cfg_c) * 17'(khkw);
                in_bytes <= 24'(cfg_c) * 24'(hw);
                b_end    <= 10'(cfg_b_base) + 10'({n_nt, 3'b000});
                st       <= CFG2;
            end
            CFG2: begin
                out_bytes <= 24'(howo) * 24'(cfg_cout);
                w_end     <= 23'(cfg_w_base) + 23'(k_len) * 23'(n_nt);
                st        <= CFG3;
            end
            CFG3: begin
                bad <= cfg_kh == 4'd0 || cfg_kw == 4'd0 || cfg_c == 9'd0 || cfg_cout == 8'd0
                    || cfg_kh > cfg_h || cfg_kw > cfg_w
                    || in_bytes > 24'd8192
                    || w_end > 23'd1024 || b_end > 10'd64
                    || (!cfg_raw && (cfg_in_buf == cfg_out_buf || out_bytes > 24'd8192))
                    || ( cfg_raw && (howo != 16'd1 || cfg_cout > 8'd16));
                st  <= CHECK;
            end
            CHECK: begin
                if (bad) begin
                    err  <= 1'b1;
                    done <= 1'b1;
                    st   <= IDLE;
                end else begin
                    nt      <= '0;
                    wt_tile <= cfg_w_base;
                    nt_out  <= '0;
                    bcnt    <= '0;
                    st      <= BIAS;
                end
            end
            BIAS: begin                  // issue 8 reads, the 9th cycle lands the last
                bcnt <= bcnt + 4'd1;
                if (bcnt == 4'd8) begin
                    y        <= '0;
                    x0       <= '0;
                    in_row   <= '0;
                    in_tile  <= '0;
                    out_row  <= '0;
                    out_tile <= '0;
                    vcols    <= min8(9'(cfg_cout) - {1'b0, nt, 3'b000});
                    vrows    <= min8({1'b0, wo});
                    st       <= LOAD;
                end
            end
            LOAD: begin
                k <= '0; c <= '0; r <= '0; s <= '0;
                c_off <= '0; r_off <= '0;
                st <= FEED;
            end
            FEED: begin
                if (k == k_len - 17'd1) begin
                    wcnt <= '0;
                    st   <= WAIT;
                end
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
            end
            WAIT: begin
                wcnt <= wcnt + 5'd1;
                if (wcnt == 5'(WAIT_CYC - 1)) begin
                    f          <= '0;
                    drain_addr <= nt_out + 24'(out_tile);
                    st         <= DRAIN;
                end
            end
            DRAIN: begin
                f          <= f + 3'd1;
                drain_addr <= drain_addr + 24'(howo);
                if (f == 3'd7) begin
                    // next tile: x0, then y, then nt
                    if (9'(x0) + 9'd8 < 9'(wo)) begin
                        x0       <= x0 + 8'd8;
                        in_tile  <= in_tile + 16'd8;
                        out_tile <= out_tile + 16'd8;
                        vrows    <= min8(9'(wo) - 9'(x0) - 9'd8);
                        st       <= LOAD;
                    end else if (y != ho - 8'd1) begin
                        y        <= y + 8'd1;
                        x0       <= '0;
                        in_row   <= in_row + 16'(cfg_w);
                        in_tile  <= in_row + 16'(cfg_w);
                        out_row  <= out_row + 16'(wo);
                        out_tile <= out_row + 16'(wo);
                        vrows    <= min8({1'b0, wo});
                        st       <= LOAD;
                    end else if (6'(nt) != n_nt - 6'd1) begin
                        nt      <= nt + 5'd1;
                        wt_tile <= wt_tile + 10'(k_len);
                        nt_out  <= nt_out + {howo, 3'b000};
                        bcnt    <= '0;
                        st      <= BIAS;
                    end else begin
                        wcnt <= '0;
                        st   <= FLUSH;
                    end
                end
            end
            FLUSH: begin                 // let the last writes leave the requant pipeline
                wcnt <= wcnt + 5'd1;
                if (wcnt == 5'(RQ_LAT + 1)) begin
                    done <= 1'b1;
                    st   <= IDLE;
                end
            end
            default: st <= IDLE;
            endcase
        end
    end
endmodule

// Output-stationary GEMM engine for the systolic study (rtl/systolic).
//
//   OUT[m][n] = sum over k of A[m][k] * W[k][n]      int8 x int8 -> int32
//
// An R x C array computes an R x C tile of OUT: row i is output position m = mt*R+i,
// column j is output channel n = nt*C+j. Every cycle one k is fed: R bytes of A and C
// bytes of W. The sums stay in the PEs (that is what "output stationary" means) and
// are read out at the end of the tile, one column per cycle. Loop order: nt, then mt.
//
// PIPE = 0  the scheme of rtl/accel/accel_engine, using the same pe_array:
//           LOAD 1, FEED K, WAIT R+C+1 (until the last products reach the far
//           corner), DRAIN C. Per tile: K + R + 2C + 2 cycles, plus 3 once.
// PIPE = 1  os_pipe_array: tiles back to back, the drain of tile t overlaps the feed
//           of tile t+1. Per tile: max(K, R, C) cycles, plus R + C + 6 once.
//
// Memory layouts (what the loader writes where; the test bench does the packing):
//   A    word mt*K + k,          lane i = A[mt*R+i][k]     (R bytes, zero padded)
//   W    word nt*K + k,          lane j = W[k][nt*C+j]     (C bytes, zero padded)
//   OUT  word (nt*C+j)*MT + mt,  lane i = OUT[mt*R+i][nt*C+j]   (R int32)
module gemm_os #(
    parameter int R       = 8,
    parameter int C       = 8,
    parameter bit PIPE    = 0,
    parameter int A_BYTES = 16384,
    parameter int W_BYTES = 16384,
    parameter int O_WORDS = 8192,            // int32 entries
    localparam int A_D  = A_BYTES / R,
    localparam int W_D  = W_BYTES / C,
    localparam int O_D  = O_WORDS / R,
    localparam int A_AW = $clog2(A_D),
    localparam int W_AW = $clog2(W_D),
    localparam int O_AW = $clog2(O_D),
    localparam int LR   = $clog2(R),
    localparam int LC   = $clog2(C)
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  logic [15:0] cfg_m,
    input  logic [11:0] cfg_k,
    input  logic [11:0] cfg_n,
    output logic        busy,
    output logic        done,
    input  logic        ld_we,
    input  logic        ld_sel,              // 0 A, 1 W
    input  logic [19:0] ld_addr,
    input  logic [7:0]  ld_lane,
    input  logic [7:0]  ld_data,
    input  logic [19:0] rd_addr,
    input  logic [7:0]  rd_lane,
    output logic [31:0] rd_data
);
    // ---- memories ------------------------------------------------------------------
    logic             a_rd, w_rd;
    logic [A_AW-1:0]  a_addr;
    logic [W_AW-1:0]  w_addr;
    logic [8*R-1:0]   a_q;
    logic [8*C-1:0]   w_q;
    logic             o_we;
    logic [O_AW-1:0]  o_addr;
    logic [32*R-1:0]  o_data, o_q;

    sa_ram #(.LANES(R), .LW(8), .DEPTH(A_D)) u_a (
        .clk, .a_we(R'(ld_we && !ld_sel) << ld_lane), .a_addr(A_AW'(ld_addr)),
        .a_data({R{ld_data}}), .b_en(a_rd), .b_addr(a_addr), .b_q(a_q));
    sa_ram #(.LANES(C), .LW(8), .DEPTH(W_D)) u_w (
        .clk, .a_we(C'(ld_we && ld_sel) << ld_lane), .a_addr(W_AW'(ld_addr)),
        .a_data({C{ld_data}}), .b_en(w_rd), .b_addr(w_addr), .b_q(w_q));
    sa_ram #(.LANES(R), .LW(32), .DEPTH(O_D)) u_o (
        .clk, .a_we({R{o_we}}), .a_addr(o_addr), .a_data(o_data),
        .b_en(1'b1), .b_addr(O_AW'(rd_addr)), .b_q(o_q));
    assign rd_data = o_q[32*rd_lane[LR-1:0] +: 32];

    // ---- configuration ---------------------------------------------------------------
    logic [15:0] mt_n;                     // ceil(M / R)
    logic [11:0] nt_n;                     // ceil(N / C)
    logic [11:0] k_len;
    logic [11:0] period;                   // PIPE: max(K, R, C)
    logic [19:0] o_nt_step;                // C * MT

    // ---- feed: read issued at F, RAM data at F+1, edge register at F+2 ---------------
    logic        feed_v, feed_first;
    logic        v_q, f_q;
    logic [8*R-1:0] edge_act;
    logic [8*C-1:0] edge_wt;
    logic           edge_first;
    assign a_rd = feed_v;
    assign w_rd = feed_v;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v_q <= 1'b0; f_q <= 1'b0; edge_first <= 1'b0;
        end else begin
            v_q <= feed_v; f_q <= feed_first; edge_first <= f_q;
        end
    end
    always_ff @(posedge clk) begin
        edge_act <= v_q ? a_q : '0;
        edge_wt  <= v_q ? w_q : '0;
    end

    // ---- loop state --------------------------------------------------------------------
    logic [15:0] mt;
    logic [11:0] nt, k;
    logic [19:0] a_base, w_base, o_base, o_ntbase;
    logic        last_tile;
    assign last_tile = (mt == mt_n - 16'd1) && (nt == nt_n - 12'd1);
    assign a_addr = A_AW'(a_base + 20'(k));
    assign w_addr = W_AW'(w_base + 20'(k));

    // drain: column f of the finished tile, one per cycle, registered into the RAM
    logic          drain;
    logic [LC-1:0] f;
    logic [19:0]   d_addr;
    logic signed [31:0] res [R][C];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) o_we <= 1'b0;
        else        o_we <= drain;
    end
    always_ff @(posedge clk) begin
        o_addr <= O_AW'(d_addr);
        for (int i = 0; i < R; i++) o_data[32*i +: 32] <= res[i][f];
    end

    typedef enum logic [2:0] {IDLE, CFG, LOAD, FEED, WAIT, DRAIN, TAIL, FLUSH} state_t;
    state_t st;
    assign busy = (st != IDLE);
    logic [7:0] wcnt;

    if (!PIPE) begin : g_basic
        localparam int LAT  = (R - 1) + (C - 1) + 2;       // pe_array LATENCY
        localparam int WAIT_CYC = LAT + 1;                 // + edge register
        logic signed [31:0] zero_bias [C];
        always_comb for (int j = 0; j < C; j++) zero_bias[j] = '0;
        pe_array #(.N(R), .M(C)) u_array (
            .clk, .load(st == LOAD), .bias(zero_bias), .act(edge_act), .wt(edge_wt), .acc(res));
        assign feed_v     = (st == FEED);
        assign feed_first = 1'b0;
        assign drain      = (st == DRAIN);

        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                st <= IDLE; done <= 1'b0;
            end else begin
                done <= 1'b0;
                case (st)
                IDLE: if (start && (cfg_m == '0 || cfg_k == '0 || cfg_n == '0)) begin
                    done <= 1'b1;          // nothing to do
                end else if (start) begin
                    mt_n  <= 16'((17'(cfg_m) + 17'(R - 1)) >> LR);
                    nt_n  <= 12'((13'(cfg_n) + 13'(C - 1)) >> LC);
                    k_len <= cfg_k;
                    st    <= CFG;
                end
                CFG: begin
                    o_nt_step <= 20'(mt_n) << LC;
                    mt <= '0; nt <= '0;
                    a_base <= '0; w_base <= '0; o_base <= '0; o_ntbase <= '0;
                    st <= LOAD;
                end
                LOAD: begin k <= '0; st <= FEED; end
                FEED: begin
                    k <= k + 12'd1;
                    if (k == k_len - 12'd1) begin wcnt <= '0; st <= WAIT; end
                end
                WAIT: begin
                    wcnt <= wcnt + 8'd1;
                    if (wcnt == 8'(WAIT_CYC - 1)) begin
                        f <= '0; d_addr <= o_base; st <= DRAIN;
                    end
                end
                DRAIN: begin
                    f      <= f + 1'b1;
                    d_addr <= d_addr + 20'(mt_n);
                    if (f == LC'(C - 1)) begin
                        if (last_tile) begin
                            wcnt <= '0; st <= FLUSH;
                        end else if (mt != mt_n - 16'd1) begin
                            mt <= mt + 16'd1;
                            a_base <= a_base + 20'(k_len);
                            o_base <= o_base + 20'd1;
                            st <= LOAD;
                        end else begin
                            mt <= '0; nt <= nt + 12'd1;
                            a_base   <= '0;
                            w_base   <= w_base + 20'(k_len);
                            o_base   <= o_ntbase + o_nt_step;
                            o_ntbase <= o_ntbase + o_nt_step;
                            st <= LOAD;
                        end
                    end
                end
                FLUSH: begin
                    wcnt <= wcnt + 8'd1;
                    if (wcnt == 8'd1) begin done <= 1'b1; st <= IDLE; end
                end
                default: st <= IDLE;
                endcase
            end
        end
    end else begin : g_pipe
        os_pipe_array #(.N(R), .M(C)) u_array (
            .clk, .rst_n, .first(edge_first), .act(edge_act), .wt(edge_wt), .shadow(res));

        // A FIRST issued at F reaches the array at F+2 (E). The shadows of the tile it
        // ends: PE(i,f) holds it from E+i+f+2 to E'+i+f+1 (os_pipe_array header). Reading
        // column f at E+R+1+f is inside that window for every row as long as the next
        // FIRST comes P >= R cycles later. The trigger leaves trig_sr at F+R+2 and the
        // drain reads column 0 the cycle after.
        localparam int TRIG = R + 2;
        logic [TRIG-1:0] trig_sr;
        logic            trig_in, draining, any_tile;
        logic [15:0]     dmt;
        logic [11:0]     dnt;
        logic [19:0]     d_obase, d_ntbase;
        logic [11:0]     pc;
        assign feed_v     = (st == FEED) && pc < k_len;
        assign feed_first = ((st == FEED) && pc == 12'd0) || (st == TAIL);
        assign trig_in    = feed_first && any_tile;
        assign drain      = draining;

        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) trig_sr <= '0;
            else        trig_sr <= TRIG'({trig_sr, trig_in});
        end

        // drain side: its own tile counters, in the same order as the feed side. With
        // P == C a trigger arrives in the same cycle as the last column of the previous
        // drain, so both updates must happen together.
        logic        d_end;
        logic [15:0] dmt_nx;
        logic [11:0] dnt_nx;
        logic [19:0] d_obase_nx, d_ntbase_nx;
        assign d_end = draining && f == LC'(C - 1);
        always_comb begin
            dmt_nx = dmt; dnt_nx = dnt; d_obase_nx = d_obase; d_ntbase_nx = d_ntbase;
            if (d_end) begin
                if (dmt != mt_n - 16'd1) begin
                    dmt_nx     = dmt + 16'd1;
                    d_obase_nx = d_obase + 20'd1;
                end else begin
                    dmt_nx      = '0;
                    dnt_nx      = dnt + 12'd1;
                    d_obase_nx  = d_ntbase + o_nt_step;
                    d_ntbase_nx = d_ntbase + o_nt_step;
                end
            end
        end
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                draining <= 1'b0;
            end else if (st == CFG) begin
                draining <= 1'b0;
                dmt <= '0; dnt <= '0; d_obase <= '0; d_ntbase <= '0;
            end else begin
                dmt <= dmt_nx; dnt <= dnt_nx; d_obase <= d_obase_nx; d_ntbase <= d_ntbase_nx;
                if (trig_sr[TRIG-1]) begin
                    draining <= 1'b1;
                    f        <= '0;
                    d_addr   <= d_obase_nx;
                end else if (draining) begin
                    f      <= f + 1'b1;
                    d_addr <= d_addr + 20'(mt_n);
                    if (d_end) draining <= 1'b0;
                end
            end
        end
        logic last_drain;
        assign last_drain = d_end && dmt == mt_n - 16'd1 && dnt == nt_n - 12'd1;

        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                st <= IDLE; done <= 1'b0; any_tile <= 1'b0;
            end else begin
                done <= 1'b0;
                case (st)
                IDLE: if (start && (cfg_m == '0 || cfg_k == '0 || cfg_n == '0)) begin
                    done <= 1'b1;          // nothing to do
                end else if (start) begin
                    mt_n   <= 16'((17'(cfg_m) + 17'(R - 1)) >> LR);
                    nt_n   <= 12'((13'(cfg_n) + 13'(C - 1)) >> LC);
                    k_len  <= cfg_k;
                    period <= (cfg_k > 12'(R) && cfg_k > 12'(C)) ? cfg_k : (R > C ? 12'(R) : 12'(C));
                    st     <= CFG;
                end
                CFG: begin
                    o_nt_step <= 20'(mt_n) << LC;
                    mt <= '0; nt <= '0; pc <= '0;
                    a_base <= '0; w_base <= '0;
                    any_tile <= 1'b0;
                    st <= FEED;
                end
                FEED: begin
                    pc <= pc + 12'd1;
                    if (pc == 12'd0) any_tile <= 1'b1;
                    if (pc == period - 12'd1) begin
                        pc <= '0;
                        if (last_tile) begin
                            st <= TAIL;
                        end else if (mt != mt_n - 16'd1) begin
                            mt <= mt + 16'd1;
                            a_base <= a_base + 20'(k_len);
                        end else begin
                            mt <= '0; nt <= nt + 12'd1;
                            a_base <= '0;
                            w_base <= w_base + 20'(k_len);
                        end
                    end
                end
                TAIL: st <= WAIT;          // the closing FIRST went out; wait for the drains
                WAIT: if (last_drain) begin wcnt <= '0; st <= FLUSH; end
                FLUSH: begin
                    wcnt <= wcnt + 8'd1;
                    if (wcnt == 8'd1) begin done <= 1'b1; st <= IDLE; end
                end
                default: st <= IDLE;
                endcase
            end
        end
        assign k = pc;
    end
endmodule

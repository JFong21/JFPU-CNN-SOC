// Weight-stationary GEMM engine for the systolic study (rtl/systolic).
//
//   OUT[m][n] = sum over k of A[m][k] * W[k][n]      int8 x int8 -> int32
//
// An R x C ws_array holds a weight tile: rows are k = kt*R .. +R-1, columns are
// n = nt*C .. +C-1. Then every output position m streams through, one per cycle, and
// the bottom of the array gives C partial sums for it. The engine adds them into the
// output memory (read, add, write: the first k tile just writes). Loop order: nt,
// then kt, then m. The partial sums live in the output memory, not in the PEs, which
// costs a read and a write of C int32 every cycle.
//
// Tiles run back to back with period P = max(M, R, C): M cycles to stream the
// positions, and the next tile's weights load into the shadow registers in the
// background (R rows, one per cycle, starting C-1 cycles into the tile). Per GEMM:
// KT*NT*P + 2R + C + 8 (the first weights, the pipeline, start and done).
//
// Memory layouts:
//   A    word m*KT + kt,           lane i = A[m][kt*R+i]          (R bytes, zero padded)
//   W    word (nt*KT + kt)*R + i,  lane j = W[kt*R+i][nt*C+j]     (C bytes, zero padded)
//   OUT  word nt*M + m,            lane j = OUT[m][nt*C+j]        (C int32)
module gemm_ws #(
    parameter int R       = 8,
    parameter int C       = 8,
    parameter int A_BYTES = 16384,
    parameter int W_BYTES = 16384,
    parameter int O_WORDS = 8192,
    localparam int A_D  = A_BYTES / R,
    localparam int W_D  = W_BYTES / C,
    localparam int O_D  = O_WORDS / C,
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
    input  logic        ld_sel,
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
    logic [O_AW-1:0]  o_waddr, o_raddr;
    logic [32*C-1:0]  o_data, o_q;

    sa_ram #(.LANES(R), .LW(8), .DEPTH(A_D)) u_a (
        .clk, .a_we(R'(ld_we && !ld_sel) << ld_lane), .a_addr(A_AW'(ld_addr)),
        .a_data({R{ld_data}}), .b_en(a_rd), .b_addr(a_addr), .b_q(a_q));
    sa_ram #(.LANES(C), .LW(8), .DEPTH(W_D)) u_w (
        .clk, .a_we(C'(ld_we && ld_sel) << ld_lane), .a_addr(W_AW'(ld_addr)),
        .a_data({C{ld_data}}), .b_en(w_rd), .b_addr(w_addr), .b_q(w_q));
    sa_ram #(.LANES(C), .LW(32), .DEPTH(O_D)) u_o (
        .clk, .a_we({C{o_we}}), .a_addr(o_waddr), .a_data(o_data),
        .b_en(1'b1), .b_addr(busy ? o_raddr : O_AW'(rd_addr)), .b_q(o_q));
    assign rd_data = o_q[32*rd_lane[LC-1:0] +: 32];

    // ---- configuration ---------------------------------------------------------------
    logic [15:0] m_len, period;
    logic [11:0] kt_n, nt_n;

    typedef enum logic [2:0] {IDLE, CFG, PRO, RUN, FLUSH} state_t;
    state_t st;
    assign busy = (st != IDLE);

    // ---- tile loop: tile (nt, kt), position pc of period ---------------------------
    logic [15:0] pc;
    logic [11:0] kt, nt;
    logic [19:0] a_ptr, o_mbase;
    logic        last_tile;
    assign last_tile = (kt == kt_n - 12'd1) && (nt == nt_n - 12'd1);

    logic act_v, act_swap;
    assign act_v    = (st == RUN) && pc < m_len;
    assign act_swap = (st == RUN) && pc == 16'd0;
    assign a_rd     = act_v;
    assign a_addr   = A_AW'(a_ptr);

    // weight loader: R reads in a row, started once per tile (and once up front)
    logic           wl_go, wl_on;
    logic [LR-1:0]  wl_row;
    logic [19:0]    w_ptr;
    assign wl_go  = (st == PRO && pc == 16'd0)
                 || (st == RUN && pc == 16'(C - 2) && !last_tile);
    assign w_rd   = wl_on;
    assign w_addr = W_AW'(w_ptr);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) wl_on <= 1'b0;
        else if (st == CFG) begin
            wl_on <= 1'b0; w_ptr <= '0; wl_row <= '0;
        end else begin
            // with P == R the next start comes in the same cycle as the last read
            if (wl_on) begin
                w_ptr  <= w_ptr + 20'd1;
                wl_row <= wl_row + 1'b1;
                if (wl_row == LR'(R - 1)) wl_on <= 1'b0;
            end
            if (wl_go) begin
                wl_on <= 1'b1; wl_row <= '0;
            end
        end
    end
    // Reads are the R cycles after wl_go, so row i of tile t+1 is read at pc = C-1+i of
    // tile t and written into the array at F+C+1+i: the first cycle ws_array allows
    // (E+i+C-1, E = F+2). The last allowed is E'+i-1, so P >= C. In PRO the rows are
    // read at pc = 1 .. R, long before tile 0 needs them.

    // ---- read pipeline: issue F, RAM data F+1, edge registers F+2 -------------------
    logic        av_q, as_q, wv_q;
    logic [LR-1:0] wr_q;
    logic [8*R-1:0] e_act;
    logic           e_swap;
    // a row's write enable drives the shadow-weight clock enable of all C PEs in it (the
    // DSP48's B1 register once mapped); lets Vivado copy it for arrays wider than 32
    (* max_fanout = 32 *) logic [R-1:0] e_wwe;
    logic [8*C-1:0] e_wdata;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            av_q <= 1'b0; as_q <= 1'b0; wv_q <= 1'b0; e_swap <= 1'b0; e_wwe <= '0;
        end else begin
            av_q   <= act_v;
            as_q   <= act_swap;
            wv_q   <= wl_on;
            e_swap <= as_q;
            e_wwe  <= wv_q ? R'(1) << wr_q : '0;
        end
    end
    always_ff @(posedge clk) begin
        wr_q    <= wl_row;
        e_act   <= av_q ? a_q : '0;
        e_wdata <= w_q;
    end

    logic signed [31:0] out [C];
    ws_array #(.N(R), .M(C)) u_array (
        .clk, .rst_n, .swap(e_swap), .act(e_act), .w_we(e_wwe), .w_data(e_wdata), .out(out));

    // ---- accumulate: out for position m (issued at F) is valid at F+R+C+3 ------------
    // A delay line carries (valid, first k tile, address) alongside. The output RAM is
    // read one cycle ahead so the old sum arrives with the new partial sum.
    localparam int OL = R + C + 3;
    logic [OL-1:0] dl_v;
    logic [OL-1:0]            dl_k0;
    logic [OL-1:0][O_AW-1:0]  dl_a;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) dl_v <= '0;
        else        dl_v <= OL'({dl_v, act_v});
    end
    always_ff @(posedge clk) begin
        dl_k0 <= {dl_k0[OL-2:0], kt == 12'd0};
        dl_a  <= {dl_a[OL-2:0], O_AW'(o_mbase + 20'(pc))};
    end
    assign o_raddr = dl_a[OL-2];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) o_we <= 1'b0;
        else        o_we <= dl_v[OL-1];
    end
    // When the tile period is 2 (a 2x2 array and M <= 2) the next k tile reads a sum in
    // the same cycle this one writes it, and the RAM returns the old value. Forward the
    // write instead (found by formal/systolic ws_m1).
    logic            byp;
    logic [32*C-1:0] byp_data, old;
    always_ff @(posedge clk) begin
        byp      <= o_we && o_waddr == o_raddr;
        byp_data <= o_data;
    end
    assign old = byp ? byp_data : o_q;
    always_ff @(posedge clk) begin
        o_waddr <= dl_a[OL-1];
        for (int j = 0; j < C; j++)
            o_data[32*j +: 32] <= dl_k0[OL-1] ? out[j] : old[32*j +: 32] + out[j];
    end

    // ---- control -------------------------------------------------------------------------
    logic [7:0] fcnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; done <= 1'b0;
        end else begin
            done <= 1'b0;
            case (st)
            IDLE: if (start && (cfg_m == '0 || cfg_k == '0 || cfg_n == '0)) begin
                done <= 1'b1;              // nothing to do
            end else if (start) begin
                m_len  <= cfg_m;
                kt_n   <= 12'((13'(cfg_k) + 13'(R - 1)) >> LR);
                nt_n   <= 12'((13'(cfg_n) + 13'(C - 1)) >> LC);
                period <= (cfg_m > 16'(R) && cfg_m > 16'(C)) ? cfg_m : (R > C ? 16'(R) : 16'(C));
                st     <= CFG;
            end
            CFG: begin
                kt <= '0; nt <= '0; pc <= '0;
                a_ptr <= '0; o_mbase <= '0;
                st <= PRO;
            end
            PRO: begin                     // first weight tile: R rows
                pc <= pc + 16'd1;
                if (pc == 16'(R)) begin pc <= '0; st <= RUN; end
            end
            RUN: begin
                pc <= pc + 16'd1;
                if (act_v) a_ptr <= a_ptr + 20'(kt_n);
                if (pc == period - 16'd1) begin
                    pc <= '0;
                    if (last_tile) begin
                        fcnt <= '0; st <= FLUSH;
                    end else if (kt != kt_n - 12'd1) begin
                        kt <= kt + 12'd1;
                        a_ptr <= 20'(kt) + 20'd1;
                    end else begin
                        kt <= '0; nt <= nt + 12'd1;
                        a_ptr <= '0;
                        o_mbase <= o_mbase + 20'(m_len);
                    end
                end
            end
            FLUSH: begin
                fcnt <= fcnt + 8'd1;
                if (fcnt == 8'(OL + 2)) begin done <= 1'b1; st <= IDLE; end
            end
            default: st <= IDLE;
            endcase
        end
    end
endmodule

// Reconstruction of one 8x8 block per command from the parser (mp_vld): the inverse DCT of its
// coefficients (if coded), the motion-compensated prediction from the reference picture(s), the
// sum, clipped to 0..255, written into the picture being decoded.
//
// IDCT: rows of the coefficient buffer, then columns, through one mp_idct1d (about 22 clocks).
// Prediction: always the 9x9 pixels around the block from each reference used (81 reads, one a
// clock, each reference in its own frame buffer so both go at once), coordinates clamped to the
// coded picture as a decoder replicates the edge. A pixel's four neighbours come out of the
// stream through 1-, 9- and 10-deep delays, so every half-pel case (and the forward/backward
// average) gives the pixel at the same clock, and the 64 results are written as they appear.
// About 115 clocks a block, 700 a macroblock (300 macroblocks: ~4 ms at 50 MHz).
module mp_recon import mp_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [4:0]  mbw,
    input  logic [3:0]  mbh,
    // commands
    input  rcmd_t       cmd,
    input  logic        cmd_valid,
    output logic        cmd_ready,
    // coefficient buffers (written by mp_vld)
    input  logic        cw_en,
    input  logic        cw_sel,
    input  logic [5:0]  cw_pos,
    input  logic signed [11:0] cw_val,
    input  logic        clr_en,
    input  logic        clr_sel,
    output logic [1:0]  cbusy,         // the buffer's block is waiting for, or in, the IDCT
    output logic        idle,
    // frame buffers (mp_fbuf): reads from the forward / backward reference, writes to the target
    output logic [FB_AW-1:0] fa_addr,
    output logic [FB_AW-1:0] fb_addr,
    input  logic [7:0]  fa_data,       // FB_LAT clocks after the address
    input  logic [7:0]  fb_data,
    output logic        w_en,
    output logic [FB_AW-1:0] w_addr,
    output logic [7:0]  w_data
);
    // ---- coefficient buffers, transpose buffer, residual ----------------------------------
    logic signed [11:0] cb [2][64];
    logic signed [15:0] tm [64];        // after the row pass
    logic signed [11:0] rs [64];        // after the column pass: the residual

    typedef enum logic [2:0] {R_IDLE, R_ROW, R_COLW, R_COL, R_MCW, R_MC, R_DRAIN} rst_t;
    rst_t  st;
    rcmd_t c;
    logic [3:0] k;                     // row / column fed
    logic [6:0] cnt;
    assign cmd_ready = st == R_IDLE;
    assign idle      = st == R_IDLE;

    // the 1-D transform
    logic               i_v, i_col, i_dc, o_v, o_col, o_dc;
    logic [2:0]         i_tag, o_tag;
    logic signed [16:0] i_x [8];
    logic signed [16:0] o_x0;
    logic signed [35:0] o_s [8];
    mp_idct1d u_idct (
        .clk, .in_v (i_v), .in_col (i_col), .in_tag (i_tag), .in_dc (i_dc), .x (i_x),
        .out_v (o_v), .out_col (o_col), .out_tag (o_tag), .out_dc (o_dc), .out_x0 (o_x0), .s (o_s)
    );
    always_comb begin
        i_v = 1'b0; i_col = 1'b0; i_tag = k[2:0]; i_dc = 1'b1;
        for (int n = 0; n < 8; n++) i_x[n] = '0;
        if (st == R_ROW) begin
            i_v = 1'b1;
            for (int n = 0; n < 8; n++) i_x[n] = 17'(cb[c.csel][{k[2:0], 3'(n)}]);
            for (int n = 1; n < 8; n++) if (cb[c.csel][{k[2:0], 3'(n)}] != 0) i_dc = 1'b0;
        end else if (st == R_COL) begin
            i_v = 1'b1; i_col = 1'b1; i_dc = 1'b0;
            for (int n = 0; n < 8; n++) i_x[n] = 17'(tm[{3'(n), k[2:0]}]);
        end
    end
    always_ff @(posedge clk) begin
        if (clr_en) for (int n = 0; n < 64; n++) cb[clr_sel][n] <= '0;
        if (cw_en) cb[cw_sel][cw_pos] <= cw_val;
        if (o_v && !o_col)
            for (int n = 0; n < 8; n++)
                tm[{o_tag, 3'(n)}] <= o_dc ? 16'(o_x0 <<< 3) : o_s[n][26:11];
        if (o_v && o_col)
            for (int n = 0; n < 8; n++) rs[{3'(n), o_tag}] <= o_s[n][31:20];
    end

    // ---- the block's place and vectors -------------------------------------------------
    logic               luma;
    logic [8:0]         x0, wl;        // block origin, last column of the coded picture
    logic [7:0]         y0, hl;
    logic [FB_AW-1:0]   base;
    logic signed [12:0] vfx, vfy, vbx, vby;   // vectors for this plane, half pels
    function automatic logic signed [12:0] half_tz(input logic signed [12:0] v);
        return $signed(v + $signed({12'd0, v[12]})) >>> 1;   // C's v / 2 (toward zero)
    endfunction
    always_comb begin
        luma = c.blk < 3'd4;
        if (luma) begin
            x0 = {c.mbx, 4'd0} + {5'd0, c.blk[0], 3'd0};
            y0 = {c.mby, 4'd0} + {4'd0, c.blk[1], 3'd0};
            wl = {mbw, 4'd0} - 9'd1;
            hl = {mbh, 4'd0} - 8'd1;
            base = '0;
            vfx = c.mvfx; vfy = c.mvfy; vbx = c.mvbx; vby = c.mvby;
        end else begin
            x0 = {1'b0, c.mbx, 3'd0};
            y0 = {1'b0, c.mby, 3'd0};
            wl = {1'b0, mbw, 3'd0} - 9'd1;
            hl = {1'b0, mbh, 3'd0} - 8'd1;
            base = (c.blk == 3'd4) ? FB_AW'(CB_BASE) : FB_AW'(CR_BASE);
            vfx = half_tz(c.mvfx); vfy = half_tz(c.mvfy); vbx = half_tz(c.mvbx); vby = half_tz(c.mvby);
        end
    end
    function automatic logic [FB_AW-1:0] pix_addr(input logic lum, input logic [FB_AW-1:0] b,
                                                  input logic [8:0] x, input logic [7:0] y);
        if (lum) return b + {y, 8'd0} + {2'd0, y, 6'd0} + FB_AW'(x);
        return b + {1'b0, y, 7'd0} + {3'd0, y, 5'd0} + FB_AW'(x);
    endfunction
    function automatic logic [8:0] clampx(input logic signed [14:0] v, input logic [8:0] lim);
        if (v < 0) return '0;
        if (v > $signed({6'd0, lim})) return lim;
        return 9'(v);
    endfunction

    // ---- tile reads: stage A (counter) -> B (clamped x, y) -> addresses out -------------------
    logic [3:0] tr, tc;                // tile row / column (0..8)
    logic       a_v;
    logic       b_v;
    logic [3:0] b_tr, b_tc;
    logic [8:0] b_fx, b_bx;
    logic [7:0] b_fy, b_by;
    logic       q_v [FB_LAT + 1];      // the tile index waiting for its data
    logic [3:0] q_tr [FB_LAT + 1];
    logic [3:0] q_tc [FB_LAT + 1];
    assign a_v = st == R_MC;
    always_ff @(posedge clk) begin
        b_v <= a_v; b_tr <= tr; b_tc <= tc;
        b_fx <= clampx(15'(x0) + 15'(vfx >>> 1) + 15'(tc), wl);
        b_bx <= clampx(15'(x0) + 15'(vbx >>> 1) + 15'(tc), wl);
        b_fy <= 8'(clampx(15'(y0) + 15'(vfy >>> 1) + 15'(tr), {1'b0, hl}));
        b_by <= 8'(clampx(15'(y0) + 15'(vby >>> 1) + 15'(tr), {1'b0, hl}));
        fa_addr <= pix_addr(luma, base, b_fx, b_fy);
        fb_addr <= pix_addr(luma, base, b_bx, b_by);
        q_v[0] <= b_v; q_tr[0] <= b_tr; q_tc[0] <= b_tc;
        for (int n = 1; n <= FB_LAT; n++) begin q_v[n] <= q_v[n-1]; q_tr[n] <= q_tr[n-1]; q_tc[n] <= q_tc[n-1]; end
    end
    // data for tile (q_tr[FB_LAT], q_tc[FB_LAT]) is on fa_data / fb_data now
    logic       d_v;
    logic [3:0] d_tr, d_tc;
    assign d_v  = q_v[FB_LAT];
    assign d_tr = q_tr[FB_LAT];
    assign d_tc = q_tc[FB_LAT];

    // ---- prediction: the four neighbours of (tr-1, tc-1) are t-10, t-9, t-1, t -------------------
    logic [7:0] shf [10], shb [10];
    function automatic logic [7:0] interp(input logic hx, input logic hy, input logic [7:0] a,
                                          input logic [7:0] b, input logic [7:0] cc, input logic [7:0] d);
        case ({hx, hy})
            2'b00:   return a;
            2'b10:   return 8'((9'(a) + 9'(b) + 9'd1) >> 1);
            2'b01:   return 8'((9'(a) + 9'(cc) + 9'd1) >> 1);
            default: return 8'((10'(a) + 10'(b) + 10'(cc) + 10'(d) + 10'd2) >> 2);
        endcase
    endfunction
    logic       p_v;
    logic [2:0] p_r, p_c;
    logic [7:0] p_f, p_b;
    always_ff @(posedge clk) begin
        if (d_v) begin
            shf[0] <= fa_data; shb[0] <= fb_data;
            for (int n = 1; n < 10; n++) begin shf[n] <= shf[n-1]; shb[n] <= shb[n-1]; end
        end
        p_v <= d_v && d_tr != 0 && d_tc != 0;
        p_r <= 3'(d_tr - 4'd1); p_c <= 3'(d_tc - 4'd1);
        p_f <= interp(vfx[0], vfy[0], shf[9], shf[8], shf[0], fa_data);
        p_b <= interp(vbx[0], vby[0], shb[9], shb[8], shb[0], fb_data);
    end

    // ---- sum, clip, write ---------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) w_en <= 1'b0;
        else        w_en <= p_v;
    end
    always_ff @(posedge clk) begin
        logic [8:0] pred;
        logic signed [13:0] v;
        if (c.intra)               pred = 9'd0;
        else if (c.gray)           pred = 9'd128;
        else if (c.fwd && c.bwd)   pred = (9'(p_f) + 9'(p_b) + 9'd1) >> 1;
        else if (c.fwd)            pred = 9'(p_f);
        else                       pred = 9'(p_b);
        v = 14'(pred) + (c.coded ? 14'(rs[{p_r, p_c}]) : 14'sd0);
        w_data <= (v < 0) ? 8'd0 : (v > 14'sd255) ? 8'd255 : 8'(v);
        w_addr <= pix_addr(luma, base, x0 + 9'(p_c), y0 + 8'(p_r));
    end

    // ---- the block's steps ---------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= R_IDLE; c <= '0; k <= '0; cnt <= '0; tr <= '0; tc <= '0; cbusy <= '0;
        end else begin
            if (cmd_valid && cmd_ready && cmd.coded) cbusy[cmd.csel] <= 1'b1;
            case (st)
                R_IDLE: if (cmd_valid) begin
                    c <= cmd; k <= '0;
                    st <= cmd.coded ? R_ROW : R_MC;
                    tr <= '0; tc <= '0;
                end
                R_ROW: begin
                    k <= k + 1'b1;
                    if (k == 4'd7) begin cbusy[c.csel] <= 1'b0; st <= R_COLW; cnt <= '0; end
                end
                R_COLW: begin                 // the last row's result is in tm 3 clocks later
                    cnt <= cnt + 1'b1;
                    if (cnt == 7'd3) begin st <= R_COL; k <= '0; end
                end
                R_COL: begin
                    k <= k + 1'b1;
                    if (k == 4'd7) begin st <= R_MCW; cnt <= '0; end
                end
                R_MCW: begin
                    cnt <= cnt + 1'b1;
                    if (cnt == 7'd3) st <= R_MC;
                end
                R_MC: begin
                    if (tc == 4'd8) begin
                        tc <= '0;
                        if (tr == 4'd8) begin st <= R_DRAIN; cnt <= '0; end
                        else tr <= tr + 1'b1;
                    end else tc <= tc + 1'b1;
                end
                default: begin                // R_DRAIN: the last pixel is written
                    cnt <= cnt + 1'b1;
                    if (cnt == 7'(FB_LAT + 4)) st <= R_IDLE;
                end
            endcase
        end
    end
endmodule

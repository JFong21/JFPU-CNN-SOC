// 8x8 forward DCT, rows then columns, one sample a clock, as jpeg_model.dct_blocks:
//   R[y][u] = (sum_n C[u][n] x[y][n] + 2^10) >> 11          (rows; 12-bit results)
//   F8[v][u] = (sum_y C[v][y] R[y][u] + 2^11) >> 12          (columns; 8 x the DCT, 15 bits)
//
// Row stage: the samples of a row come in one per clock; eight multiply-accumulators (one per
// output u) each add C[u][n] x[n]. After the row's 8th sample the eight sums are rounded into a
// holding register and written to the transpose RAM over the next 8 clocks, while the next row
// accumulates. Column stage: once a whole block is in the transpose RAM, it reads it a column at
// a time (64 clocks), with the same eight accumulators, into the coefficient RAM. Both RAMs are
// double buffered (two block halves), so a block can enter while the one before it moves on.
//
// Flow control is per block. take says jpeg_strip may start a block: the transpose half the
// next block will fill is free. blk_start (the strip's first read) reserves it; the samples
// follow 2 clocks later. The column stage starts a block when a transpose half is full and a
// coefficient half is free. The quantizer reads a full coefficient half at its own pace
// (cf_avail / cf_rd / cf_addr -> cf_data the next clock) and frees it with cf_done.
module jpeg_dct (
    input  logic                clk,
    input  logic                rst_n,
    output logic                take,
    input  logic                blk_start,
    input  logic                smp_valid,
    input  logic signed [8:0]   smp,
    input  logic                smp_first,
    input  logic [10:0]         smp_tag,     // {comp[1:0], ffirst, flast, q[6:0]}, with smp_first
    // the quantizer's side
    output logic                cf_avail,    // a block's coefficients are ready
    output logic [10:0]         cf_tag,
    input  logic                cf_rd,
    input  logic [5:0]          cf_addr,     // natural order, v*8 + u
    output logic signed [14:0]  cf_data,
    input  logic                cf_done      // that block is read: free its half
);
    import jpeg_tables_pkg::*;
    localparam logic [1:0] FREE = 2'd0, FILL = 2'd1, FULL = 2'd2;

    // ---- transpose RAM ---------------------------------------------------------------------
    logic signed [11:0] tp_mem [128];
    logic               tp_we;
    logic [6:0]         tp_wa, tp_ra;
    logic signed [11:0] tp_wd, tp_rd;
    always_ff @(posedge clk) begin
        if (tp_we) tp_mem[tp_wa] <= tp_wd;
        tp_rd <= tp_mem[tp_ra];
    end
    // ---- coefficient RAM -------------------------------------------------------------------
    logic signed [14:0] cf_mem [128];
    logic               cf_we;
    logic [6:0]         cf_wa;
    logic signed [14:0] cf_wd;
    logic               qh;                      // the half the quantizer reads
    always_ff @(posedge clk) begin
        if (cf_we) cf_mem[cf_wa] <= cf_wd;
        if (cf_rd) cf_data <= cf_mem[{qh, cf_addr}];
    end

    logic [1:0]  tp_st [2];
    logic [1:0]  cf_st [2];
    logic [10:0] tp_tag [2];
    logic [10:0] cf_tags [2];
    logic        rh;                              // transpose half the next block reserves
    assign take = tp_st[rh] == FREE;

    // ---- row stage --------------------------------------------------------------------------
    logic [5:0]          sc;                      // sample in the block
    logic                wh;                      // transpose half this block fills
    logic signed [23:0]  acc [8];
    logic signed [11:0]  hold [8];
    logic [3:0]          h_cnt;                   // writes left from the holding register
    logic [2:0]          h_y;
    logic                h_half, h_last;
    logic                row_full;                // pulse: a block's last row is written
    logic                row_full_half;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sc <= '0; wh <= 1'b0; h_cnt <= '0; h_y <= '0; h_half <= 1'b0; h_last <= 1'b0;
            for (int k = 0; k < 8; k++) begin acc[k] <= '0; hold[k] <= '0; end
        end else begin
            if (smp_valid) begin
                for (int k = 0; k < 8; k++) begin
                    logic signed [23:0] a;
                    a = (sc[2:0] == 3'd0 ? 24'sd0 : acc[k]) + 24'(DCT_C[k * 8 + 32'(sc[2:0])] * smp);
                    acc[k] <= a;
                    if (sc[2:0] == 3'd7) hold[k] <= 12'((a + 24'sd1024) >>> 11);
                end
                sc <= sc + 1'b1;
                if (sc[2:0] == 3'd7) begin
                    h_cnt  <= 4'd8;
                    h_y    <= sc[5:3];
                    h_half <= wh;
                    h_last <= sc == 6'd63;
                end
                if (sc == 6'd63) wh <= !wh;
            end
            if (!(smp_valid && sc[2:0] == 3'd7) && h_cnt != 0) h_cnt <= h_cnt - 1'b1;
        end
    end
    always_ff @(posedge clk) if (smp_valid && smp_first) tp_tag[wh] <= smp_tag;
    always_comb begin
        tp_we         = h_cnt != 0;
        tp_wa         = {h_half, h_y, 3'(4'd8 - h_cnt)};
        tp_wd         = hold[3'(4'd8 - h_cnt)];
        row_full      = h_cnt == 4'd1 && h_last;
        row_full_half = h_half;
    end

    // ---- column stage -----------------------------------------------------------------------
    logic                ch, coh;                 // halves the next column block reads / writes
    logic                c_run;
    logic [5:0]          cj;                      // read in the block: u = cj[5:3], y = cj[2:0]
    logic                c_rh, c_wh;              // this block's halves
    logic                c_start, c_end;
    assign c_start = !c_run && tp_st[ch] == FULL && cf_st[coh] == FREE;   // 65 clocks a block
    assign c_end   = c_run && cj == 6'd63;
    assign tp_ra   = c_start ? {ch, 6'd0} : {c_rh, cj[2:0], cj[5:3]};

    // the read address is registered by the RAM; the data comes the next clock
    logic                d_v;
    logic [2:0]          d_y, d_u;
    logic                d_wh;
    logic signed [26:0]  acc2 [8];
    logic signed [14:0]  hold2 [8];
    logic [3:0]          g_cnt;
    logic [2:0]          g_u;
    logic                g_half, g_last;
    logic                col_full;
    logic                col_full_half;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ch <= 1'b0; coh <= 1'b0; c_run <= 1'b0; cj <= '0; c_rh <= 1'b0; c_wh <= 1'b0;
            d_v <= 1'b0; d_y <= '0; d_u <= '0; d_wh <= 1'b0;
            g_cnt <= '0; g_u <= '0; g_half <= 1'b0; g_last <= 1'b0;
            for (int k = 0; k < 8; k++) begin acc2[k] <= '0; hold2[k] <= '0; end
        end else begin
            // reads
            if (c_start) begin
                c_run <= 1'b1; cj <= 6'd1; c_rh <= ch; c_wh <= coh; ch <= !ch; coh <= !coh;
            end else if (c_end) begin
                c_run <= 1'b0; cj <= '0;
            end else if (c_run) begin
                cj <= cj + 1'b1;
            end
            d_v  <= c_start || c_run;
            d_y  <= c_start ? 3'd0 : cj[2:0];
            d_u  <= c_start ? 3'd0 : cj[5:3];
            d_wh <= c_start ? coh : c_wh;
            // accumulate
            if (d_v) begin
                for (int k = 0; k < 8; k++) begin
                    logic signed [26:0] a;
                    a = (d_y == 3'd0 ? 27'sd0 : acc2[k]) + 27'(DCT_C[k * 8 + 32'(d_y)] * tp_rd);
                    acc2[k] <= a;
                    if (d_y == 3'd7) hold2[k] <= 15'((a + 27'sd2048) >>> 12);
                end
                if (d_y == 3'd7) begin
                    g_cnt  <= 4'd8;
                    g_u    <= d_u;
                    g_half <= d_wh;
                    g_last <= d_u == 3'd7;
                end
            end
            if (!(d_v && d_y == 3'd7) && g_cnt != 0) g_cnt <= g_cnt - 1'b1;
        end
    end
    always_comb begin
        cf_we         = g_cnt != 0;
        cf_wa         = {g_half, 3'(4'd8 - g_cnt), g_u};
        cf_wd         = hold2[3'(4'd8 - g_cnt)];
        col_full      = g_cnt == 4'd1 && g_last;
        col_full_half = g_half;
    end

    // ---- half bookkeeping -------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rh <= 1'b0; qh <= 1'b0;
            tp_st[0] <= FREE; tp_st[1] <= FREE; cf_st[0] <= FREE; cf_st[1] <= FREE;
        end else begin
            for (int h = 0; h < 2; h++) begin
                if (blk_start && rh == 1'(h))             tp_st[h] <= FILL;
                if (row_full && row_full_half == 1'(h))   tp_st[h] <= FULL;
                if (c_end && c_rh == 1'(h))               tp_st[h] <= FREE;
                if (c_start && coh == 1'(h))              cf_st[h] <= FILL;
                if (col_full && col_full_half == 1'(h))   cf_st[h] <= FULL;
                if (cf_done && qh == 1'(h))               cf_st[h] <= FREE;
            end
            if (blk_start) rh <= !rh;
            if (cf_done)   qh <= !qh;
        end
    end
    always_ff @(posedge clk) if (c_start) cf_tags[coh] <= tp_tag[ch];
    assign cf_avail = cf_st[qh] == FULL;
    assign cf_tag   = cf_tags[qh];
endmodule

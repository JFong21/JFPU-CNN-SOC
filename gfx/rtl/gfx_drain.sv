// Tile writer: reads a finished 32x32 tile out of its block RAM buffer, one pixel per clock, packs
// eight RGB565 pixels into each 128-bit DDR2 word and queues the words for the bridge, and
// clears every pixel it has read ({bg, Z = 0xFFFF}) one clock later, so the buffer is ready for
// the tile after next. The last tile row of the screen has only FB_H - 7*32 = 16 rows.
// Framebuffer layout: pixel (x, y) at byte base + 640 y + 2 x, so word base/16 + 40 y + x/8,
// pixel x%8 at bits [16 (x%8) +: 16].
// clear: clear both buffers at once (1024 clocks, no reads, no DDR2 writes), before a render.
module gfx_drain
    import gfx_pkg::*;
#(
    parameter int AW    = 23,           // DDR2 word address bits
    parameter int DEPTH = 16            // write queue entries
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          start,
    input  logic          clear,
    input  logic          buf_i,
    input  logic [3:0]    tx,
    input  logic [2:0]    ty,
    input  logic [AW-1:0] fb_word,      // framebuffer base, in 16-byte words
    input  logic [15:0]   bg,
    output logic          busy,
    // tile buffer port
    output logic          d_sel,        // the buffer read and cleared
    output logic          d_both,       // clear: write both buffers
    output logic [9:0]    d_raddr,
    input  logic [31:0]   d_q,
    output logic          d_we,
    output logic [9:0]    d_waddr,
    output logic [31:0]   d_wdata,
    // to DDR2
    output logic          w_valid,
    input  logic          w_ready,
    output logic [AW-1:0] w_addr,
    output logic [127:0]  w_data,
    output logic          w_idle        // nothing queued
);
    localparam int QA = $clog2(DEPTH);
    localparam int LAST_ROWS = FB_H - (TILES_Y - 1) * TILE;

    logic        act, clr, sel;
    logic [3:0]  t_x;
    logic [2:0]  t_y;
    logic [10:0] a;                       // {row, word, pixel}, one past the end = done
    logic [10:0] a_end;
    logic        rd_v;                    // a read issued last clock
    logic [9:0]  rd_a;
    logic [111:0] sh;                     // pixels 0..6 of the word being packed
    logic [QA:0] qcnt;
    logic        push;
    logic [AW-1:0] push_addr;
    logic [127:0]  push_data;

    assign a_end = (!clr && t_y == 3'(TILES_Y - 1)) ? 11'(LAST_ROWS * 32) : 11'd1024;

    // a word starts only with room for it and the one still being packed
    logic go;
    assign go = act && (clr || a[2:0] != 3'd0 || qcnt <= (QA+1)'(DEPTH - 3)) && a != a_end;

    assign busy    = act || rd_v;
    assign d_sel   = sel;
    assign d_both  = clr && act;
    assign d_raddr = a[9:0];
    // clear: the address itself; drain: the pixel read last clock
    assign d_we    = clr ? go : rd_v;
    assign d_waddr = clr ? a[9:0] : rd_a;
    assign d_wdata = {bg, 16'hFFFF};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            act  <= 1'b0;
            clr  <= 1'b0;
            sel  <= 1'b0;
            t_x  <= '0;
            t_y  <= '0;
            a    <= '0;
            rd_v <= 1'b0;
            rd_a <= '0;
            sh   <= '0;
        end else begin
            rd_v <= go && !clr;
            rd_a <= a[9:0];
            if (start && !busy) begin
                act <= 1'b1;
                clr <= clear;
                sel <= buf_i;
                t_x <= tx;
                t_y <= ty;
                a   <= '0;
            end else if (act) begin
                if (go) a <= a + 1'b1;
                if (a == a_end) act <= 1'b0;
            end
            if (rd_v) sh <= {d_q[31:16], sh[111:16]};
        end
    end

    // the word is complete when pixel 7's read returns
    logic [4:0] row;
    assign row       = rd_a[9:5];
    assign push      = rd_v && rd_a[2:0] == 3'd7;
    assign push_data = {d_q[31:16], sh};
    assign push_addr = fb_word + AW'({t_y, row} * ROW_WORDS) + AW'({t_x, rd_a[4:3]});

    // ---- write queue ----------------------------------------------------------------------------
    logic [AW+127:0] q [DEPTH];
    logic [QA-1:0]   wp, rp;
    always_ff @(posedge clk) if (push) q[wp] <= {push_addr, push_data};
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wp   <= '0;
            rp   <= '0;
            qcnt <= '0;
        end else begin
            if (push) wp <= wp + 1'b1;
            if (w_valid && w_ready) rp <= rp + 1'b1;
            qcnt <= qcnt + (QA+1)'(push) - (QA+1)'(w_valid && w_ready);
        end
    end
    assign w_valid = qcnt != '0;
    assign {w_addr, w_data} = q[rp];
    assign w_idle  = qcnt == '0;
endmodule

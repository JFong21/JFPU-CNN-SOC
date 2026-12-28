// Picture unit (PPU): 160x144, 4 shades, one pixel per dot (T-cycle), from Pan Docs
// ("Rendering", "Pixel FIFO", "OAM scan", "STAT", "LCDC", "Mode 3 length").
//
// Line = 456 dots; lines 0-143 draw, 144-153 are vertical blank (mode 1).
//   mode 2, dots 0-79   OAM scan: one entry per 2 dots, the first 10 sprites on this line
//   mode 3, dot 80..    pixel FIFO: 160 pixels out, 172 dots at least
//   mode 0              until dot 455
//
// Mode 3, one dot at a time (order inside a dot matters for the length of mode 3):
//   1. sprite stage: a sprite starts at this pixel (X == px + 8; at px 0 also X = 1..7)?
//      Its fetch (6 dots) starts once the BG fetcher has reached step 4 or is holding a
//      finished tile, and the BG FIFO is not empty; the BG fetcher and the FIFO stop meanwhile.
//      So a sprite costs 6 + max(0, 5 - ((X + SCX) mod 8)) dots, 6 for the next one at the
//      same place (Pan Docs "OBJ penalty algorithm").
//   2. window: WX == px + 7 (or px 0 and WX < 7): clear the BG FIFO, restart the fetcher on
//      the window map (6 dots before the next pixel).
//   3. BG fetcher: steps 0-1 tile number, 2-3 data low, 4-5 data high, 6 push (only into an
//      empty FIFO). The first fetch of each line is thrown away (6 dots).
//   4. pixel: pop the BG FIFO (and the sprite FIFO); the first SCX mod 8 pixels are dropped.
//   SCX = 0, no sprites, no window: first pixel at dot 92, last at dot 251, mode 0 at 252.
//
// VRAM is read through port B of the VRAM block RAM (registered: address in one dot, data the
// next). OAM lives here as flops: the scan and the sprite fetch read whole 4-byte entries.
module gb_ppu (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        ce,              // dot
    input  logic        mce,
    // registers FF40-FF4B (FF46 is the DMA, outside)
    input  logic        reg_we,          // at mce
    input  logic [3:0]  reg_a,
    input  logic [7:0]  reg_wd,
    output logic [7:0]  reg_q,
    // VRAM port B
    output logic [12:0] vram_a,
    input  logic [7:0]  vram_q,
    // OAM: write port (CPU or DMA, at mce) and CPU read
    input  logic        oam_we,
    input  logic [7:0]  oam_wa,
    input  logic [7:0]  oam_wd,
    input  logic [7:0]  oam_ra,
    output logic [7:0]  oam_q,
    // CPU access windows
    output logic        vram_blk,        // mode 3
    output logic        oam_blk,         // mode 2 or 3
    // interrupts (pulses)
    output logic        irq_vbl,
    output logic        irq_stat,
    // pixels
    output logic        pix_we,
    output logic [7:0]  pix_x,
    output logic [7:0]  pix_y,
    output logic [1:0]  pix_c,           // shade 0 (white) .. 3 (black)
    output logic        frame,           // pulse at the start of vertical blank
    output logic        lcd_on
);
    // ---------------------------------------------------------------- registers
    logic [7:0] lcdc, scy, scx, lyc, bgp, obp0, obp1, wy, wx;
    logic [3:0] stat_en;                 // STAT bits 6:3
    logic [7:0] ly;
    logic [8:0] dot;
    logic       first_line;              // first line after the LCD was turned on
    logic [1:0] mode;
    logic       stat_line;

    wire [7:0] ly_r = (ly == 8'd153 && dot >= 9'd4) ? 8'd0 : ly;   // line 153 reads 0 early
    wire       coinc = (ly_r == lyc);

    always_comb begin
        case (reg_a)
            4'h0: reg_q = lcdc;
            4'h1: reg_q = {1'b1, stat_en, lcdc[7] ? coinc : 1'b0, lcdc[7] ? mode : 2'd0};
            4'h2: reg_q = scy;
            4'h3: reg_q = scx;
            4'h4: reg_q = lcdc[7] ? ly_r : 8'd0;
            4'h5: reg_q = lyc;
            4'h7: reg_q = bgp;
            4'h8: reg_q = obp0;
            4'h9: reg_q = obp1;
            4'hA: reg_q = wy;
            4'hB: reg_q = wx;
            default: reg_q = 8'hFF;
        endcase
    end

    // ---------------------------------------------------------------- OAM
    logic [7:0] oam [160];
    always_ff @(posedge clk) if (oam_we && oam_wa < 8'd160) oam[oam_wa] <= oam_wd;
    assign oam_q = (oam_ra < 8'd160) ? oam[oam_ra] : 8'h00;

    // ---------------------------------------------------------------- line state
    localparam int NS = 10;
    logic [7:0] s_x   [NS];
    logic [7:0] s_y   [NS];
    logic [5:0] s_idx [NS];
    logic [3:0] s_n;
    logic [NS-1:0] s_done;

    logic       drawing;                 // mode 3
    logic [7:0] px;
    logic [7:0] bg_lo, bg_hi;            // BG FIFO, MSB = next pixel
    logic [3:0] bg_n;
    logic [7:0] sp_lo, sp_hi, sp_pal, sp_pri;   // sprite FIFO, MSB = next pixel
    logic [2:0] f_step;
    logic       f_first, f_win;
    logic [4:0] f_x;
    logic [7:0] f_tile, f_lo, f_hi;
    logic [2:0] disc;                    // pixels still to drop (SCX mod 8, or 7 - WX)
    logic       win_act, wy_hit, win_used;
    logic [7:0] win_ly;
    logic       sf_act;
    logic [2:0] sf_step;
    logic [3:0] sf_i;
    logic [7:0] sf_lo;
    logic       stat_line_q;

    wire h16 = lcdc[2];

    // sprite that starts at this pixel (lowest buffer index first)
    logic       sp_pend;
    logic [3:0] sp_sel;
    always_comb begin
        sp_pend = 1'b0; sp_sel = 4'd0;
        for (int i = NS - 1; i >= 0; i--) begin
            if (i < s_n && !s_done[i] && lcdc[1] && disc == 3'd0 &&
                ((s_x[i] == px + 8'd8) || (px == 8'd0 && s_x[i] != 8'd0 && s_x[i] < 8'd8))) begin
                sp_pend = 1'b1; sp_sel = 4'(i);
            end
        end
    end

    // mode 3 decisions for this dot (see the header for the order)
    logic ready, push, sp_start, win_go;
    always_comb begin
        push     = (f_step == 3'd6) && (bg_n == 4'd0) && !f_first;
        ready    = (f_step == 3'd4 || f_step == 3'd5 || f_step == 3'd6) && bg_n != 4'd0;
        sp_start = drawing && !sf_act && sp_pend && ready;
        win_go   = drawing && !sf_act && !sp_pend && !win_act && lcdc[5] && wy_hit &&
                   ((disc == 3'd0 && wx == px + 8'd7) || (px == 8'd0 && wx < 8'd7 && !f_first));
    end

    // the sprite being fetched
    wire [5:0] cur_i   = s_idx[sf_i];
    wire [7:0] cur_x   = oam[{cur_i, 2'b01}];
    wire [7:0] cur_t   = oam[{cur_i, 2'b10}];
    wire [7:0] cur_at  = oam[{cur_i, 2'b11}];
    wire [7:0] s_row0  = ly + 8'd16 - s_y[sf_i];
    wire [3:0] s_row   = cur_at[6] ? (h16 ? 4'd15 : 4'd7) - s_row0[3:0] : s_row0[3:0];
    wire [7:0] s_tile  = h16 ? {cur_t[7:1], s_row[3]} : cur_t;
    wire [12:0] s_addr = {1'b0, s_tile, s_row[2:0], 1'b0};

    // BG / window fetch addresses
    wire [7:0]  bg_y    = ly + scy;
    wire        fw      = f_win || win_go;          // window start: read the window map now
    wire [4:0]  map_col = win_go ? 5'd0 : f_win ? f_x : f_x + scx[7:3];
    wire [4:0]  map_row = fw ? win_ly[7:3] : bg_y[7:3];
    wire [2:0]  t_row   = f_win ? win_ly[2:0] : bg_y[2:0];
    wire        map_sel = fw ? lcdc[6] : lcdc[3];
    wire [12:0] map_a   = {2'b11, map_sel, map_row, map_col};
    wire [12:0] dat_a   = {!(lcdc[4] | f_tile[7]), f_tile, t_row, 1'b0};

    always_comb begin
        if (sf_act) vram_a = (sf_step >= 3'd4) ? (s_addr | 13'd1) : s_addr;
        else if (win_go) vram_a = map_a;
        else case (f_step)
            3'd0, 3'd1: vram_a = map_a;
            3'd2, 3'd3: vram_a = dat_a;
            default:    vram_a = dat_a | 13'd1;
        endcase
    end

    // OAM scan candidate
    wire [5:0] scan_i = dot[6:1];
    wire [7:0] scan_y = oam[{scan_i, 2'b00}];
    wire [7:0] scan_x = oam[{scan_i, 2'b01}];
    wire [8:0] ly16   = {1'b0, ly} + 9'd16;
    wire       scan_hit = (ly16 >= {1'b0, scan_y}) && (ly16 < {1'b0, scan_y} + (h16 ? 9'd16 : 9'd8));

    assign vram_blk = lcdc[7] && drawing;
    assign oam_blk  = lcdc[7] && (drawing || (mode == 2'd2));

    // x-flip
    function automatic logic [7:0] rev(input logic [7:0] v);
        return {v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]};
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lcdc <= 8'h91; scy <= 8'h00; scx <= 8'h00; lyc <= 8'h00; bgp <= 8'hFC;
            obp0 <= 8'hFF; obp1 <= 8'hFF; wy <= 8'h00; wx <= 8'h00; stat_en <= 4'h0;
            ly <= 8'd0; dot <= 9'd0; first_line <= 1'b0;
            s_n <= 4'd0; s_done <= '0; drawing <= 1'b0; px <= 8'd0;
            bg_lo <= 8'h00; bg_hi <= 8'h00; bg_n <= 4'd0;
            sp_lo <= 8'h00; sp_hi <= 8'h00; sp_pal <= 8'h00; sp_pri <= 8'h00;
            f_step <= 3'd0; f_first <= 1'b1; f_win <= 1'b0; f_x <= 5'd0;
            f_tile <= 8'h00; f_lo <= 8'h00; f_hi <= 8'h00; disc <= 3'd0;
            win_act <= 1'b0; wy_hit <= 1'b0; win_used <= 1'b0; win_ly <= 8'd0;
            sf_act <= 1'b0; sf_step <= 3'd0; sf_i <= 4'd0; sf_lo <= 8'h00;
            stat_line_q <= 1'b0;
            irq_vbl <= 1'b0; irq_stat <= 1'b0; pix_we <= 1'b0; pix_x <= 8'd0; pix_y <= 8'd0;
            pix_c <= 2'd0; frame <= 1'b0;
            for (int i = 0; i < NS; i++) begin s_x[i] <= 8'h00; s_y[i] <= 8'h00; s_idx[i] <= 6'd0; end
        end else begin

            if (mce && reg_we) begin
                case (reg_a)
                    4'h0: lcdc <= reg_wd;
                    4'h1: stat_en <= reg_wd[6:3];
                    4'h2: scy <= reg_wd;
                    4'h3: scx <= reg_wd;
                    4'h5: lyc <= reg_wd;
                    4'h7: bgp <= reg_wd;
                    4'h8: obp0 <= reg_wd;
                    4'h9: obp1 <= reg_wd;
                    4'hA: wy <= reg_wd;
                    4'hB: wx <= reg_wd;
                    default: ;
                endcase
            end

            if (!lcdc[7] && ce) begin
                // LCD off: everything parked at line 0, dot 0
                ly <= 8'd0; dot <= 9'd0; drawing <= 1'b0; first_line <= 1'b1;
                s_n <= 4'd0; wy_hit <= 1'b0; win_ly <= 8'd0; stat_line_q <= 1'b0;
            end
            if (ce) begin
                irq_vbl <= 1'b0; irq_stat <= 1'b0; pix_we <= 1'b0; frame <= 1'b0;
            end
            if (lcdc[7] && ce) begin
                // ---------------- dot counter, modes ----------------
                logic [8:0] dot_n;
                logic [7:0] ly_n;
                dot_n = dot + 9'd1;
                ly_n  = ly;
                if (dot == 9'd455) begin
                    dot_n = 9'd0;
                    ly_n  = (ly == 8'd153) ? 8'd0 : ly + 8'd1;
                    first_line <= 1'b0;
                    if (win_used) win_ly <= win_ly + 8'd1;
                    win_used <= 1'b0;
                end
                dot <= dot_n;
                ly  <= ly_n;

                // OAM scan
                if (ly < 8'd144 && dot < 9'd80) begin
                    if (dot == 9'd0) begin
                        s_n <= 4'd0; s_done <= '0;
                        if (ly == wy) wy_hit <= 1'b1;
                    end
                    if (dot[0] && scan_hit && s_n < 4'(NS)) begin
                        s_x[s_n]   <= scan_x;
                        s_y[s_n]   <= scan_y;
                        s_idx[s_n] <= scan_i;
                        s_n <= s_n + 4'd1;
                    end
                end
                if (ly < 8'd144 && dot == 9'd79) begin
                    // start mode 3 next dot
                    drawing <= 1'b1; px <= 8'd0; bg_n <= 4'd0; f_step <= 3'd0; f_first <= 1'b1;
                    f_win <= 1'b0; f_x <= 5'd0; disc <= scx[2:0]; win_act <= 1'b0;
                    sp_lo <= 8'h00; sp_hi <= 8'h00; sf_act <= 1'b0;
                end

                // ---------------- mode 3 ----------------
                if (drawing) begin
                    logic       pop;
                    logic [7:0] blo, bhi;
                    logic [3:0] bn;
                    blo = bg_lo; bhi = bg_hi; bn = bg_n;

                    // sprite fetch (BG fetcher frozen)
                    if (sp_start) begin
                        sf_act <= 1'b1; sf_step <= 3'd1; sf_i <= sp_sel;
                        // a BG read in flight is lost to the sprite's reads: redo its address
                        if (f_step[0] && f_step != 3'd7) f_step <= f_step - 3'd1;
                    end else if (sf_act) begin
                        sf_step <= sf_step + 3'd1;
                        if (sf_step == 3'd3) sf_lo <= vram_q;
                        if (sf_step == 3'd5) begin
                            // merge into the sprite FIFO: only transparent slots take pixels
                            logic [7:0] lo, hi, opaque;
                            logic [2:0] sh;
                            lo = cur_at[5] ? rev(sf_lo) : sf_lo;
                            hi = cur_at[5] ? rev(vram_q) : vram_q;
                            sh = (cur_x < 8'd8) ? 3'(8'd8 - cur_x) : 3'd0;
                            lo = lo << sh; hi = hi << sh;
                            opaque = (lo | hi) & ~(sp_lo | sp_hi);
                            sp_lo  <= (sp_lo & ~opaque) | (lo & opaque);
                            sp_hi  <= (sp_hi & ~opaque) | (hi & opaque);
                            sp_pal <= (sp_pal & ~opaque) | ({8{cur_at[4]}} & opaque);
                            sp_pri <= (sp_pri & ~opaque) | ({8{cur_at[7]}} & opaque);
                            s_done[sf_i] <= 1'b1;
                            sf_act <= 1'b0;
                        end
                    end

                    // window start: clear FIFO, fetcher restarts on the window map (step 0 now)
                    if (win_go) begin
                        win_act <= 1'b1; win_used <= 1'b1; bn = 4'd0;
                        f_win <= 1'b1; f_x <= 5'd0; f_step <= 3'd1;
                        disc <= (px == 8'd0 && wx < 8'd7) ? 3'(3'd7 - wx[2:0]) : 3'd0;
                    end else if (!sf_act && !sp_start) begin
                        // BG fetcher
                        case (f_step)
                            3'd0, 3'd2, 3'd4: f_step <= f_step + 3'd1;
                            3'd1: begin f_tile <= vram_q; f_step <= 3'd2; end
                            3'd3: begin f_lo <= vram_q; f_step <= 3'd4; end
                            3'd5: begin
                                f_hi <= vram_q;
                                if (f_first) begin f_first <= 1'b0; f_step <= 3'd0; end
                                else f_step <= 3'd6;
                            end
                            default: if (push) begin
                                blo = f_lo; bhi = f_hi; bn = 4'd8;
                                f_x <= f_x + 5'd1; f_step <= 3'd0;
                            end
                        endcase
                    end

                    // pixel out
                    pop = !sf_act && !sp_start && !sp_pend && !win_go && bn != 4'd0;
                    if (pop) begin
                        logic [1:0] bc, sc, shade;
                        bc  = {bhi[7], blo[7]};
                        blo = {blo[6:0], 1'b0}; bhi = {bhi[6:0], 1'b0}; bn = bn - 4'd1;
                        if (disc != 3'd0) disc <= disc - 3'd1;
                        else begin
                            sc = {sp_hi[7], sp_lo[7]};
                            sp_lo  <= {sp_lo[6:0], 1'b0};  sp_hi  <= {sp_hi[6:0], 1'b0};
                            sp_pal <= {sp_pal[6:0], 1'b0}; sp_pri <= {sp_pri[6:0], 1'b0};
                            if (!lcdc[0]) bc = 2'd0;
                            if (sc != 2'd0 && lcdc[1] && !(sp_pri[7] && bc != 2'd0))
                                shade = sp_pal[7] ? obp1[2*sc +: 2] : obp0[2*sc +: 2];
                            else
                                shade = bgp[2*bc +: 2];
                            pix_we <= 1'b1; pix_x <= px; pix_y <= ly; pix_c <= shade;
                            px <= px + 8'd1;
                            if (px == 8'd159) drawing <= 1'b0;
                        end
                    end
                    bg_lo <= blo; bg_hi <= bhi; bg_n <= bn;
                end

                // ---------------- interrupts ----------------
                if (ly == 8'd143 && dot == 9'd455) begin
                    irq_vbl <= 1'b1; frame <= 1'b1; wy_hit <= 1'b0; win_ly <= 8'd0;
                end

                stat_line_q <= stat_line;
                if (stat_line && !stat_line_q) irq_stat <= 1'b1;
            end
        end
    end

    // mode as the CPU sees it; the STAT interrupt line is the OR of the enabled conditions and
    // requests the interrupt on its rising edge ("STAT blocking")
    always_comb begin
        if (!lcdc[7])                                  mode = 2'd0;
        else if (ly >= 8'd144)                         mode = 2'd1;
        else if (drawing)                              mode = 2'd3;
        else if (dot < 9'd80 && !(first_line && ly == 8'd0)) mode = 2'd2;
        else                                           mode = 2'd0;
    end
    assign stat_line = lcdc[7] && ((stat_en[0] && mode == 2'd0) || (stat_en[1] && mode == 2'd1) ||
                                   (stat_en[2] && mode == 2'd2) || (stat_en[3] && coinc));

    assign lcd_on = lcdc[7];
endmodule

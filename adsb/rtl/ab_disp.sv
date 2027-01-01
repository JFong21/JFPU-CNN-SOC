// The screen (ab_model.cells and ab_model.screen): VGA 640 x 480 at 60 Hz, a pixel every other
// 50 MHz clock.
//
// Three layers: an 80 x 60 cell text memory ({attr, code}, 8 x 8 pixel cells; the chesshw font or an
// aircraft glyph), the panel's fixed text (ab_static, where a cell is empty), and on the map
// (x < 448) the trail bitmap, the receiver's cross and four range rings. Text wins, then the trail,
// the cross, the rings.
//
// The drawer rewrites the text memory in each vertical blank (~10,000 clocks of its 72,000): clear;
// each live aircraft with a position on the map: its glyph (heading in eight steps, or a ring
// without one), its callsign or address in yellow to the right, its flight level (3 digits) in green
// under that, clipped to the map; the counts; then the list, one live aircraft a row in slot order:
// address, callsign, flight level, ground speed.
//
// The trail bitmap (448 x 480 x 1) takes the tracker's dots, and is cleared (busy meanwhile,
// 215,040 clocks) when the tracker asks.
module ab_disp import ab_pkg::*; (
    input  logic           clk,
    input  logic           rst_n,
    input  logic           pix_en,
    input  logic [TW-1:0]  now,              // the stream's table time (the live test)
    input  logic [15:0]    rate,             // messages in the last second
    input  logic [15:0]    range_nm,
    output logic [5:0]     rb_addr,          // the table's port B
    input  rec_t           rb_data,
    input  logic [NAC-1:0] valid,
    input  logic           tw_en,
    input  logic [17:0]    tw_addr,
    input  logic           t_clr,
    output logic           t_busy,
    output logic           drawing,
    output logic [3:0]     vga_r, vga_g, vga_b,
    output logic           vga_hs, vga_vs
);
`include "ab_tables.svh"
`include "ch_art.svh"
    localparam int NCELL = 80 * 60;
    localparam int NTRAIL = MAP_W * MAP_H;
    localparam logic [6:0] PANEL = 7'd56;

    // ---- memories --------------------------------------------------------------------------------
    logic [7:0] cm [NCELL];
    logic       tr [NTRAIL];
    logic       cw_en;
    logic [12:0] cw_addr;
    logic [7:0] cw_data;
    logic [12:0] cr_addr;
    logic [17:0] trd_addr;
    logic [7:0] cm_q;
    logic       tr_q;
    logic [17:0] clr_i;
    always_ff @(posedge clk) begin
        if (cw_en) cm[cw_addr] <= cw_data;
        if (pix_en) cm_q <= cm[cr_addr];
    end
    always_ff @(posedge clk) begin
        if (t_busy)     tr[clr_i] <= 1'b0;
        else if (tw_en) tr[tw_addr] <= 1'b1;
        if (pix_en) tr_q <= tr[trd_addr];
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin t_busy <= 1'b1; clr_i <= '0; end              // cleared after reset too
        else if (t_clr) begin t_busy <= 1'b1; clr_i <= '0; end
        else if (t_busy) begin
            if (clr_i == 18'(NTRAIL - 1)) t_busy <= 1'b0;
            clr_i <= clr_i + 1'b1;
        end
    end

    // ---- timing -------------------------------------------------------------------------------------
    logic [9:0] hc, vc;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin hc <= '0; vc <= '0; end
        else if (pix_en) begin
            if (hc == 10'd799) begin
                hc <= '0;
                vc <= (vc == 10'd524) ? 10'd0 : vc + 1'b1;
            end else hc <= hc + 1'b1;
        end
    end
    wire de = hc < 10'd640 && vc < 10'd480;

    // ---- pixels: stage 0 addresses the memories and works out the map layers, stage 1 the colour,
    // stage 2 the pins --------------------------------------------------------------------------------
    logic        de_0, hs_0, vs_0, map_0, ring_0, home_0, de_1, hs_1, vs_1;
    logic [2:0]  x_0, y_0;
    logic [7:0]  st_0;
    logic [11:0] rgb;
    always_comb begin
        cr_addr  = 13'(vc[8:3]) * 13'd80 + 13'(hc[9:3]);
        trd_addr = 18'(vc) * 18'd448 + 18'(hc);
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            de_0 <= 1'b0; hs_0 <= 1'b1; vs_0 <= 1'b1; map_0 <= 1'b0; ring_0 <= 1'b0; home_0 <= 1'b0;
            de_1 <= 1'b0; hs_1 <= 1'b1; vs_1 <= 1'b1; x_0 <= '0; y_0 <= '0; st_0 <= '0; rgb <= '0;
            vga_hs <= 1'b1; vga_vs <= 1'b1; vga_r <= '0; vga_g <= '0; vga_b <= '0;
        end else if (pix_en) begin
            de_0 <= de; hs_0 <= !(hc >= 10'd656 && hc < 10'd752); vs_0 <= !(vc >= 10'd490 && vc < 10'd492);
            map_0 <= hc < 10'd448;
            x_0 <= hc[2:0]; y_0 <= vc[2:0];
            st_0 <= ab_static(vc[8:3], hc[9:3]);
            begin
                automatic logic signed [10:0] dx = $signed({1'b0, hc}) - 11'sd224;
                automatic logic signed [10:0] dy = $signed({1'b0, vc}) - 11'sd240;
                automatic logic [21:0] d2 = 22'(dx * dx) + 22'(dy * dy);
                automatic logic on = 1'b0;
                for (int k = 1; k <= 4; k++) begin
                    automatic int r = 56 * k;
                    if (d2 >= 22'(r * r - r) && d2 < 22'(r * r + r)) on = 1'b1;
                end
                ring_0 <= on;
                home_0 <= (hc == 10'd224 && (vc >= 10'd237 && vc <= 10'd243)) ||
                          (vc == 10'd240 && (hc >= 10'd221 && hc <= 10'd227));
            end
            // stage 1 (the memories answered a clock ago)
            de_1 <= de_0; hs_1 <= hs_0; vs_1 <= vs_0;
            begin
                automatic logic [7:0] c = (cm_q[5:0] != 6'd0) ? cm_q : st_0;
                automatic logic [7:0] row = (c[5:0] >= 6'd48) ? ab_glyph(7'({c[5:0] - 6'd48, 3'd0}) + 7'(y_0)) : ch_font(c[5:0], y_0);
                automatic logic on = c[5:0] != 6'd0 && row[3'd7 - x_0];
                if (on)                     rgb <= (c[7:6] == 2'd0) ? 12'hFFF : (c[7:6] == 2'd1) ? 12'hFF0 :
                                                   (c[7:6] == 2'd2) ? 12'h0F0 : 12'h0CF;
                else if (map_0 && tr_q)     rgb <= 12'h4A8;
                else if (map_0 && home_0)   rgb <= 12'hF80;
                else if (map_0 && ring_0)   rgb <= 12'h253;
                else                        rgb <= 12'h000;
            end
            // stage 2
            vga_hs <= hs_1; vga_vs <= vs_1;
            {vga_r, vga_g, vga_b} <= de_1 ? rgb : 12'h000;
        end
    end

    // ---- the drawer ------------------------------------------------------------------------------------
    typedef enum logic [3:0] {D_IDLE, D_CLR, D_AC, D_AC2, D_AC3, D_AC4, D_PUT, D_HDR, D_LIST, D_LIST2, D_BCD, D_DONE} dst_t;
    dst_t        ds, dret;
    logic [12:0] ci;
    logic [5:0]  slot, nlist;
    logic [6:0]  nlive, npos;                // (up to 64)
    rec_t        a;
    logic        a_live;
    // the cells to write: up to 24 (code, attr, row, col) queued, written one a clock
    logic [5:0]  q_code [24];
    logic [1:0]  q_attr [24];
    logic [5:0]  q_row;
    logic [6:0]  q_col [24];
    logic [4:0]  q_n, q_i;
    logic [6:0]  q_lim;
    logic [23:0] q_row2;                     // which cells go one row down
    // binary to decimal (double dabble, 14 bits -> 4 digits)
    logic [13:0] b_bin;
    logic [15:0] b_bcd;
    logic [3:0]  b_i;
    logic [3:0]  hstep;

    function automatic logic [13:0] clip(input logic [13:0] v, input logic [13:0] lim);
        return (v > lim) ? lim : v;
    endfunction
    function automatic logic [5:0] hexc(input logic [3:0] v);
        return 6'(v) + 6'd1;
    endfunction
    wire [TW-1:0] age = TW'(now - a.last);

    assign rb_addr = slot;
    assign drawing = ds != D_IDLE;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ds <= D_IDLE; dret <= D_IDLE; ci <= '0; slot <= '0; nlive <= '0; npos <= '0; nlist <= '0; a <= '0; a_live <= 1'b0;
            for (int i = 0; i < 24; i++) begin q_code[i] <= '0; q_attr[i] <= '0; q_col[i] <= '0; end
            q_row <= '0; q_n <= '0; q_i <= '0; q_lim <= '0; q_row2 <= '0;
            b_bin <= '0; b_bcd <= '0; b_i <= '0; hstep <= '0;
            cw_en <= 1'b0; cw_addr <= '0; cw_data <= '0;
        end else begin
            cw_en <= 1'b0;
            case (ds)
                D_IDLE: if (pix_en && vc == 10'd480 && hc == 10'd0) begin ci <= '0; ds <= D_CLR; end
                D_CLR: begin
                    cw_en <= 1'b1; cw_addr <= ci; cw_data <= 8'd0;
                    if (ci == 13'(NCELL - 1)) begin slot <= '0; nlive <= '0; npos <= '0; ds <= D_AC; end
                    ci <= ci + 1'b1;
                end
                // ---- the map ----
                D_AC: begin
                    a <= rb_data;
                    a_live <= valid[slot] && TW'(now - rb_data.last) < EXP_T;
                    ds <= D_AC2;
                end
                D_AC2: begin
                    if (a_live) nlive <= nlive + 1'b1;
                    if (a_live && a.has_pos) npos <= npos + 1'b1;
                    if (a_live && a.has_pos && a.onmap) begin
                        b_bin <= 14'((a.alt > 11'd40) ? (a.alt - 11'd40) >> 2 : 11'd0); b_bcd <= '0; b_i <= '0;
                        dret <= D_AC3; ds <= D_BCD;
                    end else ds <= D_AC4;
                end
                D_AC3: begin
                    // the glyph: heading in eight steps (ab_model.DIR_T), or none
                    q_code[0] <= a.vflag != 2'd0 ?
                        {3'b110, 3'(4'(a.trk >= 9'd23) + 4'(a.trk >= 9'd68) + 4'(a.trk >= 9'd113) +
                                    4'(a.trk >= 9'd158) + 4'(a.trk >= 9'd203) + 4'(a.trk >= 9'd248) +
                                    4'(a.trk >= 9'd293) + 4'(a.trk >= 9'd338))} : 6'd56;
                    q_attr[0] <= 2'd0; q_col[0] <= 7'(a.sx[9:3]);
                    for (int k = 0; k < 8; k++) begin
                        q_attr[1 + k] <= 2'd1; q_col[1 + k] <= 7'(a.sx[9:3]) + 7'(1 + k);
                        if (a.has_call) q_code[1 + k] <= ab_ais(a.call[47 - 6 * k -: 6]);
                        else if (k < 6) q_code[1 + k] <= hexc(a.icao[23 - 4 * k -: 4]);
                        else q_code[1 + k] <= 6'd0;
                    end
                    for (int k = 0; k < 3; k++) begin
                        q_code[9 + k] <= a.has_alt ? 6'(b_bcd[4 * (2 - k) +: 4]) + 6'd1 : 6'd0;
                        q_attr[9 + k] <= 2'd2; q_col[9 + k] <= 7'(a.sx[9:3]) + 7'(1 + k);
                    end
                    q_row <= 6'(a.sy[9:3]); q_row2 <= 24'h000E00; q_lim <= PANEL; q_n <= 5'd12; q_i <= '0;
                    dret <= D_AC4; ds <= D_PUT;
                end
                D_AC4: begin
                    if (slot == 6'(NAC - 1)) begin hstep <= 4'd0; ds <= D_HDR; end
                    else begin slot <= slot + 1'b1; ds <= D_AC; end
                end
                D_BCD: begin
                    begin
                        automatic logic [15:0] t = b_bcd;
                        for (int d = 0; d < 4; d++) if (t[4 * d +: 4] >= 4'd5) t[4 * d +: 4] = t[4 * d +: 4] + 4'd3;
                        b_bcd <= {t[14:0], b_bin[13]};
                        b_bin <= {b_bin[12:0], 1'b0};
                    end
                    if (b_i == 4'd13) ds <= dret;
                    b_i <= b_i + 1'b1;
                end
                // write the queued cells (those on the screen, inside q_lim columns, not blank)
                D_PUT: begin
                    if (q_i == q_n) begin q_i <= '0; ds <= dret; end
                    else begin
                        automatic logic [5:0] r = q_row + ((q_row2[q_i]) ? 6'd1 : 6'd0);
                        if (r < 6'd60 && q_col[q_i] < q_lim && q_code[q_i] != 6'd0) begin
                            cw_en <= 1'b1; cw_addr <= 13'(r) * 13'd80 + 13'(q_col[q_i]); cw_data <= {q_attr[q_i], q_code[q_i]};
                        end
                        q_i <= q_i + 1'b1;
                    end
                end
                // ---- the counts: each number through the converter, then its cells ----
                D_HDR: begin
                    case (hstep)
                        4'd0: begin b_bin <= 14'(clip(14'(nlive), 14'd99)); b_bcd <= '0; b_i <= '0; dret <= D_HDR; hstep <= 4'd1; ds <= D_BCD; end
                        4'd1: begin
                            for (int k = 0; k < 2; k++) begin q_code[k] <= 6'(b_bcd[4 * (1 - k) +: 4]) + 6'd1; q_attr[k] <= 2'd1; q_col[k] <= PANEL + 7'(9 + k); end
                            q_row <= 6'd1; q_row2 <= '0; q_lim <= 7'd80; q_n <= 5'd2; q_i <= '0;
                            dret <= D_HDR; hstep <= 4'd2; ds <= D_PUT;
                        end
                        4'd2: begin b_bin <= 14'(clip(14'(npos), 14'd99)); b_bcd <= '0; b_i <= '0; hstep <= 4'd3; ds <= D_BCD; end
                        4'd3: begin
                            for (int k = 0; k < 2; k++) begin q_code[k] <= 6'(b_bcd[4 * (1 - k) +: 4]) + 6'd1; q_attr[k] <= 2'd1; q_col[k] <= PANEL + 7'(16 + k); end
                            q_row <= 6'd1; q_n <= 5'd2; q_i <= '0; hstep <= 4'd4; ds <= D_PUT;
                        end
                        4'd4: begin b_bin <= clip(14'(rate > 16'd9999 ? 16'd9999 : rate), 14'd9999); b_bcd <= '0; b_i <= '0; hstep <= 4'd5; ds <= D_BCD; end
                        4'd5: begin
                            for (int k = 0; k < 4; k++) begin q_code[k] <= 6'(b_bcd[4 * (3 - k) +: 4]) + 6'd1; q_attr[k] <= 2'd1; q_col[k] <= PANEL + 7'(6 + k); end
                            q_row <= 6'd2; q_n <= 5'd4; q_i <= '0; hstep <= 4'd6; ds <= D_PUT;
                        end
                        4'd6: begin b_bin <= clip(14'(range_nm > 16'd999 ? 16'd999 : range_nm), 14'd999); b_bcd <= '0; b_i <= '0; hstep <= 4'd7; ds <= D_BCD; end
                        4'd7: begin
                            for (int k = 0; k < 3; k++) begin q_code[k] <= 6'(b_bcd[4 * (2 - k) +: 4]) + 6'd1; q_attr[k] <= 2'd1; q_col[k] <= PANEL + 7'(6 + k); end
                            q_row <= 6'd3; q_n <= 5'd3; q_i <= '0; hstep <= 4'd8; ds <= D_PUT;
                        end
                        default: begin slot <= '0; nlist <= '0; ds <= D_LIST; hstep <= 4'd0; end
                    endcase
                end
                // ---- the list ----
                D_LIST: begin
                    a <= rb_data;
                    a_live <= valid[slot] && TW'(now - rb_data.last) < EXP_T;
                    hstep <= 4'd0;
                    ds <= D_LIST2;
                end
                D_LIST2: begin
                    if (!a_live || nlist == 6'd55) begin
                        if (slot == 6'(NAC - 1)) ds <= D_DONE;
                        else begin slot <= slot + 1'b1; ds <= D_LIST; end
                    end else case (hstep)
                        4'd0: begin b_bin <= 14'((a.alt > 11'd40) ? (a.alt - 11'd40) >> 2 : 11'd0); b_bcd <= '0; b_i <= '0;
                                    dret <= D_LIST2; hstep <= 4'd1; ds <= D_BCD; end
                        4'd1: begin
                            for (int k = 0; k < 6; k++) begin q_code[k] <= hexc(a.icao[23 - 4 * k -: 4]); q_attr[k] <= 2'd2; q_col[k] <= PANEL + 7'(k); end
                            for (int k = 0; k < 8; k++) begin
                                q_code[6 + k] <= a.has_call ? ab_ais(a.call[47 - 6 * k -: 6]) : 6'd0;
                                q_attr[6 + k] <= 2'd2; q_col[6 + k] <= PANEL + 7'(7 + k);
                            end
                            for (int k = 0; k < 3; k++) begin
                                q_code[14 + k] <= a.has_alt ? 6'(b_bcd[4 * (2 - k) +: 4]) + 6'd1 : 6'd0;
                                q_attr[14 + k] <= 2'd2; q_col[14 + k] <= PANEL + 7'(16 + k);
                            end
                            b_bin <= clip(14'(a.gs), 14'd999); b_bcd <= '0; b_i <= '0; hstep <= 4'd2; ds <= D_BCD;
                        end
                        4'd2: begin
                            for (int k = 0; k < 3; k++) begin
                                q_code[17 + k] <= (a.vflag != 2'd0) ? 6'(b_bcd[4 * (2 - k) +: 4]) + 6'd1 : 6'd0;
                                q_attr[17 + k] <= 2'd2; q_col[17 + k] <= PANEL + 7'(20 + k);
                            end
                            q_row <= 6'd5 + nlist; q_row2 <= '0; q_lim <= 7'd80; q_n <= 5'd20; q_i <= '0;
                            hstep <= 4'd3; ds <= D_PUT;
                        end
                        default: begin
                            nlist <= nlist + 1'b1;
                            if (slot == 6'(NAC - 1)) ds <= D_DONE;
                            else begin slot <= slot + 1'b1; ds <= D_LIST; end
                        end
                    endcase
                end
                default: ds <= D_IDLE;          // D_DONE
            endcase
        end
    end
endmodule

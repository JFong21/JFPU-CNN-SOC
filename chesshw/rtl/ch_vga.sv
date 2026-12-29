// VGA picture of the game, 640 x 480 at 60 Hz (a pixel every CE_DIV clocks: 3 at the board's 75 MHz).
//
//   board   48-pixel squares at (48, 48), pieces 16 x 16 drawn 3x (gfx/ch_art.py), file letters
//           under it, rank numbers to its left; turned around when flip is set
//   marks   cursor (blue frame), picked-up piece (yellow), where it may go (green dots),
//           last move (olive), king in check (red)
//   panel   text 2x size on the right: status, colours, last move, depth, score, nodes, speed
//
// Numbers are turned into decimal digits by a shift-and-add-3 converter that cycles through
// the values (one bit per clock), and kilo-nodes per second come from a divider that runs
// all the time on the live node and clock counters.
module ch_vga #(
    parameter int CE_DIV = 4,
    parameter int CLK_HZ = 100_000_000
)(
    input  logic          clk,
    input  logic          rst_n,
    input  ch_pkg::pos_t  root,
    input  logic [5:0]    cursor,
    input  logic          sel_v,
    input  logic [5:0]    sel,
    input  logic [63:0]   tgt,
    input  logic          last_v,
    input  ch_pkg::move_t last,
    input  logic          flip,
    input  logic          human,
    input  logic          link_mode,
    input  logic          demo,
    input  logic          chk,
    input  logic          over,
    input  logic [1:0]    drawr,           // over by a draw: 1 repetition, 2 fifty moves, 3 dead position
    input  logic          thinking,
    input  logic [5:0]    depth,
    input  logic signed [15:0] score,
    input  logic [31:0]   nodes,
    input  logic [39:0]   cycles,
    input  logic [2:0]    level,
    output logic [3:0]    vga_r,
    output logic [3:0]    vga_g,
    output logic [3:0]    vga_b,
    output logic          vga_hs,
    output logic          vga_vs,
    output logic [19:0]   knps_bcd,        // for the 7-segment display
    output logic [7:0]    depth_bcd
);
    import ch_pkg::*;
    `include "ch_art.svh"

    // ---------------- timing
    logic [$clog2(CE_DIV)-1:0] div;
    logic       ce;
    logic [9:0] hx, vy;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            div <= '0; ce <= 1'b0; hx <= '0; vy <= '0;
        end else begin
            div <= (div == $bits(div)'(CE_DIV - 1)) ? '0 : div + 1'b1;
            ce  <= div == '0;
            if (ce) begin
                if (hx == 10'd799) begin
                    hx <= '0;
                    vy <= (vy == 10'd524) ? 10'd0 : vy + 10'd1;
                end else
                    hx <= hx + 10'd1;
            end
        end
    end

    // ---------------- numbers to decimal
    // knps = nodes * (CLK_HZ / 1000) / cycles, restoring division, one quotient bit per clock
    localparam int KH = CLK_HZ / 1000;
    logic [55:0] dv_rem, dv_num;
    logic [39:0] dv_den;
    logic [16:0] dv_q;
    logic [5:0]  dv_i;
    logic [16:0] knps;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dv_rem <= '0; dv_num <= '0; dv_den <= '0; dv_q <= '0; dv_i <= '0; knps <= '0;
        end else if (dv_i == 6'd0) begin
            dv_num <= 56'(nodes) * 56'(KH);
            dv_den <= cycles;
            dv_rem <= '0;
            dv_q   <= '0;
            dv_i   <= 6'd56;
        end else begin
            logic [56:0] r;
            r = {dv_rem, dv_num[55]};
            dv_num <= dv_num << 1;
            if (r >= 57'(dv_den) && dv_den != 40'd0) begin
                dv_rem <= 56'(r - 57'(dv_den));
                dv_q   <= {dv_q[15:0], 1'b1};
            end else begin
                dv_rem <= r[55:0];
                dv_q   <= {dv_q[15:0], 1'b0};
            end
            dv_i <= dv_i - 6'd1;
            if (dv_i == 6'd1) knps <= (dv_den == 40'd0) ? 17'd0 : {dv_q[15:0], (r >= 57'(dv_den))};
        end
    end

    // double dabble over 4 values: 0 nodes, 1 knps, 2 |score|, 3 depth -> 10 BCD digits each
    logic [1:0]  bc_sel;
    logic [5:0]  bc_i;
    logic [31:0] bc_sh;
    logic [39:0] bc_d;
    logic [39:0] bcd_nodes, bcd_knps, bcd_score, bcd_depth;
    wire  [15:0] sabs = score[15] ? 16'(-score) : 16'(score);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bc_sel <= '0; bc_i <= '0; bc_sh <= '0; bc_d <= '0;
            bcd_nodes <= '0; bcd_knps <= '0; bcd_score <= '0; bcd_depth <= '0;
        end else if (bc_i == 6'd0) begin
            case (bc_sel)
                2'd0: bc_sh <= nodes;
                2'd1: bc_sh <= 32'(knps);
                2'd2: bc_sh <= 32'(sabs);
                default: bc_sh <= 32'(depth);
            endcase
            bc_d <= '0;
            bc_i <= 6'd32;
        end else begin
            logic [39:0] t;
            t = bc_d;
            for (int k = 0; k < 10; k++) if (t[4*k +: 4] >= 4'd5) t[4*k +: 4] = t[4*k +: 4] + 4'd3;
            bc_d  <= {t[38:0], bc_sh[31]};
            bc_sh <= bc_sh << 1;
            bc_i  <= bc_i - 6'd1;
            if (bc_i == 6'd1) begin
                case (bc_sel)
                    2'd0: bcd_nodes <= {t[38:0], bc_sh[31]};
                    2'd1: bcd_knps  <= {t[38:0], bc_sh[31]};
                    2'd2: bcd_score <= {t[38:0], bc_sh[31]};
                    default: bcd_depth <= {t[38:0], bc_sh[31]};
                endcase
                bc_sel <= bc_sel + 2'd1;
            end
        end
    end
    assign knps_bcd  = bcd_knps[19:0];
    assign depth_bcd = bcd_depth[7:0];

    // ---------------- text
    // character codes (gfx/ch_art.py FONT_ORDER): 0 space, 1..10 digits, 11..36 A..Z,
    // 37 + 38 - 39 . 40 : 41 / 42 # 43 = 44 ? 45 >
    function automatic logic [5:0] cc(input byte c);
        if (c >= "0" && c <= "9") return 6'(c - "0" + 1);
        if (c >= "A" && c <= "Z") return 6'(c - "A" + 11);
        if (c >= "a" && c <= "z") return 6'(c - "a" + 11);
        case (c)
            "+": return 6'd37; "-": return 6'd38; ".": return 6'd39; ":": return 6'd40;
            "/": return 6'd41; "#": return 6'd42; "=": return 6'd43; "?": return 6'd44; ">": return 6'd45;
            default: return 6'd0;
        endcase
    endfunction
    function automatic logic [5:0] str12(input logic [95:0] s, input logic [3:0] col);   // 12 chars
        return cc(s[8*(11 - col) +: 8]);
    endfunction
    function automatic logic [5:0] dig(input logic [3:0] d);
        return 6'(d) + 6'd1;
    endfunction
    // digit k (0 = units) of a BCD number shown right-aligned in a field ending at column e,
    // leading zeros blank (the units digit always shows)
    function automatic logic [5:0] num(input logic [39:0] b, input logic [3:0] col, input int e, input int w);
        int k;
        logic [39:0] above;
        k = e - int'(col);
        if (k < 0 || k >= w) return 6'd0;
        above = b >> (4 * k);
        if (k != 0 && above == 40'd0) return 6'd0;
        return dig(b[4*k +: 4]);
    endfunction

    // mate distance, registered (two clocks behind the score; the panel redraws every frame)
    logic [5:0] mate_n;                    // moves to mate
    logic       is_mate, sneg;
    logic [3:0] mate_hi, mate_lo;
    always_ff @(posedge clk) begin
        mate_n  <= 6'((16'd30001 - sabs) >> 1);
        is_mate <= sabs >= 16'd29936;
        sneg    <= score[15];
        mate_hi <= 4'(mate_n / 10);
        mate_lo <= 4'(mate_n % 10);
    end

    function automatic logic [5:0] text_at(input logic [3:0] row, input logic [3:0] col);
        case (row)
            4'd0: return str12("JFPU CHESS  ", col);
            4'd2: begin
                if (over && drawr == 2'd1) return str12("DRAW 3-FOLD ", col);
                if (over && drawr == 2'd2) return str12("DRAW 50 MOVE", col);
                if (over && drawr == 2'd3) return str12("DRAW PIECES ", col);
                if (over && chk)  return str12(root.stm ? "WHITE WINS  " : "BLACK WINS  ", col);
                if (over)         return str12("STALEMATE   ", col);
                if (thinking)     return str12("THINKING    ", col);
                if (link_mode)    return str12("PC LINK     ", col);
                if (demo)         return str12("DEMO        ", col);
                if (chk)          return str12("CHECK       ", col);
                return str12("YOUR MOVE   ", col);
            end
            4'd3: begin
                if (link_mode || demo) return 6'd0;
                return str12(human ? "YOU: BLACK  " : "YOU: WHITE  ", col);
            end
            4'd4: begin
                if (!last_v) return 6'd0;
                case (col)
                    4'd0: return cc("L"); 4'd1: return cc("A"); 4'd2: return cc("S"); 4'd3: return cc("T");
                    4'd5: return 6'd11 + 6'(last.f[2:0]);
                    4'd6: return dig(4'(last.f[5:3]) + 4'd1);
                    4'd7: return 6'd11 + 6'(last.t[2:0]);
                    4'd8: return dig(4'(last.t[5:3]) + 4'd1);
                    default: return 6'd0;
                endcase
            end
            4'd6: begin
                if (col < 4'd5) return str12("DEPTH       ", col);
                return num(bcd_depth, col, 8, 2);
            end
            4'd7: begin
                if (is_mate) begin
                    if (col < 4'd5) return str12("MATE        ", col);
                    if (col == 4'd5) return sneg ? cc("-") : cc("+");
                    return num(40'({4'd0, mate_hi, mate_lo}), col, 8, 2);
                end
                if (col < 4'd5) return str12("SCORE       ", col);
                if (col == 4'd6) return sneg ? cc("-") : cc("+");
                if (col == 4'd9) return cc(".");
                if (col == 4'd10) return dig(bcd_score[7:4]);
                if (col == 4'd11) return dig(bcd_score[3:0]);
                if (col == 4'd8) return dig(bcd_score[11:8]);
                if (col == 4'd7) return bcd_score[19:12] == 8'd0 ? 6'd0 : num(bcd_score >> 12, col, 7, 2);
                return 6'd0;
            end
            4'd8: begin
                if (col < 4'd2) return str12("N           ", col);
                return num(bcd_nodes, col, 11, 9);
            end
            4'd9: begin
                if (col < 4'd5) return str12("KN/S        ", col);
                return num(bcd_knps, col, 11, 6);
            end
            4'd10: begin
                if (col < 4'd5) return str12("TIME        ", col);
                case (level)
                    3'd0: return str12("     0.25 S ", col);
                    3'd1: return str12("     0.5 S  ", col);
                    3'd2: return str12("     1 S    ", col);
                    3'd3: return str12("     2 S    ", col);
                    3'd4: return str12("     4 S    ", col);
                    3'd5: return str12("     8 S    ", col);
                    3'd6: return str12("     16 S   ", col);
                    default: return str12("     32 S   ", col);
                endcase
            end
            default: return 6'd0;
        endcase
    endfunction

    // ---------------- position counters: what is under the beam, kept by counting rather than
    // dividing (they step with the pixel counters)
    localparam int BX = 48, BY = 48, SQ = 48, PX = 448, PY = 48;
    logic [2:0] cfx, cfy, csx, csy;        // board column / row on screen, sprite sub-pixel (0..2)
    logic [5:0] cdx, cdy;                  // position inside the square
    logic [3:0] cpx, cpy;                  // sprite pixel
    logic [3:0] ctc, ctr;                  // text column / row
    logic [4:0] ctl;                       // line inside a text row (0..23)
    logic [3:0] ctp;                       // pixel inside a text column (0..15)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cfx <= '0; cfy <= '0; csx <= '0; csy <= '0; cdx <= '0; cdy <= '0; cpx <= '0; cpy <= '0;
            ctc <= '0; ctr <= '0; ctl <= '0; ctp <= '0;
        end else if (ce) begin
            if (hx == 10'(BX - 1)) begin
                cfx <= '0; cdx <= '0; cpx <= '0; csx <= '0;
            end else if (cdx == 6'(SQ - 1)) begin
                cfx <= cfx + 3'd1; cdx <= '0; cpx <= '0; csx <= '0;
            end else begin
                cdx <= cdx + 6'd1;
                if (csx == 3'd2) begin csx <= '0; cpx <= cpx + 4'd1; end else csx <= csx + 3'd1;
            end
            if (hx == 10'(PX - 1)) begin
                ctc <= '0; ctp <= '0;
            end else begin
                ctp <= ctp + 4'd1;
                if (ctp == 4'd15) ctc <= ctc + 4'd1;
            end
            if (hx == 10'd799) begin
                if (vy == 10'(BY - 1)) begin
                    cfy <= '0; cdy <= '0; cpy <= '0; csy <= '0;
                    ctr <= '0; ctl <= '0;
                end else begin
                    if (cdy == 6'(SQ - 1)) begin
                        cfy <= cfy + 3'd1; cdy <= '0; cpy <= '0; csy <= '0;
                    end else begin
                        cdy <= cdy + 6'd1;
                        if (csy == 3'd2) begin csy <= '0; cpy <= cpy + 4'd1; end else csy <= csy + 3'd1;
                    end
                    if (ctl == 5'd23) begin ctl <= '0; ctr <= ctr + 4'd1; end else ctl <= ctl + 5'd1;
                end
            end
        end
    end

    // text character under the beam, looked up ahead of time: the whole row's characters are
    // computed from stable counters, then the next one is loaded as the counters step
    logic [5:0] t_next, t_first, t_cur;
    logic [11:0][5:0] t_row;               // every character of the current text row
    logic [11:0][5:0] t_row_c;
    always_comb for (int c = 0; c < 12; c++) t_row_c[c] = text_at(ctr, 4'(c));
    always_ff @(posedge clk) begin
        t_row   <= t_row_c;
        t_next  <= ctc < 4'd11 ? t_row[ctc + 4'd1] : 6'd0;
        t_first <= t_row[0];
        if (ce) begin
            if (hx == 10'(PX - 1)) t_cur <= t_first;
            else if (ctp == 4'd15) t_cur <= t_next;
        end
    end

    // ---------------- stage 1
    logic        s1_vis, s1_hs, s1_vs, s1_board, s1_text, s1_label;
    logic [5:0]  s1_sq;
    logic [3:0]  s1_px, s1_py;
    logic [5:0]  s1_dx, s1_dy;
    logic [3:0]  s1_pc;
    logic [5:0]  s1_char;
    logic [2:0]  s1_frow, s1_fcol;
    always_ff @(posedge clk) begin
        logic [5:0] sq;
        logic in_board;
        s1_vis   <= hx < 10'd640 && vy < 10'd480;
        s1_hs    <= !(hx >= 10'd656 && hx < 10'd752);
        s1_vs    <= !(vy >= 10'd490 && vy < 10'd492);
        in_board = hx >= 10'(BX) && hx < 10'(BX + 8*SQ) && vy >= 10'(BY) && vy < 10'(BY + 8*SQ);
        s1_board <= in_board;
        sq       = flip ? {cfy, 3'd7 - cfx} : {3'd7 - cfy, cfx};
        s1_sq    <= sq;
        s1_pc    <= root.bd[4*sq +: 4];
        s1_dx    <= cdx;
        s1_dy    <= cdy;
        s1_px    <= cpx;
        s1_py    <= cpy;
        // text panel: 16 x 16 characters, rows 24 pixels apart
        s1_text  <= hx >= 10'(PX) && vy >= 10'(PY) && ctr < 4'd11 && ctl < 5'd16;
        s1_frow  <= 3'(ctl >> 1);
        s1_fcol  <= 3'(ctp >> 1);
        s1_char  <= t_cur;
        // labels: rank numbers left of the board, file letters under it
        s1_label <= 1'b0;
        if (hx >= 10'd24 && hx < 10'd40 && in_board_y(vy) && cdy >= 6'd16 && cdy < 6'd32) begin
            s1_label <= 1'b1;
            s1_char  <= dig(4'(flip ? cfy : 3'd7 - cfy) + 4'd1);
            s1_frow  <= 3'((cdy - 6'd16) >> 1);
            s1_fcol  <= 3'((hx - 10'd24) >> 1);
        end
        if (vy >= 10'd436 && vy < 10'd452 && hx >= 10'(BX) && hx < 10'(BX + 8*SQ) && cdx >= 6'd16 && cdx < 6'd32) begin
            s1_label <= 1'b1;
            s1_char  <= 6'd11 + 6'(flip ? 3'd7 - cfx : cfx);
            s1_frow  <= 3'((vy - 10'd436) >> 1);
            s1_fcol  <= 3'((cdx - 6'd16) >> 1);
        end
    end
    function automatic logic in_board_y(input logic [9:0] y);
        return y >= 10'(BY) && y < 10'(BY + 8*SQ);
    endfunction

    // ---------------- stage 2: picture lookups
    logic        s2_vis, s2_hs, s2_vs, s2_board, s2_ink, s2_dot, s2_frame;
    logic [1:0]  s2_spx;
    logic [3:0]  s2_pc;
    logic [5:0]  s2_sq;
    always_ff @(posedge clk) begin
        logic [31:0] row;
        logic [7:0]  fr;
        logic signed [7:0] cx, cy;
        s2_vis   <= s1_vis;
        s2_hs    <= s1_hs;
        s2_vs    <= s1_vs;
        s2_board <= s1_board;
        s2_pc    <= s1_pc;
        s2_sq    <= s1_sq;
        row      = ch_sprite(s1_pc[2:0], s1_py);
        s2_spx   <= s1_pc[2:0] == 3'd0 ? 2'd0 : row[2*s1_px +: 2];
        fr       = ch_font(s1_char, s1_frow);
        s2_ink   <= (s1_text || s1_label) && fr[3'd7 - s1_fcol];
        cx       = 8'(s1_dx) - 8'sd24;
        cy       = 8'(s1_dy) - 8'sd24;
        s2_dot   <= cx * cx + cy * cy < 16'sd40;
        s2_frame <= s1_dx < 6'd3 || s1_dx >= 6'd45 || s1_dy < 6'd3 || s1_dy >= 6'd45;
    end

    // ---------------- stage 3: colour
    always_ff @(posedge clk) begin
        logic [11:0] c;
        logic light;
        light = s2_sq[0] ^ s2_sq[3];       // a1 is dark
        c = 12'h345;                        // background
        if (s2_board) begin
            c = light ? 12'hEDB : 12'hB85;
            if (last_v && (s2_sq == last.f || s2_sq == last.t)) c = light ? 12'hDE8 : 12'hAB5;
            if (sel_v && s2_sq == sel) c = light ? 12'hFE6 : 12'hDB3;
            if (chk && s2_pc == {root.stm, T_K}) c = 12'hE54;
            if (tgt[s2_sq] && sel_v && s2_dot) c = 12'h5C5;
            case (s2_spx)
                2'd1: c = 12'h000;
                2'd2: c = s2_pc[3] ? 12'h444 : 12'hFFE;
                2'd3: c = s2_pc[3] ? 12'hCCC : 12'h000;
                default: ;
            endcase
            if (s2_sq == cursor && s2_frame && !link_mode) c = 12'h29F;
        end
        if (s2_ink) c = 12'hEEE;
        if (!s2_vis) c = 12'h000;
        {vga_r, vga_g, vga_b} <= c;
        vga_hs <= s2_hs;
        vga_vs <= s2_vs;
    end
endmodule

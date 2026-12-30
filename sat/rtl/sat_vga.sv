// sat_vga: 640 x 480 at 60 Hz (25 MHz pixels: pix_en every PIXDIV clocks).
//
//   left   Sudoku view: the 9 x 9 grid, 40-pixel cells, 4x font digits: givens white, the
//          solver's digits cyan while it searches and green once SAT; the cursor gcell blue.
//          Other problems: the first 4,096 variables as a 64 x 64 map of 5-pixel squares
//          (green true, red false, dark grey unassigned).
//   right  status and counters in a 2x font: result, conflicts, decisions, implications,
//          clocks, variables.
// The solver's assignment comes from a copy of its VAL memory (every write mirrored, vm_*).
`include "ch_art.svh"
module sat_vga #(
    parameter int VW = 12
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          pix_en,
    // the solver's value writes
    input  logic          vm_we,
    input  logic [VW-1:0] vm_var,
    input  logic [1:0]    vm_val,
    // what to show
    input  logic          sudoku_view,
    input  logic          show_sol,       // show the solver's digits (off once the grid is edited)
    output logic [6:0]    gv_i,           // given digits (combinational answer)
    input  logic [3:0]    gv_d,
    input  logic [6:0]    cursor,         // gcell 0..80
    input  logic          busy,
    input  logic          has_res,
    input  logic [2:0]    result,
    input  logic [31:0]   st_conf, st_dec, st_prop,
    input  logic [39:0]   st_cyc,
    input  logic [VW-1:0] st_nv,
    output logic [3:0]    vga_r, vga_g, vga_b,
    output logic          vga_hs, vga_vs,
    output logic [31:0]   conf_bcd        // conflicts, 8 decimal digits (7-segment display)
);
    // ------------------------------------------------------------ value copy
    logic [VW-1:0] sh_ra;
    logic [1:0]    sh_rd;
    sat_ram #(2, 1 << VW) m_sh (.clk, .ce(1'b1), .we(vm_we), .wa(vm_var), .wd(vm_val), .ra(sh_ra), .rd(sh_rd));

    // Sudoku digits: scan the 729 variables continuously, one per clock
    logic [323:0] dig;                     // cell i: bits 4i+3..4i
    logic [6:0] sc_cell;
    logic [3:0] sc_d, sc_found;
    logic       sc_v;
    logic [6:0] sc_cell_q;
    logic [3:0] sc_d_q;

    // ------------------------------------------------------------ timing
    logic [9:0] hc, vc;
    wire de = hc < 10'd640 && vc < 10'd480;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin hc <= '0; vc <= '0; end
        else if (pix_en) begin
            if (hc == 10'd799) begin
                hc <= '0;
                vc <= (vc == 10'd524) ? 10'd0 : vc + 1'b1;
            end else hc <= hc + 1'b1;
        end
    end

    // grid geometry (incremental gcell counters; divisions avoided)
    localparam int GX = 40, GY = 60, CS = 40;              // Sudoku
    localparam int MX = 40, MY = 80, MS = 5;               // variable map
    logic [5:0] gxo, gyo, mxo, myo;                         // offsets in gcell
    logic [6:0] gxc, gyc, mxc, myc;                         // gcell index
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gxo <= '0; gxc <= '0; gyo <= '0; gyc <= '0; mxo <= '0; mxc <= '0; myo <= '0; myc <= '0;
        end else if (pix_en) begin
            if (hc == 10'(GX - 1)) begin gxo <= '0; gxc <= '0; end
            else if (gxo == 6'(CS - 1)) begin gxo <= '0; gxc <= gxc + 1'b1; end
            else gxo <= gxo + 1'b1;
            if (hc == 10'(MX - 1)) begin mxo <= '0; mxc <= '0; end
            else if (mxo == 6'(MS - 1)) begin mxo <= '0; mxc <= mxc + 1'b1; end
            else mxo <= mxo + 1'b1;
            if (hc == 10'd799) begin
                if (vc == 10'(GY - 1)) begin gyo <= '0; gyc <= '0; end
                else if (gyo == 6'(CS - 1)) begin gyo <= '0; gyc <= gyc + 1'b1; end
                else gyo <= gyo + 1'b1;
                if (vc == 10'(MY - 1)) begin myo <= '0; myc <= '0; end
                else if (myo == 6'(MS - 1)) begin myo <= '0; myc <= myc + 1'b1; end
                else myo <= myo + 1'b1;
            end
        end
    end
    wire in_grid = hc >= 10'(GX) && hc < 10'(GX + 9 * CS) && vc >= 10'(GY) && vc < 10'(GY + 9 * CS);
    wire in_map  = hc >= 10'(MX) && hc < 10'(MX + 64 * MS) && vc >= 10'(MY) && vc < 10'(MY + 64 * MS);
    wire [6:0] gcell = 7'(gyc * 9 + gxc);
    wire [11:0] mvar = {myc[5:0], mxc[5:0]} + 12'd1;

    // shadow read: Sudoku scanner when in Sudoku view, else the map pixel's variable
    assign sh_ra = sudoku_view ? VW'(9 * sc_cell + sc_d + 1) : VW'(mvar);
    logic [3:0] fd;                        // first true digit of the cell so far
    always_comb begin
        fd = (sc_d_q == '0) ? 4'd0 : sc_found;
        if (fd == '0 && sh_rd == 2'b11) fd = sc_d_q + 1'b1;
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sc_cell <= '0; sc_d <= '0; sc_found <= '0; sc_v <= 0; sc_cell_q <= '0; sc_d_q <= '0;
            dig <= '0;
        end else begin
            // issue
            sc_v <= sudoku_view; sc_cell_q <= sc_cell; sc_d_q <= sc_d;
            if (sc_d == 4'd8) begin
                sc_d <= '0;
                sc_cell <= (sc_cell == 7'd80) ? 7'd0 : sc_cell + 1'b1;
            end else sc_d <= sc_d + 1'b1;
            // answer (variable of sc_cell_q, digit sc_d_q)
            if (sc_v) begin
                sc_found <= fd;
                if (sc_d_q == 4'd8) dig[4 * sc_cell_q +: 4] <= fd;
            end
        end
    end

    // ------------------------------------------------------------ counters to decimal
    // double dabble, one number at a time, 40 clocks each, round robin
    logic [39:0] bin;
    logic [51:0] bcd, bcd_w;                // 13 digits
    logic [5:0]  bstep;
    logic [1:0]  bsel;
    logic [51:0] dec_conf, dec_dec, dec_prop, dec_cyc;
    always_comb begin
        bcd_w = bcd;
        for (int i = 0; i < 13; i++)
            if (bcd_w[4*i +: 4] >= 4'd5) bcd_w[4*i +: 4] = bcd_w[4*i +: 4] + 4'd3;
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bin <= '0; bcd <= '0; bstep <= '0; bsel <= '0;
            dec_conf <= '0; dec_dec <= '0; dec_prop <= '0; dec_cyc <= '0;
        end else if (bstep == '0) begin
            unique case (bsel)
                2'd0: bin <= {8'd0, st_conf};
                2'd1: bin <= {8'd0, st_dec};
                2'd2: bin <= {8'd0, st_prop};
                default: bin <= st_cyc;
            endcase
            bcd <= '0; bstep <= 6'd1;
        end else begin
            bcd <= {bcd_w[50:0], bin[39]};
            bin <= {bin[38:0], 1'b0};
            if (bstep == 6'd40) begin
                bstep <= '0;
                unique case (bsel)
                    2'd0: dec_conf <= {bcd_w[50:0], bin[39]};
                    2'd1: dec_dec  <= {bcd_w[50:0], bin[39]};
                    2'd2: dec_prop <= {bcd_w[50:0], bin[39]};
                    default: dec_cyc <= {bcd_w[50:0], bin[39]};
                endcase
                bsel <= bsel + 1'b1;
            end else bstep <= bstep + 1'b1;
        end
    end

    assign conf_bcd = dec_conf[31:0];

    // ------------------------------------------------------------ text (2x font, 16 px cells)
    localparam int TX = 432;
    function automatic logic [5:0] ch(input byte c);
        if (c >= "0" && c <= "9") return 6'(c - "0" + 1);
        if (c >= "A" && c <= "Z") return 6'(c - "A" + 11);
        case (c)
            "+": return 6'd37; "-": return 6'd38; ".": return 6'd39; ":": return 6'd40;
            "/": return 6'd41; "#": return 6'd42; "=": return 6'd43; "?": return 6'd44; ">": return 6'd45;
            default: return 6'd0;
        endcase
    endfunction
    // character i (0 = leftmost) of a string literal of n characters (packed, right-aligned)
    function automatic logic [5:0] str(input logic [8*14-1:0] s, input int n, input int i);
        return (i < n) ? ch(s[8 * (n - 1 - i) +: 8]) : 6'd0;
    endfunction
    function automatic logic [5:0] num(input logic [51:0] d, input int nd, input int i);
        // digit i (0 = leftmost) of the right nd digits, leading zeros blank
        logic [3:0] v;
        logic lead;
        if (i >= nd) return 6'd0;
        v = d[4 * (nd - 1 - i) +: 4];
        lead = 1'b1;
        for (int k = nd - 1; k > nd - 1 - i; k--) if (d[4 * k +: 4] != 4'd0) lead = 1'b0;
        if (lead && v == 4'd0 && i != nd - 1) return 6'd0;
        return 6'(v + 1);
    endfunction

    wire [9:0] tx = hc - 10'(TX);
    wire [3:0] tcol = tx[7:4];
    wire [4:0] trow = vc[8:4];
    logic [5:0] tchar;
    logic [15:0] nv_bcd;
    always_comb begin
        int i;
        i = int'(tcol);
        nv_bcd = '0;
        for (int b = 0; b < 4; b++) nv_bcd[4 * b +: 4] = 4'((16'(st_nv) / (b == 0 ? 1 : b == 1 ? 10 : b == 2 ? 100 : 1000)) % 10);
        tchar = 6'd0;
        unique case (trow)
            5'd2:  tchar = str("SAT SOLVER", 10, i);
            5'd4:  begin
                if (busy) tchar = str("SOLVING", 7, i);
                else if (!has_res) tchar = str("READY", 5, i);
                else unique case (result)
                    3'd1: tchar = str("SAT", 3, i);
                    3'd2: tchar = str("UNSAT", 5, i);
                    3'd3: tchar = str("UNKNOWN", 7, i);
                    3'd4: tchar = str("NO MEMORY", 9, i);
                    3'd5: tchar = str("CHECK FAILED", 12, i);
                    3'd6: tchar = str("LOAD ERROR", 10, i);
                    default: tchar = 6'd0;
                endcase
            end
            5'd7:  tchar = str("CONFLICTS", 9, i);
            5'd8:  tchar = num(dec_conf, 10, i);
            5'd10: tchar = str("DECISIONS", 9, i);
            5'd11: tchar = num(dec_dec, 10, i);
            5'd13: tchar = str("IMPLIED", 7, i);
            5'd14: tchar = num(dec_prop, 10, i);
            5'd16: tchar = str("CLOCKS", 6, i);
            5'd17: tchar = num(dec_cyc, 13, i);
            5'd19: tchar = str("VARIABLES", 9, i);
            5'd20: tchar = num({36'd0, nv_bcd}, 4, i);
            5'd27: tchar = str("ENTER SOLVES", 12, i);
            default: tchar = 6'd0;
        endcase
        if (hc < 10'(TX)) tchar = 6'd0;
    end

    // ------------------------------------------------------------ pixel (one pixel late)
    assign gv_i = gcell;
    logic [11:0] rgb;
    logic        hs_q, vs_q, de_q;
    logic        map_q, grid_q;
    logic [1:0]  map_v;
    logic [11:0] grid_rgb, text_rgb;

    always_comb begin
        logic [7:0] frow;
        logic [5:0] dx, dy;
        logic [3:0] d;
        logic       given, on, thick;
        // Sudoku gcell contents
        given = gv_d != '0;
        d     = given ? gv_d : show_sol ? dig[4 * gcell +: 4] : 4'd0;
        dx    = gxo - 6'd4; dy = gyo - 6'd4;
        frow  = ch_font(6'(d + 1), dy[4:2]);
        on    = d != '0 && gxo >= 6'd4 && gxo < 6'd36 && gyo >= 6'd4 && gyo < 6'd36 && frow[3'd7 - dx[4:2]];
        thick = ((gxc % 3) == 0 && gxo < 6'd2) || ((gxc % 3) == 2 && gxo >= 6'd38) ||
                ((gyc % 3) == 0 && gyo < 6'd2) || ((gyc % 3) == 2 && gyo >= 6'd38);
        if (thick) grid_rgb = 12'hFFF;
        else if (gxo == '0 || gyo == '0) grid_rgb = 12'h555;
        else if (on) grid_rgb = given ? 12'hFFF : (busy || !has_res || result != 3'd1) ? 12'h0DD : 12'h2E2;
        else if (gcell == cursor) grid_rgb = 12'h228;
        else grid_rgb = 12'h000;
        // text
        frow = ch_font(tchar, vc[3:1]);
        text_rgb = (tchar != '0 && frow[3'd7 - tx[3:1]]) ?
                   ((trow == 5'd4) ? (has_res && result == 3'd1 ? 12'h2E2 :
                                      has_res && result == 3'd2 ? 12'hE44 : 12'hEE2) : 12'hCCC) : 12'h000;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rgb <= '0; map_v <= '0; hs_q <= 1; vs_q <= 1; de_q <= 0; map_q <= 0; grid_q <= 0;
            vga_hs <= 1; vga_vs <= 1; vga_r <= '0; vga_g <= '0; vga_b <= '0;
        end else if (pix_en) begin
            // stage 1: this pixel's colour (the map's shadow read was issued last pixel)
            de_q <= de; hs_q <= !(hc >= 10'd656 && hc < 10'd752); vs_q <= !(vc >= 10'd490 && vc < 10'd492);
            map_q <= in_map && !sudoku_view; grid_q <= in_grid && sudoku_view;
            map_v <= sh_rd;              // read of this pixel's variable (address steady since last pixel)
            rgb <= (in_grid && sudoku_view) ? grid_rgb : text_rgb;
            // stage 2: out
            vga_hs <= hs_q; vga_vs <= vs_q;
            if (!de_q) {vga_r, vga_g, vga_b} <= '0;
            else if (map_q) {vga_r, vga_g, vga_b} <= map_v[1] ? (map_v[0] ? 12'h2C2 : 12'hC22) : 12'h333;
            else {vga_r, vga_g, vga_b} <= rgb;
        end
    end
endmodule

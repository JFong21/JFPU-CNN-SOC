// VGA 640 x 480 at 60 Hz from the 100 MHz engine clock (a pixel every 4 clocks): the counters,
// the coverage plot of the best hits along the reference, the last query's result and its
// alignment (dna/gfx/dn_screen.py has the layout; dn_model.py screen() draws the same picture).
//
// The pixel counters move on pix_en; the three clocks after that compute the pixel's colour
// (A: the lookups and the memories' reads, B: the character and colour, C: the font bit or
// plot colour) and the next pix_en puts it on the pins: everything is one pixel late, sync too.
module dn_vga (
    input  logic        clk,
    input  logic        rst_n,
    // the text memory (dn_render)
    input  logic        txt_we,
    input  logic [9:0]  txt_wa,
    input  logic [7:0]  txt_wd,
    // the coverage bins {reverse count, forward count} (dn_engine)
    input  logic [8:0]  cv_a,
    input  logic        cv_we,
    input  logic [15:0] cv_wd,
    output logic [15:0] cv_rd,
    input  logic [8:0]  last_bin,
    input  logic        last_bin_v,
    // shown values (dn_screen.py VALUES), the strand and the status line
    input  logic [47:0] val [14],
    input  logic        rev,
    input  logic        nohit,
    input  logic        clipped,
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs
);
`include "dn_font.svh"
`include "dn_screen.svh"
    localparam int NV = 14;
    // ---- timing ----------------------------------------------------------------------------------
    logic [1:0] pc;
    logic       pix_en;
    logic [9:0] hc, vc;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin pc <= '0; hc <= '0; vc <= '0; end
        else begin
            pc <= pc + 1'b1;
            if (pix_en) begin
                if (hc == 10'd799) begin
                    hc <= '0;
                    vc <= (vc == 10'd524) ? 10'd0 : vc + 1'b1;
                end else hc <= hc + 1'b1;
            end
        end
    end
    assign pix_en = pc == 2'd3;

    // ---- memories ----------------------------------------------------------------------------------
    logic [7:0]  txt [1024];
    logic [15:0] cov [512];
    logic [7:0]  txt_q;
    logic [15:0] cov_q;
    logic [9:0]  t_ra;
    logic [8:0]  c_ra;
    always_ff @(posedge clk) begin
        if (txt_we) txt[txt_wa] <= txt_wd;
        txt_q <= txt[t_ra];
    end
    always_ff @(posedge clk) begin
        if (cv_we) cov[cv_a] <= cv_wd;
        cv_rd <= cov[cv_a];
        cov_q <= cov[c_ra];
    end

    // ---- numbers to decimal: double dabble, round robin, 49 clocks each --------------------------------
    logic [47:0] bin;
    logic [59:0] bcd, bcd_w, nb;
    logic [5:0]  bstep;
    logic [3:0]  bsel;
    logic [59:0] dv [NV];
    logic [14:0] nz [NV];                  // nz[d]: a digit above d is not 0 (a clock after dv)
    logic [59:0] nb_q;
    logic [3:0]  sel_q;
    logic        nz_go;
    always_comb begin
        bcd_w = bcd;
        for (int i = 0; i < 15; i++)
            if (bcd_w[4*i +: 4] >= 4'd5) bcd_w[4*i +: 4] = bcd_w[4*i +: 4] + 4'd3;
        nb = {bcd_w[58:0], bin[47]};
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bin <= '0; bcd <= '0; bstep <= '0; bsel <= '0;
            for (int i = 0; i < NV; i++) begin dv[i] <= '0; nz[i] <= '0; end
            nb_q <= '0; sel_q <= '0; nz_go <= 1'b0;
        end else if (bstep == '0) begin
            bin <= val[bsel]; bcd <= '0; bstep <= 6'd1;
            if (nz_go) begin
                for (int d = 0; d < 15; d++) begin
                    automatic logic any = 1'b0;
                    for (int e = d + 1; e < 15; e++) if (nb_q[4*e +: 4] != 4'd0) any = 1'b1;
                    nz[sel_q][d] <= any;
                end
            end
            nz_go <= 1'b0;
        end else begin
            bcd <= nb;
            bin <= {bin[46:0], 1'b0};
            if (bstep == 6'd48) begin
                bstep <= '0;
                dv[bsel] <= nb;
                nb_q <= nb; sel_q <= bsel; nz_go <= 1'b1;
                bsel <= (bsel == 4'(NV - 1)) ? 4'd0 : bsel + 1'b1;
            end else bstep <= bstep + 1'b1;
        end
    end

    // ---- stage A: lookups ----------------------------------------------------------------------------
    logic [4:0] tr;
    logic [6:0] tc;
    assign tr = vc[8:4];
    assign tc = hc[9:3];
    logic       al;                        // an alignment cell
    logic [2:0] al_row;
    always_comb begin
        al = 1'b0; al_row = '0;
        case (tr)
            5'd22: begin al = 1'b1; al_row = 3'd0; end
            5'd23: begin al = 1'b1; al_row = 3'd1; end
            5'd24: begin al = 1'b1; al_row = 3'd2; end
            5'd26: begin al = 1'b1; al_row = 3'd4; end
            5'd27: begin al = 1'b1; al_row = 3'd5; end
            5'd28: begin al = 1'b1; al_row = 3'd6; end
            default: ;
        endcase
        if (tc < 7'd2 || tc > 7'd77) al = 1'b0;
    end
    assign t_ra = {al_row, 7'(tc - 7'd2)};
    // the plot's bin is read a clock early (on pix_en, for the next pixel) and registered once more,
    // so stage B starts from a flop, not from the block RAM's output
    assign c_ra = 9'((pix_en ? hc + 10'd1 : hc) - 10'd64);
    logic        de_a, hs_a, vs_a, al_a, sd_a, plot_a;
    logic [9:0]  st_a, nm_a;
    logic [2:0]  fy_a, fx_a;
    logic [6:0]  h_a;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            de_a <= 1'b0; hs_a <= 1'b1; vs_a <= 1'b1; al_a <= 1'b0; sd_a <= 1'b0; plot_a <= 1'b0;
            st_a <= '0; nm_a <= '0; fy_a <= '0; fx_a <= '0; h_a <= '0;
        end else begin
            de_a <= hc < 10'd640 && vc < 10'd480;
            hs_a <= !(hc >= 10'd656 && hc < 10'd752);
            vs_a <= !(vc >= 10'd490 && vc < 10'd492);
            al_a <= al; sd_a <= tr == 5'd18 && tc == 7'd38;
            plot_a <= hc >= 10'd64 && hc < 10'd576 && vc >= 10'd112 && vc < 10'd240;
            st_a <= scr_static(tr, tc); nm_a <= scr_num(tr, tc);
            fy_a <= vc[3:1]; fx_a <= hc[2:0]; h_a <= 7'(10'd239 - vc);
        end
    end

    // ---- stage B: character, colour ------------------------------------------------------------------
    logic        de_b, hs_b, vs_b, plot_b;
    logic [5:0]  ch_b;
    logic [11:0] col_b, pc_b;
    logic [2:0]  fy_b, fx_b;
    logic [8:0]  c_ra_b;                   // the bin of the pixel in stage A
    logic [15:0] cov_r;
    always_ff @(posedge clk) begin c_ra_b <= 9'(hc - 10'd64); cov_r <= cov_q; end
    function automatic logic [11:0] tcol(input logic [1:0] c);
        case (c) 2'd0: return 12'hCCC; 2'd1: return 12'h4E4; 2'd2: return 12'hF44; default: return 12'h6AF; endcase
    endfunction
    function automatic logic [11:0] scol(input logic [1:0] c);
        case (c) 2'd0: return 12'hCCC; 2'd1: return 12'hEE2; 2'd2: return 12'hFFF; default: return 12'hF44; endcase
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            de_b <= 1'b0; hs_b <= 1'b1; vs_b <= 1'b1; plot_b <= 1'b0; ch_b <= '0; col_b <= '0; pc_b <= '0;
            fy_b <= '0; fx_b <= '0;
        end else begin
            de_b <= de_a; hs_b <= hs_a; vs_b <= vs_a; plot_b <= plot_a; fy_b <= fy_a; fx_b <= fx_a;
            ch_b <= '0; col_b <= 12'h000;
            if (al_a) begin
                ch_b <= txt_q[5:0]; col_b <= tcol(txt_q[7:6]);
            end else if (sd_a) begin
                ch_b <= rev ? 6'd38 : 6'd37; col_b <= 12'hFFF;
            end else if (nm_a[9]) begin
                automatic logic [3:0] v = nm_a[8:5];
                automatic logic [3:0] d = nm_a[4:1];
                automatic logic [3:0] dig = dv[v][4*d +: 4];
                if (dig != 4'd0 || nz[v][d] || nm_a[0]) ch_b <= 6'(dig) + 6'd1;
                col_b <= 12'hFFF;
            end else if (st_a[5:0] != '0 && (st_a[9:8] == 2'd0 || (st_a[9:8] == 2'd1 && nohit) ||
                                             (st_a[9:8] == 2'd2 && clipped))) begin
                ch_b <= st_a[5:0]; col_b <= scol(st_a[7:6]);
            end
            // the plot: forward count from the bottom, the reverse count on top of it, the cursor
            begin
                automatic logic [7:0] hf = (cov_r[7:0] > 8'd128) ? 8'd128 : cov_r[7:0];
                automatic logic [7:0] room = 8'd128 - hf;
                automatic logic [7:0] hr = (cov_r[15:8] > room) ? room : cov_r[15:8];
                if ({1'b0, h_a} < hf)             pc_b <= 12'h2C4;
                else if ({1'b0, h_a} < hf + hr)   pc_b <= 12'hC4C;
                else if (last_bin_v && c_ra_b == last_bin) pc_b <= 12'hEE2;
                else                              pc_b <= 12'h112;
            end
        end
    end

    // ---- stage C: the pixel -----------------------------------------------------------------------------
    logic        de_c, hs_c, vs_c;
    logic [11:0] rgb;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin de_c <= 1'b0; hs_c <= 1'b1; vs_c <= 1'b1; rgb <= '0; end
        else begin
            automatic logic [7:0] fr = dn_font(ch_b, fy_b);
            de_c <= de_b; hs_c <= hs_b; vs_c <= vs_b;
            rgb <= plot_b ? pc_b : (fr[3'd7 - fx_b] ? col_b : 12'h000);
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin vga_hs <= 1'b1; vga_vs <= 1'b1; {vga_r, vga_g, vga_b} <= '0; end
        else if (pix_en) begin
            vga_hs <= hs_c; vga_vs <= vs_c;
            {vga_r, vga_g, vga_b} <= de_c ? rgb : 12'h000;
        end
    end
endmodule

// VGA 640 x 480 at 60 Hz (a pixel every other 50 MHz clock): the two pictures side by side on
// top (left: the channel's hard decisions, the damaged picture; right: the decoder's output),
// counters underneath in a 2x font (16-pixel cells, 40 columns, 15 rows).
//
// Text rows (row r covers lines 240 + 16 r .. +15): a label from column 1, a decimal number
// right-aligned to column 38 (leading zeros blank). ld_model.screen() draws the same.
module ld_vga (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        pix_en,
    output logic [16:0] rd_pix,
    input  logic [11:0] rd_raw,
    input  logic [11:0] rd_dec,
    input  logic [1:0]  rate,
    input  logic [39:0] v_cw, v_cws, v_avg, v_maxit, v_unconv, v_fixed, v_tbits, v_raw, v_dec, v_cwerr, v_bad,
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs
);
`include "ch_art.svh"
    // ---- timing --------------------------------------------------------------------------------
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
    wire de  = hc < 10'd640 && vc < 10'd480;
    wire pic = hc < 10'd640 && vc < 10'd240;
    // the picture address: row vc, column hc mod 320 (held for the two clocks of a pixel; the
    // block RAM answers in one)
    wire [9:0] px = (hc >= 10'd320) ? hc - 10'd320 : hc;
    assign rd_pix = pic ? 17'({vc, 8'd0}) + 17'({vc, 6'd0}) + 17'(px) : 17'd0;

    // ---- numbers to decimal: double dabble, round robin, 41 clocks each -------------------------
    localparam int NV = 11;
    logic [39:0] bin;
    logic [51:0] bcd, bcd_w;
    logic [5:0]  bstep;
    logic [3:0]  bsel;
    logic [51:0] dv [NV];
    always_comb begin
        bcd_w = bcd;
        for (int i = 0; i < 13; i++)
            if (bcd_w[4*i +: 4] >= 4'd5) bcd_w[4*i +: 4] = bcd_w[4*i +: 4] + 4'd3;
    end
    logic [39:0] vsel;
    always_comb begin
        case (bsel)
            4'd0: vsel = v_cw;     4'd1: vsel = v_cws;   4'd2: vsel = v_avg;   4'd3: vsel = v_maxit;
            4'd4: vsel = v_unconv; 4'd5: vsel = v_fixed; 4'd6: vsel = v_tbits; 4'd7: vsel = v_raw;
            4'd8: vsel = v_dec;    4'd9: vsel = v_cwerr; default: vsel = v_bad;
        endcase
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bin <= '0; bcd <= '0; bstep <= '0; bsel <= '0;
            for (int i = 0; i < NV; i++) dv[i] <= '0;
        end else if (bstep == '0) begin
            bin <= vsel; bcd <= '0; bstep <= 6'd1;
        end else begin
            bcd <= {bcd_w[50:0], bin[39]};
            bin <= {bin[38:0], 1'b0};
            if (bstep == 6'd40) begin
                bstep <= '0;
                dv[bsel] <= {bcd_w[50:0], bin[39]};
                bsel <= (bsel == 4'(NV - 1)) ? 4'd0 : bsel + 1'b1;
            end else bstep <= bstep + 1'b1;
        end
    end

    // ---- text ------------------------------------------------------------------------------------
    function automatic logic [5:0] ch(input byte c);
        logic [5:0] r;
        r = 6'd0;
        if (c >= "0" && c <= "9") r = 6'(c - "0" + 1);
        else if (c >= "A" && c <= "Z") r = 6'(c - "A" + 11);
        else case (c)
            "+": r = 6'd37; "-": r = 6'd38; ".": r = 6'd39; ":": r = 6'd40;
            "/": r = 6'd41; "#": r = 6'd42; "=": r = 6'd43; "?": r = 6'd44; ">": r = 6'd45;
            default: r = 6'd0;
        endcase
        return r;
    endfunction
    localparam int LN = 28;                 // longest label
    /* verilator lint_off UNUSEDSIGNAL */
    wire [9:0] ty   = vc - 10'd240;       // (text rows from line 240; 16 lines a row)
    /* verilator lint_on UNUSEDSIGNAL */
    wire [3:0] trow = ty[7:4];
    wire [5:0] tcol = hc[9:4];
    // what the row shows: label (string of ln characters), number (index into dv, -1 none),
    // decimal point (tenths)
    logic [8*LN-1:0] lab, lab_q;
    logic [4:0]      ln, ln_q;
    logic [3:0]      ni;
    logic            hasn, hasn_q, dp, dp_q, head, head_q;
    always_comb begin
        lab = '0; ln = '0; ni = '0; hasn = 1'b0; dp = 1'b0; head = 1'b0;
        case (trow)
            4'd0:  begin lab = (8*LN)'("RECEIVED            DECODED"); ln = 5'd27; head = 1'b1; end
            4'd2:  begin
                head = 1'b1;
                case (rate)
                    2'd0: lab = (8*LN)'("LDPC 1944 RATE 1/2"); 2'd1: lab = (8*LN)'("LDPC 1944 RATE 2/3");
                    2'd2: lab = (8*LN)'("LDPC 1944 RATE 3/4"); default: lab = (8*LN)'("LDPC 1944 RATE 5/6");
                endcase
                ln = 5'd18;
            end
            4'd3:  begin lab = (8*LN)'("CODEWORDS"); ln = 5'd9; ni = 4'd0; hasn = 1'b1; end
            4'd4:  begin lab = (8*LN)'("CODEWORDS PER SECOND"); ln = 5'd20; ni = 4'd1; hasn = 1'b1; end
            4'd5:  begin lab = (8*LN)'("AVERAGE ITERATIONS"); ln = 5'd18; ni = 4'd2; hasn = 1'b1; dp = 1'b1; end
            4'd6:  begin lab = (8*LN)'("MAXIMUM ITERATIONS"); ln = 5'd18; ni = 4'd3; hasn = 1'b1; end
            4'd7:  begin lab = (8*LN)'("NOT CONVERGED"); ln = 5'd13; ni = 4'd4; hasn = 1'b1; end
            4'd8:  begin lab = (8*LN)'("BITS CORRECTED"); ln = 5'd14; ni = 4'd5; hasn = 1'b1; end
            4'd10: begin lab = (8*LN)'("TEST BITS CHECKED"); ln = 5'd17; ni = 4'd6; hasn = 1'b1; end
            4'd11: begin lab = (8*LN)'("BIT ERRORS BEFORE"); ln = 5'd17; ni = 4'd7; hasn = 1'b1; end
            4'd12: begin lab = (8*LN)'("BIT ERRORS AFTER"); ln = 5'd16; ni = 4'd8; hasn = 1'b1; end
            4'd13: begin lab = (8*LN)'("CODEWORDS WITH ERRORS"); ln = 5'd21; ni = 4'd9; hasn = 1'b1; end
            4'd14: begin lab = (8*LN)'("BAD DATAGRAMS"); ln = 5'd13; ni = 4'd10; hasn = 1'b1; end
            default: ;
        endcase
    end
    logic [51:0] num_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin lab_q <= '0; ln_q <= '0; hasn_q <= 1'b0; dp_q <= 1'b0; head_q <= 1'b0; num_q <= '0; end
        else begin
            lab_q <= lab; ln_q <= ln; hasn_q <= hasn; dp_q <= dp; head_q <= head; num_q <= dv[ni];
        end
    end
    // the character at column tcol: label (columns 1..ln), or number digits (12 columns, ending
    // at 38; with a decimal point the last digit is tenths after a '.')
    logic [5:0] tchar;
    always_comb begin
        int i, dpos;
        logic lead;
        logic [3:0] dig;
        tchar = 6'd0; i = 0; dpos = 0; lead = 1'b1; dig = '0;
        if (tcol >= 6'd1 && tcol <= 6'(ln_q)) begin
            i = int'(tcol) - 1;
            tchar = ch(lab_q[8 * (int'(ln_q) - 1 - i) +: 8]);
        end else if (hasn_q && tcol >= 6'd27 && tcol <= 6'd38) begin
            if (dp_q && tcol == 6'd37) tchar = ch(".");
            else begin
                // digit position from the right (0 = last)
                dpos = 38 - int'(tcol);
                if (dp_q && tcol < 6'd37) dpos = dpos - 1;
                dig = num_q[4*dpos +: 4];
                lead = 1'b1;
                for (int k = 0; k < 12; k++) if (k > dpos && num_q[4*k +: 4] != 4'd0) lead = 1'b0;
                if (dig != 4'd0 || !lead || dpos == 0 || (dp_q && dpos == 1)) tchar = 6'(dig + 1);
            end
        end
    end

    // ---- pixels: stage 0 registers the lookups, stage 1 the colour, stage 2 the pins -------------
    logic        de_0, hs_0, vs_0, pic_0, de_1, hs_1, vs_1, head_0;
    logic [5:0]  t_ch;
    logic [2:0]  t_x, t_y;
    logic [11:0] p_0, rgb;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            de_0 <= 1'b0; hs_0 <= 1'b1; vs_0 <= 1'b1; pic_0 <= 1'b0; de_1 <= 1'b0; hs_1 <= 1'b1; vs_1 <= 1'b1;
            t_ch <= '0; t_x <= '0; t_y <= '0; p_0 <= '0; rgb <= '0; head_0 <= 1'b0;
            vga_hs <= 1'b1; vga_vs <= 1'b1; vga_r <= '0; vga_g <= '0; vga_b <= '0;
        end else if (pix_en) begin
            de_0 <= de; hs_0 <= !(hc >= 10'd656 && hc < 10'd752); vs_0 <= !(vc >= 10'd490 && vc < 10'd492);
            pic_0 <= pic; p_0 <= (hc >= 10'd320) ? rd_dec : rd_raw;
            t_ch <= tchar; t_x <= hc[3:1]; t_y <= ty[3:1]; head_0 <= head_q;
            // stage 1
            de_1 <= de_0; hs_1 <= hs_0; vs_1 <= vs_0;
            begin
                automatic logic [7:0] frow = ch_font(t_ch, t_y);
                automatic logic on = t_ch != '0 && frow[3'd7 - t_x];
                rgb <= pic_0 ? p_0 : on ? (head_0 ? 12'hEE2 : 12'hCCC) : 12'h000;
            end
            // stage 2
            vga_hs <= hs_1; vga_vs <= vs_1;
            {vga_r, vga_g, vga_b} <= de_1 ? rgb : 12'h000;
        end
    end
endmodule

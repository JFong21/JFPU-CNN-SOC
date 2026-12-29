// The display: 640x480 at 60 Hz (a pixel every other 50 MHz clock: 25.0 MHz, which VGA monitors
// take for 25.175), each picture pixel shown as 2x2, the picture centred, black around it.
//
// Before each picture line is shown (it covers two display lines), the line's 320 Y and 160 + 160
// chroma bytes are read from the frame buffer on the screen into a line buffer (640 reads in the
// 1600 clocks of a display line; two line buffers take turns). Each pixel: Y, Cb, Cr -> RGB
// (BT.601 studio range, 8-bit integer coefficients), then a 2x2 ordered dither down to the
// board's 4 bits a colour. mpeg/model/mp_disp_model.py is the same arithmetic.
module mp_disp import mp_pkg::*; (
    input  logic             clk,
    input  logic             rst_n,
    input  logic             shown_ok,
    input  logic [1:0]       shown,
    input  logic [8:0]       pw,       // the picture on the screen: size
    input  logic [7:0]       ph,
    output logic [1:0]       dsel,
    output logic [FB_AW-1:0] d_addr,
    input  logic [7:0]       d_data,   // FB_LAT clocks after d_addr
    output logic             vsync_pulse,
    output logic [3:0]       vga_r,
    output logic [3:0]       vga_g,
    output logic [3:0]       vga_b,
    output logic             vga_hs,
    output logic             vga_vs
);
    localparam int HA = 640, HFP = 16, HSY = 96, HBP = 48, HT = HA + HFP + HSY + HBP;   // 800
    localparam int VA = 480, VFP = 10, VSY = 2, VBP = 33, VT = VA + VFP + VSY + VBP;    // 525

    logic       pe;                    // pixel enable (every other clock)
    logic [9:0] hx, vy;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin pe <= 1'b0; hx <= '0; vy <= '0; end
        else begin
            pe <= !pe;
            if (pe) begin
                if (hx == 10'(HT - 1)) begin
                    hx <= '0;
                    vy <= (vy == 10'(VT - 1)) ? '0 : vy + 1'b1;
                end else hx <= hx + 1'b1;
            end
        end
    end
    assign vsync_pulse = pe && hx == 0 && vy == 10'(VA);
    assign dsel = shown;

    logic [8:0] offx;
    logic [7:0] offy;
    assign offx = 9'((9'd320 - pw) >> 1);
    assign offy = 8'((8'd240 - ph) >> 1);

    // ---- line prefetch ---------------------------------------------------------------------------
    logic [7:0] lby [2][320];
    logic [7:0] lbu [2][160];
    logic [7:0] lbv [2][160];
    logic       lb_ok [2];
    logic       pf_on, pf_par;
    logic [9:0] pf_i;
    logic [7:0] pf_row;
    logic       pq_v [FB_LAT + 1];
    logic       pq_par [FB_LAT + 1];
    logic [9:0] pq_i [FB_LAT + 1];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pf_on <= 1'b0; pf_par <= 1'b0; pf_i <= '0; pf_row <= '0; lb_ok[0] <= 1'b0; lb_ok[1] <= 1'b0;
        end else begin
            if (pe && hx == 0 && ((vy[0] && vy < 10'(VA - 1)) || vy == 10'(VT - 1))) begin
                automatic logic [7:0] sl = (vy == 10'(VT - 1)) ? 8'd0 : 8'((vy + 1'b1) >> 1);
                automatic logic [8:0] row = 9'(sl) - 9'(offy);   // row of the picture (9-bit: < 0 wraps high)
                pf_par <= sl[0];
                lb_ok[sl[0]] <= shown_ok && row < 9'(ph);
                pf_row <= 8'(row);
                pf_on  <= shown_ok && row < 9'(ph);
                pf_i   <= '0;
            end else if (pf_on) begin
                pf_i <= pf_i + 1'b1;
                if (pf_i == 10'd639) pf_on <= 1'b0;
            end
        end
    end
    always_ff @(posedge clk) begin
        if (pf_i < 10'd320)      d_addr <= FB_AW'({pf_row, 8'd0}) + FB_AW'({pf_row, 6'd0}) + FB_AW'(pf_i);
        else if (pf_i < 10'd480) d_addr <= FB_AW'(CB_BASE) + FB_AW'({pf_row[7:1], 7'd0}) + FB_AW'({pf_row[7:1], 5'd0}) + FB_AW'(pf_i - 10'd320);
        else                     d_addr <= FB_AW'(CR_BASE) + FB_AW'({pf_row[7:1], 7'd0}) + FB_AW'({pf_row[7:1], 5'd0}) + FB_AW'(pf_i - 10'd480);
        // the address goes out one clock after pf_i: its data FB_LAT clocks after that
        pq_v[0] <= pf_on; pq_par[0] <= pf_par; pq_i[0] <= pf_i;
        for (int n = 1; n <= FB_LAT; n++) begin pq_v[n] <= pq_v[n-1]; pq_par[n] <= pq_par[n-1]; pq_i[n] <= pq_i[n-1]; end
        if (pq_v[FB_LAT]) begin
            automatic logic [9:0] i = pq_i[FB_LAT];
            if (i < 10'd320)      lby[pq_par[FB_LAT]][9'(i)] <= d_data;
            else if (i < 10'd480) lbu[pq_par[FB_LAT]][8'(i - 10'd320)] <= d_data;
            else                  lbv[pq_par[FB_LAT]][8'(i - 10'd480)] <= d_data;
        end
    end

    // ---- pixels ---------------------------------------------------------------------------------
    // stage 1: where; stage 2: line buffer; stage 3: products; stage 4: sums, clip, dither; out
    logic       s1_in, s1_par, s1_hs, s1_vs;
    logic [1:0] s1_d;
    logic [8:0] s1_x;
    always_ff @(posedge clk) begin
        automatic logic [9:0] sx = 10'(hx >> 1) - 10'(offx);
        s1_par <= vy[1];
        s1_in  <= hx < 10'(HA) && vy < 10'(VA) && lb_ok[vy[1]] && sx < 10'(pw);
        s1_x   <= 9'(sx);
        s1_d   <= {vy[0], hx[0]};
        s1_hs  <= !(hx >= 10'(HA + HFP) && hx < 10'(HA + HFP + HSY));
        s1_vs  <= !(vy >= 10'(VA + VFP) && vy < 10'(VA + VFP + VSY));
    end
    logic       s2_in, s2_hs, s2_vs;
    logic [1:0] s2_d;
    logic [7:0] s2_y, s2_u, s2_v;
    always_ff @(posedge clk) begin
        s2_in <= s1_in; s2_hs <= s1_hs; s2_vs <= s1_vs; s2_d <= s1_d;
        s2_y  <= lby[s1_par][s1_x];
        s2_u  <= lbu[s1_par][s1_x[8:1]];
        s2_v  <= lbv[s1_par][s1_x[8:1]];
    end
    logic       s3_in, s3_hs, s3_vs;
    logic [1:0] s3_d;
    logic signed [19:0] s3_yc, s3_rv, s3_gu, s3_gv, s3_bu;
    always_ff @(posedge clk) begin
        s3_in <= s2_in; s3_hs <= s2_hs; s3_vs <= s2_vs; s3_d <= s2_d;
        s3_yc <= 20'sd298 * (20'(s2_y) - 20'sd16);
        s3_rv <= 20'sd409 * (20'(s2_v) - 20'sd128);
        s3_gu <= 20'sd100 * (20'(s2_u) - 20'sd128);
        s3_gv <= 20'sd208 * (20'(s2_v) - 20'sd128);
        s3_bu <= 20'sd516 * (20'(s2_u) - 20'sd128);
    end
    function automatic logic [3:0] to4(input logic signed [19:0] sum, input logic [1:0] d);
        logic signed [19:0] v;
        logic [8:0] w;
        v = (sum + 20'sd128) >>> 8;
        w = (v < 0) ? 9'd0 : (v > 20'sd255) ? 9'd255 : 9'(v);
        case (d)                       // 2x2 ordered dither: offsets 0, 8, 12, 4
            2'b00: w = w + 9'd0;
            2'b01: w = w + 9'd8;
            2'b10: w = w + 9'd12;
            default: w = w + 9'd4;
        endcase
        return (w > 9'd255) ? 4'hF : w[7:4];
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin vga_r <= '0; vga_g <= '0; vga_b <= '0; vga_hs <= 1'b1; vga_vs <= 1'b1; end
        else begin
            vga_hs <= s3_hs; vga_vs <= s3_vs;
            vga_r <= s3_in ? to4(s3_yc + s3_rv, s3_d) : 4'd0;
            vga_g <= s3_in ? to4(s3_yc - s3_gu - s3_gv, s3_d) : 4'd0;
            vga_b <= s3_in ? to4(s3_yc + s3_bu, s3_d) : 4'd0;
        end
    end
endmodule

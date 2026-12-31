// VGA 640 x 480 at 60 Hz (a pixel every other 50 MHz clock): the sinogram (detector across, view
// row down, x = 32..287, y = 64..319) and the image (x = 352..607, y = 64..319), both 4-bit grey
// from their memories; text in 80 x 30 cells of 8 x 16 (the 8 x 8 font, lines doubled): the fixed
// text from ct_static() and rows 21..23 from the dynamic text memory (ct_text). ct_model.screen()
// draws the same.
module ct_vga (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        pix_en,
    output logic [15:0] sg_ra,           // the sinogram's read port {row, detector}
    input  logic [3:0]  sg_rd,           // a clock later
    output logic [11:0] dv_ra,           // the display's {y, group}
    input  logic [63:0] dv_rd,
    input  logic        tw_we,
    input  logic [7:0]  tw_addr,
    input  logic [5:0]  tw_code,
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs
);
`include "ch_art.svh"
`include "ct_tables.svh"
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
    wire iny = vc >= 10'd64 && vc < 10'd320;
    wire insg = iny && hc >= 10'd32 && hc < 10'd288;
    wire inim = iny && hc >= 10'd352 && hc < 10'd608;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [9:0] sy = vc - 10'd64;
    wire [9:0] sx = hc - 10'd32;
    wire [9:0] ix = hc - 10'd352;
    /* verilator lint_on UNUSEDSIGNAL */
    // registered with the pixel's stage 0, so the memories answer in time for its stage 1
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin sg_ra <= '0; dv_ra <= '0; end
        else if (pix_en) begin
            sg_ra <= {sy[7:0], sx[7:0]};
            dv_ra <= {sy[7:0], ix[7:4]};
        end

    // ---- text -------------------------------------------------------------------------------------
    logic [5:0] dyn [240];
    initial for (int i = 0; i < 240; i++) dyn[i] = '0;
    always_ff @(posedge clk) if (tw_we) dyn[tw_addr] <= tw_code;
    wire [4:0] trow = vc[8:4];
    wire [6:0] tcol = hc[9:3];
    logic [7:0] stat;
    logic [5:0] dchr;
    always_comb begin
        stat = ct_static(trow, tcol);
        dchr = (trow >= 5'd21 && trow <= 5'd23 && tcol < 7'd80) ?
               dyn[8'(trow - 5'd21) * 8'd80 + 8'(tcol)] : 6'd0;
    end

    // ---- pixels: stage 0 registers the lookups (the memories answer meanwhile), stage 1 the colour,
    // stage 2 the pins
    logic        de_0, hs_0, vs_0, sg_0, im_0, de_1, hs_1, vs_1;
    logic [3:0]  lane_0;
    logic [5:0]  t_ch;
    logic [1:0]  t_cl;
    logic [2:0]  t_x, t_y;
    logic [11:0] rgb;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            de_0 <= 1'b0; hs_0 <= 1'b1; vs_0 <= 1'b1; sg_0 <= 1'b0; im_0 <= 1'b0; lane_0 <= '0;
            de_1 <= 1'b0; hs_1 <= 1'b1; vs_1 <= 1'b1;
            t_ch <= '0; t_cl <= '0; t_x <= '0; t_y <= '0; rgb <= '0;
            vga_hs <= 1'b1; vga_vs <= 1'b1; vga_r <= '0; vga_g <= '0; vga_b <= '0;
        end else if (pix_en) begin
            de_0 <= de; hs_0 <= !(hc >= 10'd656 && hc < 10'd752); vs_0 <= !(vc >= 10'd490 && vc < 10'd492);
            sg_0 <= insg; im_0 <= inim; lane_0 <= ix[3:0];
            t_ch <= (dchr != 6'd0) ? dchr : stat[5:0];
            t_cl <= (dchr != 6'd0) ? 2'd2 : stat[7:6];
            t_x <= hc[2:0]; t_y <= vc[3:1];
            // stage 1
            de_1 <= de_0; hs_1 <= hs_0; vs_1 <= vs_0;
            begin
                automatic logic [7:0] frow = ch_font(t_ch, t_y);
                automatic logic       on = t_ch != '0 && frow[3'd7 - t_x];
                automatic logic [3:0] iv = dv_rd[4*lane_0 +: 4];
                if (sg_0)      rgb <= {sg_rd, sg_rd, sg_rd};
                else if (im_0) rgb <= {iv, iv, iv};
                else if (on)   rgb <= (t_cl == 2'd0) ? 12'hEE2 : (t_cl == 2'd1) ? 12'hCCC : 12'hFFF;
                else           rgb <= 12'h000;
            end
            // stage 2
            vga_hs <= hs_1; vga_vs <= vs_1;
            {vga_r, vga_g, vga_b} <= de_1 ? rgb : 12'h000;
        end
    end
endmodule

// VGA 640 x 480 at 60 Hz (a pixel every other 50 MHz clock), sl_model.screen: the map 1:1 at
// x, y < 480 (map column vx + x, row vy + 479 - y), the overlay layers and the robot on it, the text
// panel at x >= 480 (80 x 30 cells of 8 x 16, the 8 x 8 font with its lines doubled: fixed text
// from sl_static(), rows 3..12 of columns 60..79 from the dynamic text memory).
// frame: a pulse as each frame's picture ends (line 480).
module sl_vga (
    input  logic         clk,
    input  logic         rst_n,
    input  logic [5:0]   vx, vy,             // the view's corner (map cells)
    input  logic [8:0]   rx, ry,             // the robot's cell
    output logic [11:0]  mb_addr,            // the map's port B (both banks)
    input  logic [255:0] mb_rd [2],          // a clock later
    output logic [17:0]  ovb_addr,           // the overlay layers' port B
    input  logic         ovb_rd [3],
    input  logic         tw_we,
    input  logic [7:0]   tw_addr,
    input  logic [5:0]   tw_code,
    output logic         frame,
    output logic [3:0]   vga_r, vga_g, vga_b,
    output logic         vga_hs, vga_vs
);
`include "ch_art.svh"
`include "sl_tables.svh"
    logic pix_en;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) pix_en <= 1'b0;
        else        pix_en <= !pix_en;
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
    assign frame = pix_en && hc == 10'd0 && vc == 10'd480;
    wire       de = hc < 10'd640 && vc < 10'd480;
    wire       inmap = hc < 10'd480 && vc < 10'd480;
    wire [8:0] mcol = 9'(vx) + hc[8:0];
    wire [8:0] mrow = 9'(vy) + 9'd479 - vc[8:0];

    // ---- text -------------------------------------------------------------------------------------
    logic [5:0] dyn [200];
    initial for (int i = 0; i < 200; i++) dyn[i] = '0;
    always_ff @(posedge clk) if (tw_we) dyn[tw_addr] <= tw_code;
    wire [4:0] trow = vc[8:4];
    wire [6:0] tcol = hc[9:3];
    logic [8:0] stat;
    logic [5:0] dchr;
    always_comb begin
        stat = sl_static(trow, tcol);
        dchr = (trow >= 5'd3 && trow < 5'd13 && tcol >= 7'd60 && tcol < 7'd80) ?
               dyn[8'(trow - 5'd3) * 8'd20 + 8'(tcol - 7'd60)] : 6'd0;
    end

    // ---- pixels: stage 0 registers the lookups (the memories answer meanwhile), stage 1 the
    // colour, stage 2 the pins
    logic        de_0, hs_0, vs_0, map_0, rob_0, de_1, hs_1, vs_1;
    logic [5:0]  t_ch;
    logic [2:0]  t_cl;
    logic [2:0]  t_x, t_y;
    logic        bank_0;
    logic [4:0]  byte_0;
    logic [11:0] rgb;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mb_addr <= '0; ovb_addr <= '0;
            de_0 <= 1'b0; hs_0 <= 1'b1; vs_0 <= 1'b1; map_0 <= 1'b0; rob_0 <= 1'b0; de_1 <= 1'b0;
            hs_1 <= 1'b1; vs_1 <= 1'b1; t_ch <= '0; t_cl <= '0; t_x <= '0; t_y <= '0; bank_0 <= 1'b0;
            byte_0 <= '0; rgb <= '0; vga_hs <= 1'b1; vga_vs <= 1'b1; vga_r <= '0; vga_g <= '0; vga_b <= '0;
        end else if (pix_en) begin
            mb_addr <= {mrow, mcol[8:6]};
            ovb_addr <= {mrow, mcol};
            bank_0 <= mcol[5]; byte_0 <= mcol[4:0];
            de_0 <= de; hs_0 <= !(hc >= 10'd656 && hc < 10'd752); vs_0 <= !(vc >= 10'd490 && vc < 10'd492);
            map_0 <= inmap;
            rob_0 <= ((mcol >= rx) ? mcol - rx : rx - mcol) <= 9'd2 && ((mrow >= ry) ? mrow - ry : ry - mrow) <= 9'd2;
            t_ch <= (dchr != 6'd0) ? dchr : stat[5:0];
            t_cl <= (dchr != 6'd0) ? 3'd6 : stat[8:6];
            t_x <= hc[2:0]; t_y <= vc[3:1];
            // stage 1
            de_1 <= de_0; hs_1 <= hs_0; vs_1 <= vs_0;
            begin
                automatic logic [7:0]  frow = ch_font(t_ch, t_y);
                automatic logic        on = t_ch != '0 && frow[3'd7 - t_x];
                automatic logic [7:0]  l = mb_rd[bank_0][8 * byte_0 +: 8];
                automatic logic [3:0]  g = 4'd7 - 4'($signed(l) >>> 4);
                if (map_0) begin
                    if (rob_0)          rgb <= 12'h48F;
                    else if (ovb_rd[0]) rgb <= 12'hF00;
                    else if (ovb_rd[1]) rgb <= 12'h0C0;
                    else if (ovb_rd[2]) rgb <= 12'hF80;
                    else                rgb <= {g, g, g};
                end else if (on) begin
                    case (t_cl)
                        3'd0: rgb <= 12'hEE2;
                        3'd1: rgb <= 12'hCCC;
                        3'd2: rgb <= 12'h0C0;
                        3'd3: rgb <= 12'hF80;
                        3'd4: rgb <= 12'hF00;
                        3'd5: rgb <= 12'h48F;
                        default: rgb <= 12'hFFF;
                    endcase
                end else rgb <= 12'h000;
            end
            // stage 2
            vga_hs <= hs_1; vga_vs <= vs_1;
            {vga_r, vga_g, vga_b} <= de_1 ? rgb : 12'h000;
        end
    end
endmodule

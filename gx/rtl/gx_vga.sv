// VGA 640 x 480 at 60 Hz (a pixel every 4 clocks at 100 MHz) showing the framebuffer, each of its
// 320 x 240 pixels as a 2 x 2 block, through the palette (gx_pal). Sync pulses active low.
//   h: 640 visible, 16 front porch, 96 sync, 48 back porch (800)
//   v: 480 visible, 10 front porch,  2 sync, 33 back porch (525)
// The last time a framebuffer pixel is shown in a frame (odd line, odd column) its level goes down
// by the trail setting's amount (gx_model.decay), written back on port A while the next read waits:
//   pixel clock c: address out (c+1), data (c+3): write-back at c+3, picture captured at c+4.
module gx_vga import gx_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [3:0]  dec,               // the trail setting's level loss a frame
    output logic [16:0] fb_addr,
    output logic        fb_we,
    output logic [5:0]  fb_d,
    input  logic [5:0]  fb_q,              // two clocks after fb_addr
    output logic        vblank,            // pulse: the first clock of the vertical blanking
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs
);
`include "gx_tables.svh"
    logic [1:0] cd;
    logic [9:0] hc, vc;
    wire ce = cd == 2'd0;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cd <= '0; hc <= '0; vc <= '0;
        end else begin
            cd <= cd + 1'b1;
            if (ce) begin
                if (hc == 10'd799) begin
                    hc <= '0;
                    vc <= (vc == 10'd524) ? 10'd0 : vc + 10'd1;
                end else hc <= hc + 10'd1;
            end
        end
    end
    assign vblank = ce && hc == 10'd0 && vc == 10'd480;

    logic [16:0] row, raddr;
    logic        vis0, hs0, vs0, last0;
    always_ff @(posedge clk) begin
        row <= 17'(vc[9:1]) * 17'd320;
        if (ce) raddr <= row + 17'(hc[9:1]);
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            vis0 <= 1'b0; hs0 <= 1'b1; vs0 <= 1'b1; last0 <= 1'b0;
        end else if (ce) begin
            vis0  <= (hc < 10'd640) && (vc < 10'd480);
            last0 <= (hc < 10'd640) && (vc < 10'd480) && hc[0] && vc[0];
            hs0   <= !((hc >= 10'd656) && (hc < 10'd752));
            vs0   <= !((vc >= 10'd490) && (vc < 10'd492));
        end
    end
    logic [3:0] ce_d;
    logic [3:0] t1, t2, t3;                // {vis, hs, vs, last}
    logic [16:0] a2, a3;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ce_d <= '0; t1 <= 4'b0110; t2 <= 4'b0110; t3 <= 4'b0110;
        end else begin
            ce_d <= {ce_d[2:0], ce};
            t1 <= {vis0, hs0, vs0, last0};
            t2 <= t1;
            t3 <= t2;
        end
    end
    always_ff @(posedge clk) begin a2 <= raddr; a3 <= a2; end
    // port A: the write-back at c+3 (ce_d[2]), the read address otherwise
    wire wb = ce_d[2] && t2[0];
    assign fb_we   = wb;
    assign fb_addr = wb ? a2 : raddr;
    assign fb_d    = {fb_q[5:4], (fb_q[3:0] > dec) ? fb_q[3:0] - dec : 4'd0};
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            {vga_r, vga_g, vga_b} <= '0; vga_hs <= 1'b1; vga_vs <= 1'b1;
        end else if (ce_d[3]) begin
            {vga_r, vga_g, vga_b} <= t3[3] ? gx_pal(fb_q) : 12'h000;
            vga_hs <= t3[2];
            vga_vs <= t3[1];
        end
    end
endmodule

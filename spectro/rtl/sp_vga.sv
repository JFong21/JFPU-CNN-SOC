// The spectrogram's picture: 640x480 at 60 Hz from the column RAM, no frame buffer.
//
//   x 0..511    spectrogram: column (wcol + 1 + x) mod 512, so the newest column (wcol) is at
//               x = 511 and the picture scrolls left as columns are added
//   x 512..639  live spectrum: a bar per bin, (pixel / 2) pixels long, from the newest column
//   y           bin (479 - y) / 2: 0 Hz at the bottom, bin 239 (22.8 kHz) at the top; with
//               zoom, bin (479 - y) / 4: 0 .. 11.4 kHz, where voices and most sounds are
//
// Column RAM: 512 columns x 256 bins x 8 bits (1 Mbit, 32 RAMB36 if Vivado packs it as
// expected), written by sp_engine one bin per clock, read here. Colour: a 256 x 12-bit map ROM.
//
// Timing: 100 MHz clk, pixel clock enable every 4th clock (25 MHz; 800 x 525 pixels a frame =
// 59.5 Hz, which monitors accept as 640x480@60). Both syncs are active low. The fetch for the
// pixel at (hc, vc) is issued on its enable clock, the RAM and the colour ROM answer in the
// next two clocks, and the pins change on the following enable: everything, syncs included,
// comes out one pixel late, so the timing on the pins is exact.
module sp_vga import sp_pkg::*; #(
    parameter CMAP_INIT = "sp_cmap.hex"
)(
    input  logic                         clk,
    input  logic                         rst_n,
    input  logic                         wr_en,
    input  logic [SP_NCOL_LOG2+7:0]      wr_addr,     // {column, bin}
    input  logic [7:0]                   wr_data,
    input  logic [SP_NCOL_LOG2-1:0]      wcol,
    input  logic                         zoom,        // live, from SW10
    output logic [3:0]                   vga_r,
    output logic [3:0]                   vga_g,
    output logic [3:0]                   vga_b,
    output logic                         vga_hs,
    output logic                         vga_vs
);
    localparam int CL = SP_NCOL_LOG2;
    localparam int H_VIS = 640, H_FP = 16, H_SY = 96, H_TOT = 800;
    localparam int V_VIS = 480, V_FP = 10, V_SY = 2,  V_TOT = 525;
    localparam int SPEC_W = 1 << CL;

    logic [7:0]  colram [2 ** (CL + 8)];
    logic [11:0] cmap [256];
    initial $readmemh(CMAP_INIT, cmap);

    logic [1:0] div;
    logic       ce, ce1;
    logic [9:0] hc, vc;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            div <= '0; ce1 <= 1'b0; hc <= '0; vc <= '0;
        end else begin
            div <= div + 1'b1;
            ce1 <= ce;
            if (ce) begin
                if (hc == 10'(H_TOT - 1)) begin
                    hc <= '0;
                    vc <= vc == 10'(V_TOT - 1) ? '0 : vc + 10'd1;
                end else hc <= hc + 10'd1;
            end
        end
    end
    assign ce = &div;

    // what the pixel at (hc, vc) is
    logic         vis, spec, hs, vs;
    logic [7:0]   bin;
    logic [CL-1:0] col;
    logic [6:0]   bar;
    always_comb begin
        logic [9:0] yb;
        vis  = hc < 10'(H_VIS) && vc < 10'(V_VIS);
        spec = hc < 10'(SPEC_W);
        yb   = 10'(V_VIS - 1) - vc;
        bin  = zoom ? {1'b0, yb[8:2]} : yb[8:1];
        col  = spec ? wcol + 1'b1 + CL'(hc) : wcol;
        bar  = 7'(hc - 10'(SPEC_W));
        hs   = !(hc >= 10'(H_VIS + H_FP) && hc < 10'(H_VIS + H_FP + H_SY));
        vs   = !(vc >= 10'(V_VIS + V_FP) && vc < 10'(V_VIS + V_FP + V_SY));
    end

    logic [7:0]  ram_q, pq;
    logic [11:0] cq;
    logic        vis1, spec1, hs1, vs1, vis2, spec2, hs2, vs2;
    logic [6:0]  bar1, bar2;
    always_ff @(posedge clk) begin
        if (wr_en) colram[wr_addr] <= wr_data;
        if (ce) ram_q <= colram[{col, bin}];
    end
    always_ff @(posedge clk) begin
        if (ce) begin
            vis1 <= vis; spec1 <= spec; hs1 <= hs; vs1 <= vs; bar1 <= bar;
        end
        if (ce1) begin
            cq <= cmap[ram_q];
            pq <= ram_q;
            vis2 <= vis1; spec2 <= spec1; hs2 <= hs1; vs2 <= vs1; bar2 <= bar1;
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            {vga_r, vga_g, vga_b} <= '0;
            vga_hs <= 1'b1;
            vga_vs <= 1'b1;
        end else if (ce) begin
            logic on;
            on = vis2 && (spec2 || bar2 < pq[7:1]);
            {vga_r, vga_g, vga_b} <= on ? cq : 12'd0;
            vga_hs <= hs2;
            vga_vs <= vs2;
        end
    end
endmodule

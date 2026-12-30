// VGA 640 x 480 at 60 Hz (a pixel every CE_DIV clocks) showing the wind tunnel twice, each cell
// as 2 x 2 pixels:
//   speed view       x 64..575, y  64..64+2H-1   (turbo colours: dark blue still, red fast)
//   vorticity view   x 64..575, y 240..240+2H-1  (orange clockwise, blue anticlockwise)
//   colour bars      under each view (8 lines, 16 below the view's top + 2H)
//   setting bars     y 416 inflow speed (green, 12 px a step), 432 tau (white, 32 px),
//                    448 picture gain (blue, 64 px); x 592..607: y 64 paused (red), 96 parabolic
//                    inflow (yellow), 128 painter at work (white)
// Solid cells are grey, read from the live mask (so drawing shows while paused); the brush is
// shown at the cursor in inverted colours. Sync pulses active low.
// Every stage runs each clock; data for a pixel leaves 4 clocks after its address was set.
module wt_vga #(
    parameter int CE_DIV = 4,
    parameter int W = 256,
    parameter int H = 64
)(
    input  logic        clk,
    input  logic        rst_n,
    output logic [$clog2(W*H)-1:0] raddr,  // display RAM and live mask copy (2-clock reads)
    input  logic [16:0] dd,               // {solid, speed, vorticity}
    input  logic        dm,               // live mask
    input  logic [7:0]  cx, cy,
    input  logic [2:0]  br,
    input  logic [5:0]  uidx,
    input  logic [3:0]  tidx,
    input  logic [2:0]  gain,
    input  logic        paused, parab, busy,
    output logic        vblank,           // pulse: first clock of vertical blanking
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs
);
`include "wt_tables.svh"
    localparam int XW = $clog2(W), YW = $clog2(H);
    localparam int X0 = 64, Y0 = 64, Y1 = 240;
    logic [$clog2(CE_DIV)-1:0] cd;
    logic [9:0] hc, vc;
    wire ce = (cd == '0);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cd <= '0; hc <= '0; vc <= '0;
        end else begin
            cd <= (cd == $bits(cd)'(CE_DIV - 1)) ? '0 : cd + 1'b1;
            if (ce) begin
                if (hc == 10'd799) begin
                    hc <= '0;
                    vc <= (vc == 10'd524) ? 10'd0 : vc + 10'd1;
                end else hc <= hc + 10'd1;
            end
        end
    end
    assign vblank = ce && hc == 10'd0 && vc == 10'd480;

    // ---------------- stage A (on ce): what the pixel is
    typedef enum logic [2:0] { K_BG, K_SPEED, K_VORT, K_BARS, K_BARV, K_FILL } kind_t;
    kind_t      ka;
    logic [11:0] fill_a;                  // colour of a fill pixel
    logic [7:0]  bar_a;                   // colour bar index
    logic [9:0]  celx, cely;
    logic        vis_a, hs_a, vs_a;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ka <= K_BG; fill_a <= '0; bar_a <= '0; celx <= '0; cely <= '0; raddr <= '0;
            vis_a <= 1'b0; hs_a <= 1'b1; vs_a <= 1'b1;
        end else if (ce) begin
            logic inx;
            logic [9:0] rx;
            inx = (hc >= 10'(X0)) && (hc < 10'(X0 + 2 * W));
            rx  = hc - 10'(X0);
            vis_a <= (hc < 10'd640) && (vc < 10'd480);
            hs_a  <= !((hc >= 10'd656) && (hc < 10'd752));
            vs_a  <= !((vc >= 10'd490) && (vc < 10'd492));
            ka <= K_BG;
            fill_a <= 12'h000;
            bar_a <= rx[8:1];
            celx <= {1'b0, rx[9:1]};
            if (inx && vc >= 10'(Y0) && vc < 10'(Y0 + 2 * H)) begin
                ka <= K_SPEED;
                cely <= (vc - 10'(Y0)) >> 1;
                raddr <= {YW'((vc - 10'(Y0)) >> 1), XW'(rx[9:1])};
            end else if (inx && vc >= 10'(Y1) && vc < 10'(Y1 + 2 * H)) begin
                ka <= K_VORT;
                cely <= (vc - 10'(Y1)) >> 1;
                raddr <= {YW'((vc - 10'(Y1)) >> 1), XW'(rx[9:1])};
            end else if (inx && vc >= 10'(Y0 + 2 * H + 8) && vc < 10'(Y0 + 2 * H + 16)) begin
                ka <= K_BARS;
            end else if (inx && vc >= 10'(Y1 + 2 * H + 8) && vc < 10'(Y1 + 2 * H + 16)) begin
                ka <= K_BARV;
            end else begin
                ka <= K_FILL;
                if (vc >= 10'd416 && vc < 10'd424 && hc >= 10'(X0) && hc < 10'(X0) + 10'(uidx) * 10'd12) fill_a <= 12'h0c3;
                if (vc >= 10'd432 && vc < 10'd440 && hc >= 10'(X0) && hc < 10'(X0) + 10'(tidx) * 10'd32) fill_a <= 12'hccc;
                if (vc >= 10'd448 && vc < 10'd456 && hc >= 10'(X0) && hc < 10'(X0) + 10'(gain) * 10'd64) fill_a <= 12'h48f;
                if (hc >= 10'd592 && hc < 10'd608) begin
                    if (vc >= 10'd64 && vc < 10'd80 && paused) fill_a <= 12'hf00;
                    if (vc >= 10'd96 && vc < 10'd112 && parab) fill_a <= 12'hfe0;
                    if (vc >= 10'd128 && vc < 10'd144 && busy) fill_a <= 12'hfff;
                end
            end
        end
    end

    // ---------------- stages B, C (every clock): brush test beside the RAM read
    logic [21:0] d2;
    logic [7:0]  rr;
    logic        brush_c;
    always_ff @(posedge clk) begin
        logic signed [10:0] dx, dy;
        dx = $signed({1'b0, celx}) - $signed({3'b000, cx});
        dy = $signed({1'b0, cely}) - $signed({3'b000, cy});
        d2 <= 22'(dx * dx) + 22'(dy * dy);
        rr <= 8'(br) * 8'(br) + 8'(br);
        brush_c <= (22'(rr) >= d2);
    end
    logic [2:0]  kb, kc;
    logic [11:0] fb, fc;
    logic [7:0]  bb, bc;
    logic [2:0]  tb, tc, td;
    always_ff @(posedge clk) begin
        kb <= ka; kc <= kb;
        fb <= fill_a; fc <= fb;
        bb <= bar_a; bc <= bb;
        tb <= {vis_a, hs_a, vs_a}; tc <= tb; td <= tc;
    end

    // ---------------- stage D: colour (RAM data arrived after stage C)
    logic [11:0] col;
    always_ff @(posedge clk) begin
        logic [11:0] c;
        case (kind_t'(kc))
            K_SPEED: c = PAL_SPEED[dd[15:8]];
            K_VORT:  c = PAL_VORT[dd[7:0]];
            K_BARS:  c = PAL_SPEED[bc];
            K_BARV:  c = PAL_VORT[bc ^ 8'h80];
            K_FILL:  c = fc;
            default: c = 12'h000;
        endcase
        if ((kind_t'(kc) == K_SPEED || kind_t'(kc) == K_VORT) && dm) c = 12'h999;
        if ((kind_t'(kc) == K_SPEED || kind_t'(kc) == K_VORT) && brush_c) c = ~c;
        col <= c;
    end

    // ---------------- output: the pixel whose address was set 4 clocks ago
    logic [3:0] ce_d;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) ce_d <= '0;
        else ce_d <= {ce_d[2:0], ce};
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            {vga_r, vga_g, vga_b} <= '0; vga_hs <= 1'b1; vga_vs <= 1'b1;
        end else if (ce_d[3]) begin
            {vga_r, vga_g, vga_b} <= td[2] ? col : 12'h000;
            vga_hs <= td[1];
            vga_vs <= td[0];
        end
    end
endmodule

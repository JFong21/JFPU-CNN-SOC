// The display: 640x480 at 60 Hz, a pixel every other 50 MHz clock (sd_model.screen()).
//   view 0  the depth map doubled: Turbo colours (near red, far blue), invalid pixels black
//        1  the left camera's grey picture doubled
//        2  side by side at 1x on rows 120..359: grey left, depth right
//        3  the depth colours over the grey picture (half each), invalid pixels dim grey
//   scale   colour index = 2 x (4 d + q) instead of 4 d + q (for scenes with small disparities)
// Each pixel: its frame buffer address on the first clock of its pair (read), its colour on the
// second; the pins change on the clock after, with the syncs delayed to match. The view, the
// scale and whether a depth frame is on the screen are taken at each vsync (swap).
module sd_disp import sd_pkg::*; (
    input  logic          clk,
    input  logic          rst_n,
    input  logic [1:0]    view_sw,
    input  logic          scale_sw,
    input  logic          shown_ok,     // a depth frame is on the screen
    output logic          vsync_pulse,  // to the buffer controller: swap now
    output logic          r_en,
    output logic [AB-1:0] r_addr,
    input  logic [8:0]    r_d,
    input  logic [7:0]    r_g,
    output logic [3:0]    vga_r,
    output logic [3:0]    vga_g,
    output logic [3:0]    vga_b,
    output logic          vga_hs,
    output logic          vga_vs
);
    `include "sd_turbo.svh"
    localparam int HA = 640, HFP = 16, HSY = 96, HBP = 48, HT = HA + HFP + HSY + HBP;   // 800
    localparam int VA = 480, VFP = 10, VSY = 2, VBP = 33, VT = VA + VFP + VSY + VBP;    // 525

    logic       pe;                     // the second clock of a pixel's pair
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

    logic       vs_d1, on, scale;
    logic [1:0] view;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin vs_d1 <= 1'b0; on <= 1'b0; scale <= 1'b0; view <= '0; end
        else begin
            vs_d1 <= vsync_pulse;
            if (vs_d1) begin on <= shown_ok; scale <= scale_sw; view <= view_sw; end
        end
    end

    // ---- first clock: the address ----------------------------------------------------------------------
    logic          act, sbs_in, left;
    logic [XB-1:0] sx;
    logic [YB-1:0] sy;
    always_comb begin
        act    = hx < 10'(HA) && vy < 10'(VA);
        sbs_in = vy >= 10'd120 && vy < 10'd360;
        left   = hx < 10'd320;
        if (view == 2'd2) begin
            sx = left ? XB'(hx) : XB'(hx - 10'd320);
            sy = YB'(vy - 10'd120);
        end else begin
            sx = XB'(hx >> 1);
            sy = YB'(vy >> 1);
        end
    end
    assign r_en   = !pe;
    assign r_addr = (act && sx < XB'(W) && sy < YB'(H)) ? AB'(sy) * AB'(W) + AB'(sx) : '0;

    // ---- second clock: the colour -----------------------------------------------------------------------
    logic [11:0] col;
    always_comb begin
        automatic logic [8:0]  dd  = r_d;
        automatic logic [8:0]  ix9 = scale ? {dd[7:0], 1'b0} : {1'b0, dd[7:0]};
        automatic logic [7:0]  ix  = ix9[8] ? 8'hFF : ix9[7:0];
        automatic logic        ok  = on && dd[8];
        automatic logic [11:0] t   = TURBO[ix];
        automatic logic [3:0]  g4  = r_g[7:4];
        case (view)
            2'd0: col = ok ? t : 12'h000;
            2'd1: col = {g4, g4, g4};
            2'd2: col = !sbs_in ? 12'h000 : left ? {g4, g4, g4} : (ok ? t : 12'h000);
            default: begin
                automatic logic [4:0] r5 = 5'(t[11:8]) + 5'(g4), g5 = 5'(t[7:4]) + 5'(g4), b5 = 5'(t[3:0]) + 5'(g4);
                col = ok ? {r5[4:1], g5[4:1], b5[4:1]} : {1'b0, g4[3:1], 1'b0, g4[3:1], 1'b0, g4[3:1]};
            end
        endcase
        if (!act) col = 12'h000;
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin vga_r <= '0; vga_g <= '0; vga_b <= '0; vga_hs <= 1'b1; vga_vs <= 1'b1; end
        else if (pe) begin
            {vga_r, vga_g, vga_b} <= col;
            vga_hs <= !(hx >= 10'(HA + HFP) && hx < 10'(HA + HFP + HSY));
            vga_vs <= !(vy >= 10'(VA + VFP) && vy < 10'(VA + VFP + VSY));
        end
    end
endmodule

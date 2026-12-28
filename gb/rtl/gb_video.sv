// LCD -> VGA: the console's 160x144 pixels (4 shades) into a triple-buffered frame buffer,
// shown 3x scaled (480x432) in the middle of 640x480 @ 60 Hz.
//
// The console draws at 59.73 Hz, VGA runs at 59.94 Hz, so frames can't line up. Triple
// buffering: the console writes one buffer, VGA shows another, the third holds the newest
// finished frame. At each VGA frame start the display switches to the newest finished frame
// if there is one; about every 4.6 s a frame is shown twice. No tearing.
//
//   frame buffer: 3 x 23040 entries of 2 bits (~5 RAMB36), write port at the console's pixel
//   writes, read port at the VGA pixel rate (25 MHz = every 4th clk of 100 MHz)
//   pal: 0 = green ("pea soup" LCD look), 1 = grey; outside the picture: a dark frame
//   lcd_on = 0 shows a blank (shade 0) screen, as the real LCD does
module gb_video (
    input  logic        clk,                 // 100 MHz
    input  logic        rst_n,
    input  logic        pix_we,              // one clk per pixel
    input  logic [7:0]  pix_x,
    input  logic [7:0]  pix_y,
    input  logic [1:0]  pix_c,
    input  logic        frame,               // one clk: a frame finished (start of vblank)
    input  logic        lcd_on,
    input  logic        pal,
    output logic [3:0]  vga_r,
    output logic [3:0]  vga_g,
    output logic [3:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs
);
    localparam int FB = 160 * 144;

    // ---------------------------------------------------------------- buffers
    logic [1:0] wb, rb, lb;                  // write, read (shown), latest finished
    logic       fresh;                       // lb holds a frame not shown yet
    logic       vstart;                      // VGA frame start (one clk)

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wb <= 2'd0; rb <= 2'd1; lb <= 2'd2; fresh <= 1'b0;
        end else begin
            logic [1:0] w, r, l;
            logic       f;
            w = wb; r = rb; l = lb; f = fresh;
            if (frame) begin
                l = w;
                w = 2'd3 - r - w;            // the buffer that is neither shown nor newest
                f = 1'b1;
            end
            if (vstart && f) begin
                r = l;
                f = 1'b0;
            end
            wb <= w; rb <= r; lb <= l; fresh <= f;
        end
    end

    function automatic logic [16:0] base(input logic [1:0] b);
        case (b)
            2'd0: return 17'd0;
            2'd1: return 17'(FB);
            default: return 17'(2 * FB);
        endcase
    endfunction

    wire [16:0] wa = base(wb) + {1'b0, pix_y, 7'd0} + {3'b0, pix_y, 5'd0} + {9'd0, pix_x};

    // ---------------------------------------------------------------- VGA 640x480 @ 60 Hz
    logic [1:0] pdiv;
    logic [9:0] hc, vc;
    wire        pce = pdiv == 2'd3;
    logic [7:0] sx, sy;                      // source pixel
    logic [1:0] ux, uy;                      // 0..2 inside the 3x3 block
    wire        hact = hc >= 10'd80 && hc < 10'd560;
    wire        vact = vc >= 10'd24 && vc < 10'd456;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pdiv <= 2'd0; hc <= 10'd0; vc <= 10'd0; sx <= 8'd0; sy <= 8'd0; ux <= 2'd0;
            uy <= 2'd0;
        end else begin
            pdiv <= pdiv + 2'd1;
            if (pce) begin
                if (hc == 10'd799) begin
                    hc <= 10'd0;
                    sx <= 8'd0; ux <= 2'd0;
                    if (vc == 10'd524) begin
                        vc <= 10'd0; sy <= 8'd0; uy <= 2'd0;
                    end else begin
                        vc <= vc + 10'd1;
                        if (vact) begin
                            if (uy == 2'd2) begin uy <= 2'd0; sy <= sy + 8'd1; end
                            else uy <= uy + 2'd1;
                        end
                    end
                end else begin
                    hc <= hc + 10'd1;
                    if (hact) begin
                        if (ux == 2'd2) begin ux <= 2'd0; sx <= sx + 8'd1; end
                        else ux <= ux + 2'd1;
                    end
                end
            end
        end
    end
    assign vstart = pce && hc == 10'd799 && vc == 10'd524;

    wire [16:0] ra = base(rb) + {1'b0, sy, 7'd0} + {3'b0, sy, 5'd0} + {9'd0, sx};
    logic [1:0] rq;
    gb_fbram #(.N (3 * FB)) u_fb (.clk, .we (pix_we), .wa, .wd (pix_c), .ra, .rq);

    // ---------------------------------------------------------------- colours
    function automatic logic [11:0] shade(input logic p, input logic [1:0] c);
        if (p) case (c)
            2'd0: return 12'hFFF;
            2'd1: return 12'hAAA;
            2'd2: return 12'h555;
            default: return 12'h000;
        endcase
        else case (c)
            2'd0: return 12'h9B1;
            2'd1: return 12'h7A1;
            2'd2: return 12'h363;
            default: return 12'h031;
        endcase
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            {vga_r, vga_g, vga_b} <= 12'h000; vga_hs <= 1'b1; vga_vs <= 1'b1;
        end else if (pce) begin
            logic [11:0] c;
            if (hc < 10'd640 && vc < 10'd480) begin
                if (hact && vact) c = shade(pal, lcd_on ? rq : 2'd0);
                else              c = 12'h222;
            end else c = 12'h000;
            {vga_r, vga_g, vga_b} <= c;
            vga_hs <= !(hc >= 10'd656 && hc < 10'd752);
            vga_vs <= !(vc >= 10'd490 && vc < 10'd492);
        end
    end
endmodule

// Frame buffer RAM: N x 2 bits, registered read (its own hierarchy level, see gb_ram.sv)
/* verilator lint_off DECLFILENAME */
(* keep_hierarchy = "yes" *)
module gb_fbram #(parameter int N = 69120) (
    input  logic        clk,
    input  logic        we,
    input  logic [16:0] wa,
    input  logic [1:0]  wd,
    input  logic [16:0] ra,
    output logic [1:0]  rq
);
    logic [1:0] mem [N];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        rq <= mem[ra];
    end
endmodule
/* verilator lint_on DECLFILENAME */

// The 3D graphics unit: a Wishbone slave (4 KB, slot 8 of the GFX build, 0x1800_0000) that
// takes screen-space triangles from the CPU, sets them up, rasterizes them tile by tile with a
// depth test and Gouraud shading into a 320x240 RGB565 framebuffer in DDR2, and shows a
// framebuffer on VGA (640x480, every pixel doubled). docs/learn/39-3d-graphics.md; the
// reference for every pixel is gfx/model/gfxmodel.py.
//
//   CPU --PUSH--> push FIFO --> gfx_setup --> triangle RAM (512 x 712 bits)
//                                                  |
//                         RENDER --> gfx_raster: per tile, every triangle touching it
//                                        | tile buffer A / B (32x32 {RGB565, Z16}, ping-pong)
//                                    gfx_drain --> DDR2 (back framebuffer)
//                                                  DDR2 (front framebuffer) --> gfx_scan --> VGA
//
// Registers (byte offsets; everything acks the next clock):
//   0x00 W CTRL       bit 0 RENDER: draw the list into FB_BASE (waits for setup to take every
//                     whole triangle in the FIFO; the words of a part-pushed one stay there for
//                     after the render, and CLEAR drops them); bit 1 CLEAR: empty the list and
//                     the FIFO. Ignored while STATUS.BUSY.
//   0x00 R STATUS     0 BUSY (render asked for or running), 1 SETUP (a whole triangle in the
//                     FIFO or setup working), 2 SWAP_PENDING, 3 OVERFLOW (a push into a full FIFO or a
//                     triangle past the list's end since CLEAR), 4 ROOM (9+ words free in the
//                     FIFO: room for a triangle), 5 VBLANK, 6 DDR2 calibrated
//   0x04 RW CONFIG    0 CULL (reset 1: drop back faces; 0: draw both sides), 1 SCAN (reset 0:
//                     VGA shows black)
//   0x08 RW FB_BASE   render target, DDR2 byte address (16-byte aligned)
//   0x0C RW SCAN_BASE framebuffer to show, DDR2 byte address; takes effect at the next vertical
//                     blank (STATUS.SWAP_PENDING until then)
//   0x10 RW BG        background RGB565
//   0x14 R  TRIS      triangles in the list
//   0x18 R  FRAMES    vertical blanks since reset
//   0x1C R  DROPPED   triangles setup dropped since CLEAR (off the guard band, no area, back
//                     faces with CULL, no pixel centre on screen)
//   0x20 R  PIX_IN    pixels inside a triangle in the last render
//   0x24 R  PIX_WR    pixels that passed the depth test in the last render
//   0x28 R  R_CYCLES  clocks of the last render
//   0x2C R  S_CYCLES  clocks setup worked since CLEAR
//   0x30 R  UNDERFLOW scanout rows that weren't in from DDR2 in time
//   0x40 W  PUSH      triangle words, 9 per triangle (gfxmodel.py: {Y, X} in 1/16 pixel, Z,
//                     {R, G, B} per vertex); dropped (and OVERFLOW set) when the FIFO is full
//
// DDR2: one command port to ddr_bridge (or ddr_arb's A side); the scanout's row reads go first,
// the tile writer's words fill the gaps. Every read answer is the scanout's.
module gfx_unit
    import gfx_pkg::*;
#(
    parameter int MAX_TRIS = 512,
    parameter int AW       = 23
)(
    input  logic          clk,
    input  logic          rst_n,
    // Wishbone slave
    input  logic          stb,
    input  logic          we,
    input  logic [31:0]   adr,
    input  logic [31:0]   dat_w,
    input  logic [3:0]    sel,
    output logic          ack,
    output logic [31:0]   dat_r,
    // DDR2 bridge command port
    input  logic          ddr_link_rst_n,
    input  logic          ddr_calib,
    output logic          ddr_c_valid,
    input  logic          ddr_c_ready,
    output logic          ddr_c_we,
    output logic [AW-1:0] ddr_c_addr,
    output logic [127:0]  ddr_c_wdata,
    output logic [15:0]   ddr_c_wbe,
    input  logic          ddr_r_valid,
    input  logic [127:0]  ddr_r_data,
    // VGA
    output logic [3:0]    vga_r,
    output logic [3:0]    vga_g,
    output logic [3:0]    vga_b,
    output logic          vga_hs,
    output logic          vga_vs,
    output logic          vga_sof
);
    localparam int TA = $clog2(MAX_TRIS);
    localparam int FD = 64;                    // push FIFO words

    // ---- registers ----------------------------------------------------------------------------
    logic        cull, scan_on;
    logic [AW-1:0] fb_word, scan_word;
    logic [15:0] bg;
    logic        render_req, push_ovf;
    logic [9:0]  off;
    assign off = adr[11:2];

    logic        s_busy, r_busy, s_ovf, pending, vblank;
    logic [TA:0] count;
    logic [31:0] dropped, s_cycles, frames, pix_in, pix_wr, r_cycles, underflow;
    logic [6:0]  fcnt;
    logic        busy;
    assign busy = render_req || r_busy;

    logic wr, rd;
    assign wr = stb && we;
    assign rd = stb && !we;
    logic ctrl_wr, push_wr, clear;
    assign ctrl_wr = wr && off == 10'h00 && sel[0] && !busy;
    assign clear   = ctrl_wr && dat_w[1];
    assign push_wr = wr && off == 10'h10 && sel == 4'hF;

    // a render starts once setup has taken every whole triangle: waiting for an empty FIFO would
    // hang the unit for good on a part-pushed triangle (CTRL, CLEAR included, is ignored while busy)
    logic tri_waiting;
    assign tri_waiting = fcnt >= 7'd9;
    logic start;
    assign start = render_req && !r_busy && !s_busy && !tri_waiting;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack        <= 1'b0;
            dat_r      <= '0;
            cull       <= 1'b1;
            scan_on    <= 1'b0;
            fb_word    <= '0;
            scan_word  <= '0;
            bg         <= '0;
            render_req <= 1'b0;
            push_ovf   <= 1'b0;
        end else begin
            ack <= stb;
            if (ctrl_wr && dat_w[0]) render_req <= 1'b1;
            if (start)               render_req <= 1'b0;
            if (clear)               push_ovf   <= 1'b0;
            if (push_wr && fcnt == 7'(FD)) push_ovf <= 1'b1;
            if (wr) begin
                case (off)
                    10'h01: if (sel[0]) {scan_on, cull} <= dat_w[1:0];
                    10'h02: fb_word   <= dat_w[AW+3:4];
                    10'h03: scan_word <= dat_w[AW+3:4];
                    10'h04: bg        <= dat_w[15:0];
                    default: ;
                endcase
            end
            if (rd) begin
                case (off)
                    10'h00: dat_r <= {25'd0, ddr_calib, vblank, fcnt <= 7'(FD - 9),
                                      push_ovf || s_ovf, pending, s_busy || tri_waiting, busy};
                    10'h01: dat_r <= {30'd0, scan_on, cull};
                    10'h02: dat_r <= 32'({fb_word, 4'd0});
                    10'h03: dat_r <= 32'({scan_word, 4'd0});
                    10'h04: dat_r <= {16'd0, bg};
                    10'h05: dat_r <= 32'(count);
                    10'h06: dat_r <= frames;
                    10'h07: dat_r <= dropped;
                    10'h08: dat_r <= pix_in;
                    10'h09: dat_r <= pix_wr;
                    10'h0A: dat_r <= r_cycles;
                    10'h0B: dat_r <= s_cycles;
                    10'h0C: dat_r <= underflow;
                    default: dat_r <= '0;
                endcase
            end
        end
    end

    // ---- push FIFO ----------------------------------------------------------------------------
    logic [31:0] fifo [FD];
    logic [5:0]  fwp, frp;
    logic        fpop;
    always_ff @(posedge clk) if (push_wr && fcnt != 7'(FD)) fifo[fwp] <= dat_w;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fwp  <= '0;
            frp  <= '0;
            fcnt <= '0;
        end else if (clear) begin            // CLEAR also drops a part-pushed triangle
            fwp  <= '0;
            frp  <= '0;
            fcnt <= '0;
        end else begin
            if (push_wr && fcnt != 7'(FD)) fwp <= fwp + 1'b1;
            if (fpop) frp <= frp + 1'b1;
            fcnt <= fcnt + 7'(push_wr && fcnt != 7'(FD)) - 7'(fpop);
        end
    end

    // ---- setup and the triangle RAM -------------------------------------------------------------
    logic          t_we;
    logic [TA-1:0] t_waddr, t_raddr;
    tri_t          t_wdata, t_q;
    gfx_setup #(.MAX_TRIS (MAX_TRIS)) u_setup (
        .clk, .rst_n, .hold (r_busy || start), .cull, .clear,
        .fifo_cnt (fcnt), .fifo_data (fifo[frp]), .fifo_pop (fpop),
        .t_we, .t_addr (t_waddr), .t_data (t_wdata),
        .busy (s_busy), .count, .dropped, .overflow (s_ovf), .cycles (s_cycles)
    );

    logic [TRI_W-1:0] tram [MAX_TRIS];
    always_ff @(posedge clk) begin
        if (t_we) tram[t_waddr] <= t_wdata;
        t_q <= tram[t_raddr];
    end

    // ---- raster, tile buffers, drain ------------------------------------------------------------
    logic        b_sel, b_we, d_start, d_clear, d_buf, d_busy, w_idle;
    logic [9:0]  b_raddr, b_waddr;
    logic [31:0] b_q, b_wdata;
    logic [3:0]  d_tx;
    logic [2:0]  d_ty;
    gfx_raster #(.MAX_TRIS (MAX_TRIS)) u_raster (
        .clk, .rst_n, .start, .count, .busy (r_busy),
        .t_addr (t_raddr), .t_q,
        .b_sel, .b_raddr, .b_q, .b_we, .b_waddr, .b_wdata,
        .d_start, .d_clear, .d_buf, .d_tx, .d_ty, .d_busy, .wr_idle (w_idle),
        .pix_in, .pix_wr, .cycles (r_cycles)
    );

    logic          dr_sel, dr_both, dr_we;
    logic [9:0]    dr_raddr, dr_waddr;
    logic [31:0]   dr_q, dr_wdata;
    logic          w_valid, w_ready;
    logic [AW-1:0] w_addr;
    logic [127:0]  w_data;
    gfx_drain #(.AW (AW)) u_drain (
        .clk, .rst_n, .start (d_start), .clear (d_clear), .buf_i (d_buf), .tx (d_tx), .ty (d_ty),
        .fb_word, .bg, .busy (d_busy),
        .d_sel (dr_sel), .d_both (dr_both), .d_raddr (dr_raddr), .d_q (dr_q),
        .d_we (dr_we), .d_waddr (dr_waddr), .d_wdata (dr_wdata),
        .w_valid, .w_ready, .w_addr, .w_data, .w_idle
    );

    // two buffers; the raster has b_sel, the drain has the other (both while clearing)
    logic [31:0] tb_q [2];
    for (genvar g = 0; g < 2; g++) begin : g_tbuf
        logic       mine, dr_mine;
        logic       we_g;
        logic [9:0] ra, wa;
        logic [31:0] wd;
        assign mine    = b_sel == 1'(g);
        assign dr_mine = dr_both || dr_sel == 1'(g);
        assign ra   = mine ? b_raddr : dr_raddr;
        assign we_g = (mine && !dr_both) ? b_we : (dr_mine && dr_we);
        assign wa   = (mine && !dr_both) ? b_waddr : dr_waddr;
        assign wd   = (mine && !dr_both) ? b_wdata : dr_wdata;
        gfx_tbuf u_buf (.clk, .ra, .q (tb_q[g]), .we (we_g), .wa, .wd);
    end
    assign b_q  = tb_q[b_sel];
    assign dr_q = tb_q[dr_sel];

    // ---- scanout ------------------------------------------------------------------------------
    logic          r_req, r_gnt;
    logic [AW-1:0] r_addr;
    gfx_scan #(.AW (AW)) u_scan (
        .clk, .rst_n, .link_rst_n (ddr_link_rst_n), .on (scan_on),
        .base_wr (wr && off == 10'h03), .base_new (dat_w[AW+3:4]),
        .pending, .frames, .vblank, .underflow,
        .r_req, .r_gnt, .r_addr, .r_valid (ddr_r_valid), .r_data (ddr_r_data),
        .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs, .vga_sof
    );

    // ---- DDR2 port: scanout reads first -----------------------------------------------------------
    assign ddr_c_valid = r_req || w_valid;
    assign ddr_c_we    = !r_req;
    assign ddr_c_addr  = r_req ? r_addr : w_addr;
    assign ddr_c_wdata = w_data;
    assign ddr_c_wbe   = r_req ? 16'h0000 : 16'hFFFF;
    assign r_gnt       = r_req && ddr_c_ready;
    assign w_ready     = !r_req && ddr_c_ready;
endmodule

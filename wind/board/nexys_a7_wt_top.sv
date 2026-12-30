// Nexys A7-100T top for the hardware wind tunnel: a lattice Boltzmann fluid solver (no CPU) on a
// 256 x 64 grid, ~6,100 time steps a second at 100 MHz, air flowing past obstacles you draw with a
// USB keyboard (the board's USB host chip presents it as PS/2), shown live on VGA as speed and
// vorticity.
//
//   keys    arrows move the cursor, Space draws, Delete / Backspace / X erases, [ ] brush size,
//           W/S wind faster/slower, A/D tau down/up (less/more viscous), - = picture gain,
//           P pause, N one step (paused), R restart the flow, F parabolic/plug inflow,
//           0..7 presets (empty, cylinder, airfoil, plate, step, two cylinders, blocks, slit),
//           C or Home cursor to the middle
//   buttons BTNU/BTND wind faster/slower, BTNC restart, BTNL/BTNR previous/next preset
//   SW[0]   parabolic inflow (flips F)   SW[1] pause
//   LEDs    2..0 brush radius, 3 paused, 4 parabolic, 5 painter, 6 solver running,
//           10..8 picture gain, 15 a step every ~2.7 s at full speed (heartbeat: steps bit 14)
//   7-seg   inflow speed (cells/step) left, tau right
//   clock   CLK_HZ: 100 MHz straight from the board oscillator; any other value (75 or 50 MHz if
//           100 doesn't close timing) comes from an MMCM (100 MHz x 9 / divider). VGA pixels every
//           CLK_HZ / 25 MHz clocks. In simulation (no SYNTHESIS) the MMCM is left out.
module nexys_a7_wt_top #(
    parameter int CLK_HZ = 100_000_000,
    parameter int DEB    = CLK_HZ / 100,        // button debounce, clocks (10 ms)
    parameter int MOVE_T = CLK_HZ / 40,         // cursor speed while an arrow is held: 40 cells/s
    parameter int W      = 256,
    parameter int H      = 64
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    input  logic        BTNC, BTNU, BTND, BTNL, BTNR,
    output logic [15:0] LED,
    input  logic        PS2_CLK,
    input  logic        PS2_DATA,
    output logic        CA, CB, CC, CD, CE, CF, CG, DP,
    output logic [7:0]  AN,
    output logic [3:0]  VGA_R,
    output logic [3:0]  VGA_G,
    output logic [3:0]  VGA_B,
    output logic        VGA_HS,
    output logic        VGA_VS
);
`include "wt_tables.svh"
    localparam int N = W * H, AW = $clog2(N);
    logic clk, locked;
`ifdef SYNTHESIS
`ifndef WT_NO_MMCM          // (scripts/est.sh: the open-source estimate has no MMCM model)
    generate
        if (CLK_HZ == 100_000_000) begin : g_direct
            BUFG u_bufg (.I (CLK100MHZ), .O (clk));
            assign locked = 1'b1;
        end else begin : g_mmcm
            logic clk_fb, clk_u;
            MMCME2_BASE #(.CLKIN1_PERIOD (10.0), .CLKFBOUT_MULT_F (9.0), .DIVCLK_DIVIDE (1),
                          .CLKOUT0_DIVIDE_F (100.0 * 9.0 / (CLK_HZ / 1.0e6))) u_mmcm (
                .CLKIN1 (CLK100MHZ), .CLKFBIN (clk_fb), .CLKFBOUT (clk_fb), .CLKOUT0 (clk_u),
                .LOCKED (locked), .RST (1'b0), .PWRDWN (1'b0),
                .CLKFBOUTB (), .CLKOUT0B (), .CLKOUT1 (), .CLKOUT1B (), .CLKOUT2 (), .CLKOUT2B (),
                .CLKOUT3 (), .CLKOUT3B (), .CLKOUT4 (), .CLKOUT5 (), .CLKOUT6 ());
            BUFG u_bufg (.I (clk_u), .O (clk));
        end
    endgenerate
`else
    assign clk    = CLK100MHZ;
    assign locked = 1'b1;
`endif
`else
    assign clk    = CLK100MHZ;
    assign locked = 1'b1;
`endif

    // reset: held while the button is down or the MMCM isn't locked, released synchronously
    logic [3:0] rst_sr;
    wire rst_in_n = CPU_RESETN && locked;
    always_ff @(posedge clk or negedge rst_in_n)
        if (!rst_in_n) rst_sr <= '0; else rst_sr <= {rst_sr[2:0], 1'b1};
    wire rst_n = rst_sr[3];

    logic [15:0] sw1, sw2;
    always_ff @(posedge clk) begin sw1 <= SW; sw2 <= sw1; end

    // ---------------- keyboard, buttons
    logic        kb_v, kb_err;
    logic [7:0]  kb_d;
    logic [26:0] kh, kp;
    sy_ps2 #(.TO (CLK_HZ / 3052)) u_ps2 (.clk, .rst_n, .ps2_clk (PS2_CLK), .ps2_dat (PS2_DATA),
                                         .byte_v (kb_v), .byte_d (kb_d), .err (kb_err));
    wt_keys u_keys (.clk, .rst_n, .byte_v (kb_v), .byte_d (kb_d), .err (kb_err), .held (kh), .press (kp));

    logic [4:0] b1, b2, bst, bst_q;
    logic [$clog2(DEB+1)-1:0] bcnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            b1 <= '0; b2 <= '0; bst <= '0; bst_q <= '0; bcnt <= '0;
        end else begin
            b1 <= {BTNC, BTNU, BTND, BTNL, BTNR};
            b2 <= b1;
            bst_q <= bst;
            if (b2 != bst) begin
                if (bcnt == $bits(bcnt)'(DEB)) begin bst <= b2; bcnt <= '0; end
                else bcnt <= bcnt + 1'b1;
            end else bcnt <= '0;
        end
    end
    wire [4:0] bp = bst & ~bst_q;

    // ---------------- controls, solver
    logic        hold, held, parab, reinit_req, reinit_ack, mw_en, mw_d, paused, busy, dw_en;
    logic [17:0] ju;
    logic [15:0] om;
    logic [2:0]  gain, br, preset;
    logic [AW-1:0] mw_addr, dw_addr, raddr;
    logic [7:0]  cx, cy;
    logic [5:0]  uidx;
    logic [3:0]  tidx;
    logic [16:0] dw_d, dd;
    logic        dm, vblank;
    logic [31:0] steps;
    wt_ctl #(.W (W), .H (H), .MOVE_T (MOVE_T)) u_ctl (.clk, .rst_n, .kh, .kp, .bp, .sw_parab (sw2[0]), .sw_pause (sw2[1]),
        .core_held (held), .reinit_ack, .hold, .ju, .om, .parab, .reinit_req, .gain, .mw_en, .mw_addr, .mw_d,
        .cx, .cy, .br, .uidx, .tidx, .paused, .preset, .busy);
    wt_core #(.W (W), .H (H)) u_core (.clk, .rst_n, .hold, .held, .ju, .om, .parab, .reinit_req, .reinit_ack, .gain,
        .mw_en, .mw_addr, .mw_d, .dw_en, .dw_addr, .dw_d, .steps);

    // ---------------- picture: display RAM (written by the solver), live mask copy, VGA
    wt_ram #(.WD (17), .DEPTH (N)) u_disp (.clk, .we (dw_en), .waddr (dw_addr), .wd (dw_d), .re (1'b1), .raddr, .rd (dd));
    wt_ram #(.WD (1), .DEPTH (N)) u_mview (.clk, .we (mw_en), .waddr (mw_addr), .wd (mw_d), .re (1'b1), .raddr, .rd (dm));
    wt_vga #(.CE_DIV (CLK_HZ / 25_000_000), .W (W), .H (H)) u_vga (.clk, .rst_n, .raddr, .dd, .dm, .cx, .cy, .br,
        .uidx, .tidx, .gain, .paused, .parab, .busy, .vblank,
        .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS));

    logic [6:0] seg;
    logic       dp;
    wt_seg u_seg (.clk, .rst_n, .left_bcd (U_BCD[uidx]), .right_bcd (TAU_BCD[tidx]), .seg, .dp, .an (AN));
    assign {CG, CF, CE, CD, CC, CB, CA} = seg;
    assign DP = dp;

    assign LED = {steps[14], 4'b0000, gain, 1'b0, !held, busy, parab, paused, br};
endmodule

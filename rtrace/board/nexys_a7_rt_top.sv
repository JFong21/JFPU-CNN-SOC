// Nexys A7-100T top for the real-time ray tracer: spheres, a mirror floor, sun shadows and
// reflections traced in hardware at 320 x 240, shown 2x on a VGA monitor; fly the camera
// with a USB keyboard (the board's USB host chip presents it as PS/2) or the buttons.
//
//   keys    W/S or Up/Down move, A/D sideways, Q/E or Left/Right turn, PgUp/PgDn look up/down,
//           R/F rise/sink, Home back to the start      buttons: BTNU/BTND move, BTNL/BTNR turn,
//           BTNC start position
//   SW[0]   reflections off   SW[1] shadows off   SW[2] stop the animation   SW[3] 3 bounces
//   LEDs    0 rendering, 1 shadows on, 2 reflections on, 15..5 keys held
//   7-seg   frames per second (left), last frame's render time in ms (right)
//   clock   CLK_HZ: 100 MHz straight from the board oscillator; any other value (e.g. 75 MHz
//           if 100 MHz doesn't close timing) comes from an MMCM (100 MHz x 9 / divider). VGA
//           pixels every CLK_HZ / 25 MHz clocks. In simulation (no SYNTHESIS macro) the MMCM is
//           left out and the testbench clock is used as is.
//
// Frame loop: setup (camera from the keys, animation, camera vectors) -> render into the back
// picture -> wait for vertical blanking -> swap pictures -> setup ... (at most 60 frames/s,
// 30 when a frame takes between one and two vsync periods).
module nexys_a7_rt_top #(
    parameter int CLK_HZ = 100_000_000,
    parameter int DEB    = CLK_HZ / 100,        // button debounce, clocks (10 ms)
    parameter int W      = 320,
    parameter int H      = 240,
    parameter int PIXH   = rt_pkg::PIXH_320       // rt_model.pixh(W)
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
    import rt_pkg::*;
    logic clk, locked;
`ifdef SYNTHESIS
`ifndef RT_NO_MMCM          // (scripts/est.sh: the open-source estimate has no MMCM model)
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

    // ---------------- keyboard + buttons -> held actions
    logic       kb_v, kb_err;
    logic [7:0] kb_d;
    logic [10:0] kact;
    sy_ps2 #(.TO (CLK_HZ / 3052)) u_ps2 (.clk, .rst_n, .ps2_clk (PS2_CLK), .ps2_dat (PS2_DATA),
                                         .byte_v (kb_v), .byte_d (kb_d), .err (kb_err));
    rt_keys u_keys (.clk, .rst_n, .byte_v (kb_v), .byte_d (kb_d), .err (kb_err), .act (kact));

    logic [4:0] b1, b2, bst;
    logic [$clog2(DEB+1)-1:0] bcnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            b1 <= '0; b2 <= '0; bst <= '0; bcnt <= '0;
        end else begin
            b1 <= {BTNC, BTNU, BTND, BTNL, BTNR};
            b2 <= b1;
            if (b2 != bst) begin
                if (bcnt == $bits(bcnt)'(DEB)) begin bst <= b2; bcnt <= '0; end
                else bcnt <= bcnt + 1'b1;
            end else bcnt <= '0;
        end
    end
    // action bits: fwd back left right yl yr pu pd up down home. Home is kept from its press
    // until a frame setup has taken it, so even a tap shorter than a frame counts.
    wire [10:0] held = kact | {bst[4], 4'b0000, bst[0], bst[1], 2'b00, bst[2], bst[3]};
    logic       home_q;
    wire [10:0] keys = {held[10] | home_q, held[9:0]};

    // ---------------- scene, ray tracer, framebuffer, VGA
    frame_t      fr;
    sph_t        sph [N_SPH];
    logic        setup, setup_busy, start, busy, ready, fb_we, vblank;
    logic [16:0] fb_addr, raddr;
    logic [11:0] fb_d, rd;
    logic [31:0] passes, frame_clk;
    logic [3:0]  nv;
    logic [9:0]  phase, yaw;
    logic signed [9:0] pitch;
    logic        front;

    rt_scene #(.PIXH (PIXH)) u_scene (.clk, .rst_n, .setup, .setup_busy, .keys, .nv, .phase, .anim (1'b1),
        .maxb (sw2[0] ? 2'd0 : sw2[3] ? 2'd3 : 2'd2), .shad (!sw2[1]),
        .cfg_we (1'b0), .cfg_addr (8'd0), .cfg_d (32'd0), .fr, .sph, .yaw, .pitch);
    rt_core #(.W (W), .H (H)) u_core (.clk, .rst_n, .fr, .sph, .start, .busy, .ready, .fb_we, .fb_addr, .fb_d,
        .passes, .frame_clk);
    rt_fb #(.NPIX (W * H)) u_fb (.clk, .we (fb_we), .wbuf (!front), .waddr (fb_addr), .wd (fb_d),
        .rbuf (front), .raddr, .rd);
    rt_vga #(.CE_DIV (CLK_HZ / 25_000_000), .W (W), .H (H)) u_vga (.clk, .rst_n, .raddr, .rd, .vblank,
        .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS));

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)       home_q <= 1'b0;
        else if (setup)   home_q <= 1'b0;                // rt_scene samples keys on this clock
        else if (held[10]) home_q <= 1'b1;

    // ---------------- frame loop
    typedef enum logic [2:0] { F_INIT, F_SETUP, F_SWAIT, F_RENDER, F_RWAIT, F_VB } fs_t;
    fs_t fs;
    logic swapped;                                      // a swap happened (for the fps count)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fs <= F_INIT; setup <= 1'b0; start <= 1'b0; front <= 1'b0; nv <= '0; phase <= '0;
            swapped <= 1'b0;
        end else begin
            setup <= 1'b0; start <= 1'b0; swapped <= 1'b0;
            if (vblank) begin
                if (nv != 4'd15) nv <= nv + 4'd1;
                if (!sw2[2]) phase <= phase + 10'd1;
            end
            case (fs)
                F_INIT:   if (ready) fs <= F_SETUP;
                F_SETUP:  begin setup <= 1'b1; fs <= F_SWAIT; end
                F_SWAIT:  begin
                              if (setup) nv <= vblank ? 4'd1 : 4'd0;   // rt_scene took nv: count anew
                              else if (!setup_busy) fs <= F_RENDER;
                          end
                F_RENDER: begin start <= 1'b1; fs <= F_RWAIT; end
                F_RWAIT:  if (!start && !busy) fs <= F_VB;
                F_VB:     if (vblank) begin front <= !front; swapped <= 1'b1; fs <= F_SETUP; end
                default:  fs <= F_INIT;
            endcase
        end
    end

    // ---------------- frames per second and render time, counted in BCD
    function automatic logic [15:0] bcd_inc(input logic [15:0] v);
        logic [15:0] r;
        logic        c;
        r = v; c = 1'b1;
        for (int i = 0; i < 4; i++)
            if (c) begin
                if (r[4*i +: 4] == 4'd9) r[4*i +: 4] = 4'd0;
                else begin r[4*i +: 4] = r[4*i +: 4] + 4'd1; c = 1'b0; end
            end
        return r;
    endfunction
    localparam int TICK = CLK_HZ / 10_000;              // clocks per 0.1 ms
    logic [$clog2(CLK_HZ)-1:0] sec;
    logic [$clog2(TICK)-1:0]   tick;
    logic [15:0] fcnt, fps_bcd, mcnt, ms_bcd;
    logic        busy_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sec <= '0; tick <= '0; fcnt <= '0; fps_bcd <= '0; mcnt <= '0; ms_bcd <= '0; busy_q <= 1'b0;
        end else begin
            busy_q <= busy;
            if (sec == $bits(sec)'(CLK_HZ - 1)) begin
                sec <= '0; fps_bcd <= fcnt; fcnt <= swapped ? 16'd1 : 16'd0;
            end else begin
                sec <= sec + 1'b1;
                if (swapped) fcnt <= bcd_inc(fcnt);
            end
            if (busy) begin
                if (tick == $bits(tick)'(TICK - 1)) begin tick <= '0; mcnt <= bcd_inc(mcnt); end
                else tick <= tick + 1'b1;
            end
            if (busy && !busy_q) begin tick <= '0; mcnt <= '0; end
            if (!busy && busy_q) ms_bcd <= mcnt;
        end
    end

    logic [6:0] seg;
    logic       dp;
    rt_seg u_seg (.clk, .rst_n, .fps_bcd (fps_bcd[7:0]), .ms_bcd, .seg, .dp, .an (AN));
    assign {CG, CF, CE, CD, CC, CB, CA} = seg;
    assign DP = dp;

    assign LED = {keys, 2'b00, sw2[0] ? 1'b0 : 1'b1, !sw2[1], busy};
endmodule

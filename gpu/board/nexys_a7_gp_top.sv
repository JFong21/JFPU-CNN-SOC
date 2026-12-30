// Nexys A7-100T top for the programmable GPU: shader programs (compiled on the PC by
// gpu/model/gpc.py, sent over the USB-UART by gpu/host/gp_load.py) run once per pixel on a
// 16-lane SIMT core and draw 320 x 240 pictures, shown 2x on a VGA monitor. Out of
// configuration it runs the built-in demo (gpu/shaders/demo.gsl).
//
//   SW[2:0]  demo effect (the demo program reads the switches; your programs can too: `sw`)
//   SW[15]   pause: the frame number stops, so the animation freezes
//   BTNU/BTND/BTNL/BTNR   `btn` bits 0..3 for programs     BTNC   start again from frame 0
//   LEDs     bar graph: average number of threads active per instruction in the last frame
//            (16 = no divergence)
//   7-seg    frames per second (left), last frame's drawing time in ms (right)
//   UART     1 Mbaud 8N1, commands in gpu/rtl/gp_load.sv
//   clock    CLK_HZ: 100 MHz straight from the board oscillator; another value (75 or 50 MHz)
//            comes from an MMCM (100 MHz x 9 / divider). Simulation (no SYNTHESIS) uses the
//            testbench clock as is.
module nexys_a7_gp_top #(
    parameter int    CLK_HZ    = 100_000_000,
    parameter int    DEB       = CLK_HZ / 100,        // button debounce, clocks (10 ms)
    parameter int    W         = 320,
    parameter int    H         = 240,
    parameter string IMEM_INIT = "",
    parameter string CMEM_INIT = ""
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    input  logic        BTNC, BTNU, BTND, BTNL, BTNR,
    output logic [15:0] LED,
    input  logic        UART_TXD_IN,
    output logic        UART_RXD_OUT,
    output logic        CA, CB, CC, CD, CE, CF, CG, DP,
    output logic [7:0]  AN,
    output logic [3:0]  VGA_R,
    output logic [3:0]  VGA_G,
    output logic [3:0]  VGA_B,
    output logic        VGA_HS,
    output logic        VGA_VS
);
    logic clk, locked;
`ifdef SYNTHESIS
`ifndef GP_NO_MMCM          // (scripts/est.sh: the open-source estimate has no MMCM model)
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

    logic [3:0] rst_sr;
    wire rst_in_n = CPU_RESETN && locked;
    always_ff @(posedge clk or negedge rst_in_n)
        if (!rst_in_n) rst_sr <= '0; else rst_sr <= {rst_sr[2:0], 1'b1};
    wire rst_n = rst_sr[3];

    logic [15:0] sw1, sw2;
    logic        rx1, rx2;
    always_ff @(posedge clk) begin sw1 <= SW; sw2 <= sw1; end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin rx1 <= 1'b1; rx2 <= 1'b1; end else begin rx1 <= UART_TXD_IN; rx2 <= rx1; end

    // buttons: synchronized and debounced; BTNC's press restarts
    logic [4:0] b1, b2, bst, bst_q;
    logic [$clog2(DEB+1)-1:0] bcnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            b1 <= '0; b2 <= '0; bst <= '0; bst_q <= '0; bcnt <= '0;
        end else begin
            b1 <= {BTNC, BTNR, BTNL, BTND, BTNU};
            b2 <= b1;
            bst_q <= bst;
            if (b2 != bst) begin
                if (bcnt == $bits(bcnt)'(DEB)) begin bst <= b2; bcnt <= '0; end
                else bcnt <= bcnt + 1'b1;
            end else bcnt <= '0;
        end
    end

    logic        busy, swapped;
    logic [1:0]  err;
    logic [4:0]  lanes_avg;
    logic [31:0] st_cycles;
    gp_gpu #(.CLK_HZ (CLK_HZ), .W (W), .H (H), .IMEM_INIT (IMEM_INIT), .CMEM_INIT (CMEM_INIT)) u_gpu (
        .clk, .rst_n, .sw (sw2), .btn (bst[3:0]), .pause (sw2[15]), .restart (bst[4] && !bst_q[4]),
        .uart_rx (rx2), .uart_tx (UART_RXD_OUT),
        .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS),
        .busy, .swapped, .err, .lanes_avg, .st_cycles);

    // ---------------- frames per second and drawing time, counted in BCD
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

    // bar graph; with an error bit set the two top LEDs show it instead
    logic [15:0] bar;
    always_comb begin
        bar = '0;
        for (int i = 0; i < 16; i++) if (5'(i) < lanes_avg) bar[i] = 1'b1;
    end
    assign LED = (err != 2'b00) ? {err, bar[13:0]} : bar;
endmodule

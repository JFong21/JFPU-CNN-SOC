// Nexys A7-100T top for the self-teaching game player (rl/): a paddle game and a Q-learning neural
// network that learns to play it, trained on the chip with no CPU (rl/rtl/rl_sys.sv).
//
//   VGA        the game (played by the network, or by you), the network's Q value for each move,
//              the learning curve, the numbers
//   keyboard   (USB, through the board's PS/2 emulation) arrows: play yourself, H: hand back,
//              R: learn again from a new seed, T: from the same seed, 0..5: training speed,
//              Space: pause training, V: show the training game
//   UART       a line per curve point, 1 Mbaud: "P seed decisions exam% training%" in hex
//   7-segment  the last exam's hit rate (decimal) | the seed (hex)
//   LED0       learning   LED1  you have the paddle   LED15..8  the last exam's hit rate (binary)
//   CPU_RESET  everything back to power-up (learning starts again from seed 1)
// One clock, 50 MHz from an MMCM (100 MHz x 9 / 18). The open-source estimate put the worst paths
// at ~14 ns (the adder tree into the error, the game's step, the screen), so 100 MHz was not tried.
// In simulation (no SYNTHESIS macro) and in scripts/est.sh (RL_NO_MMCM) the MMCM is left out and
// the clock pin is used as is.
module nexys_a7_rl_top #(
    parameter int CLK_HZ     = 50_000_000,
    parameter int SEC_CYCLES = CLK_HZ,
    parameter int SEG_REF    = 16,
    parameter int BAUD_DIV   = CLK_HZ / 1_000_000
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    output logic [15:0] LED,
    input  logic        PS2_CLK,
    input  logic        PS2_DATA,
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
`ifndef RL_NO_MMCM
    logic clk_fb, clk_u;
    MMCME2_BASE #(.CLKIN1_PERIOD (10.0), .CLKFBOUT_MULT_F (9.0), .DIVCLK_DIVIDE (1),
                  .CLKOUT0_DIVIDE_F (100.0 * 9.0 / (CLK_HZ / 1.0e6))) u_mmcm (
        .CLKIN1 (CLK100MHZ), .CLKFBIN (clk_fb), .CLKFBOUT (clk_fb), .CLKOUT0 (clk_u),
        .CLKOUT0B (), .CLKOUT1 (), .CLKOUT1B (), .CLKOUT2 (), .CLKOUT2B (), .CLKOUT3 (), .CLKOUT3B (),
        .CLKOUT4 (), .CLKOUT5 (), .CLKOUT6 (), .CLKFBOUTB (), .LOCKED (locked), .PWRDWN (1'b0),
        .RST (1'b0));
    BUFG u_bufg (.I (clk_u), .O (clk));
`else
    assign clk = CLK100MHZ; assign locked = 1'b1;
`endif
`else
    assign clk = CLK100MHZ; assign locked = 1'b1;
`endif
    wire rst_in_n = CPU_RESETN && locked;
    logic [3:0] rst_sr;
    always_ff @(posedge clk or negedge rst_in_n)
        if (!rst_in_n) rst_sr <= '0; else rst_sr <= {rst_sr[2:0], 1'b1};
    wire rst_n = rst_sr[3];

    logic       kb_v, kb_err;
    logic [7:0] kb_d;
    logic       k_left, k_right, k_hand, k_new, k_same, k_pause, k_view, k_speed;
    logic [2:0] k_speed_v;
    sy_ps2 u_ps2 (.clk, .rst_n, .ps2_clk (PS2_CLK), .ps2_dat (PS2_DATA), .byte_v (kb_v), .byte_d (kb_d), .err (kb_err));
    rl_keys u_keys (.clk, .rst_n, .byte_v (kb_v), .byte_d (kb_d), .err (kb_err), .left (k_left), .right (k_right),
                    .k_hand, .k_new, .k_same, .k_pause, .k_view, .k_speed, .speed (k_speed_v));

    logic [15:0] seed;
    logic [6:0]  exam;
    logic        human, learning, frame;
    rl_sys #(.SEC_CYCLES (SEC_CYCLES), .BAUD_DIV (BAUD_DIV), .CE_DIV (CLK_HZ / 25_000_000)) u_sys (
        .clk, .rst_n, .k_left, .k_right, .k_hand, .k_new, .k_same, .k_pause, .k_view, .k_speed, .k_speed_v,
        .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS), .txd (UART_RXD_OUT),
        .seed, .exam, .human, .learning, .frame);

    // 7-segment: exam % (3 decimal digits, leading zeros blank) | seed (4 hex digits)
    logic [3:0] e_h, e_t, e_o;
    always_comb begin
        automatic logic [7:0] r = (exam >= 7'd100) ? 8'(exam) - 8'd100 : 8'(exam);
        automatic logic [7:0] tt = 8'((16'(r) * 16'd205) >> 11);
        e_h = (exam >= 7'd100) ? 4'd1 : 4'd0;
        e_t = tt[3:0];
        e_o = 4'(r - tt * 8'd10);
    end
    logic [6:0] seg;
    rl_seg #(.REF (SEG_REF)) u_seg (.clk, .rst_n, .d ({4'd0, e_h, e_t, e_o, seed}),
                                    .blank ({1'b1, e_h == 4'd0, e_h == 4'd0 && e_t == 4'd0, 5'b0}), .seg, .an (AN));
    assign {CG, CF, CE, CD, CC, CB, CA} = seg;
    assign DP = 1'b1;
    assign LED = {1'b0, exam, 6'd0, human, learning};
endmodule

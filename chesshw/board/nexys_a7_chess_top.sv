// Nexys A7-100T top for the chess computer: play the engine on a VGA monitor with a USB
// keyboard (the board's USB host chip presents it as PS/2), or let a PC use the engine over
// the USB-UART (host/ch_uci.py speaks UCI to chess programs).
//
//   keys    arrows + Enter (or BTNU/BTND/BTNL/BTNR + BTNC), Esc, Backspace (take back),
//           Q R B N (promotion), F1 new game, F2 swap sides, F3 engine moves now, F4 flip
//   SW[2:0] engine think time 0.25 s x 2^SW    SW[15] the engine plays both sides
//   LEDs    0 thinking, 1 PC link mode, 2 you play black, 3 check, 4 game over, 5 UART activity,
//           15..8 number of legal moves
//   7-seg   depth of the last search, kilo-nodes per second
//   UART    1 Mbaud 8N1 (BAUD_DIV clocks per bit), protocol in rtl/ch_link.sv
//   clock   everything runs on 75 MHz from an MMCM (100 MHz x 9 / 12): Vivado missed 100 MHz
//           by 4.2 ns at 245cb31; VGA pixels are every 3rd clock (25 MHz). In simulation
//           (no SYNTHESIS macro) the MMCM is left out and the testbench clock is used as is.
module nexys_a7_chess_top #(
    parameter int CLK_HZ   = 75_000_000,
    parameter int BAUD_DIV = CLK_HZ / 1_000_000,
    parameter int DEB      = CLK_HZ / 100,          // button debounce, clocks (10 ms)
    parameter int THINK_Q  = CLK_HZ / 4             // think time at SW[2:0] = 0, clocks
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    input  logic        BTNC, BTNU, BTND, BTNL, BTNR,
    output logic [15:0] LED,
    input  logic        PS2_CLK,
    input  logic        PS2_DATA,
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
    import ch_pkg::*;
    logic clk, locked;
`ifdef SYNTHESIS
`ifndef CH_NO_MMCM          // (scripts/est.sh: the open-source estimate has no MMCM model)
    logic clk_fb, clk_u;
    MMCME2_BASE #(.CLKIN1_PERIOD (10.0), .CLKFBOUT_MULT_F (9.0), .DIVCLK_DIVIDE (1),
                  .CLKOUT0_DIVIDE_F (100.0 * 9.0 / (CLK_HZ / 1.0e6))) u_mmcm (
        .CLKIN1 (CLK100MHZ), .CLKFBIN (clk_fb), .CLKFBOUT (clk_fb), .CLKOUT0 (clk_u),
        .LOCKED (locked), .RST (1'b0), .PWRDWN (1'b0),
        .CLKFBOUTB (), .CLKOUT0B (), .CLKOUT1 (), .CLKOUT1B (), .CLKOUT2 (), .CLKOUT2B (),
        .CLKOUT3 (), .CLKOUT3B (), .CLKOUT4 (), .CLKOUT5 (), .CLKOUT6 ());
    BUFG u_bufg (.I (clk_u), .O (clk));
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

    // ---------------- keyboard + buttons
    logic       kb_v, kb_err, kk_v;
    logic [7:0] kb_d;
    logic [3:0] kk;
    sy_ps2 u_ps2 (.clk, .rst_n, .ps2_clk (PS2_CLK), .ps2_dat (PS2_DATA), .byte_v (kb_v), .byte_d (kb_d), .err (kb_err));
    ch_keys u_keys (.clk, .rst_n, .byte_v (kb_v), .byte_d (kb_d), .err (kb_err), .key_v (kk_v), .key (kk));

    // buttons: synchronize, debounce (stable for DEB clocks), a press = a key
    logic [4:0] b1, b2, bst, bprev;
    logic [$clog2(DEB+1)-1:0] bcnt;
    logic       bk_v;
    logic [3:0] bk;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            b1 <= '0; b2 <= '0; bst <= '0; bprev <= '0; bcnt <= '0; bk_v <= 1'b0; bk <= '0;
        end else begin
            b1 <= {BTNC, BTNU, BTND, BTNL, BTNR};
            b2 <= b1;
            if (b2 != bst) begin
                if (bcnt == $bits(bcnt)'(DEB)) begin bst <= b2; bcnt <= '0; end
                else bcnt <= bcnt + 1'b1;
            end else bcnt <= '0;
            bprev <= bst;
            bk_v  <= 1'b0;
            if (bst[4] && !bprev[4]) begin bk_v <= 1'b1; bk <= 4'd5; end   // centre: Enter
            if (bst[3] && !bprev[3]) begin bk_v <= 1'b1; bk <= 4'd1; end   // up
            if (bst[2] && !bprev[2]) begin bk_v <= 1'b1; bk <= 4'd2; end   // down
            if (bst[1] && !bprev[1]) begin bk_v <= 1'b1; bk <= 4'd3; end   // left
            if (bst[0] && !bprev[0]) begin bk_v <= 1'b1; bk <= 4'd4; end   // right
        end
    end
    wire       key_v = kk_v || bk_v;
    wire [3:0] key   = kk_v ? kk : bk;

    // ---------------- link
    logic        lk_pos_v, lk_hist_v, lk_go, lk_perft, lk_stop, lk_busy, lk_info_v, lk_done, lk_act;
    pos_t        lk_pos;
    logic [5:0]  lk_depth;
    logic [31:0] lk_nodes;
    logic [39:0] lk_cycles;
    move_t       res_move, last;
    logic        res_mv_v, eng_busy, sel_v, last_v, flip, human, link_mode, chk, over;
    logic [1:0]  drawr;
    logic signed [15:0] res_score;
    logic [5:0]  res_depth, cursor, sel;
    logic [31:0] nodes;
    logic [39:0] cycles, pcount;
    logic [63:0] tgt;
    logic [7:0]  nlegal;
    logic        thinking, perft_m, sr_mv_v;
    move_t       sr_move;
    logic signed [15:0] sr_score;
    logic [5:0]  sr_depth;
    logic [31:0] sr_nodes;
    logic [39:0] sr_cycles;
    pos_t        root;

    ch_link #(.DIV (BAUD_DIV)) u_link (
        .clk, .rst_n, .rxd (UART_TXD_IN), .txd (UART_RXD_OUT), .pos_v (lk_pos_v), .hist_v (lk_hist_v), .pos (lk_pos),
        .go (lk_go), .perft (lk_perft), .depth (lk_depth), .nodes_lim (lk_nodes), .cyc_lim (lk_cycles),
        .stop (lk_stop), .info_v (lk_info_v), .done (lk_done), .perft_m, .res_move,
        .res_mv_v, .res_score, .res_depth, .nodes, .cycles, .pcount, .active (lk_act));

    ch_game #(.CLK_HZ (CLK_HZ), .THINK_Q (THINK_Q)) u_game (
        .clk, .rst_n, .key_v, .key, .level (sw2[2:0]), .demo (sw2[15]), .lk_pos_v, .lk_hist_v, .lk_pos, .lk_go,
        .lk_perft, .lk_depth, .lk_nodes, .lk_cycles, .lk_stop, .lk_busy, .lk_info_v, .lk_done,
        .res_move, .res_mv_v, .res_score, .res_depth, .nodes, .cycles, .pcount, .eng_busy, .root,
        .cursor, .sel_v, .sel, .tgt, .last_v, .last, .flip, .human, .link_mode, .chk, .over, .drawr, .nlegal, .thinking, .perft_m, .idle (),
        .sr_move, .sr_mv_v, .sr_score, .sr_depth, .sr_nodes, .sr_cycles);

    // ---------------- display
    logic [19:0] knps_bcd;
    logic [7:0]  depth_bcd;
    ch_vga #(.CE_DIV (CLK_HZ / 25_000_000), .CLK_HZ (CLK_HZ)) u_vga (
        .clk, .rst_n, .root, .cursor, .sel_v, .sel, .tgt, .last_v, .last, .flip, .human, .link_mode,
        .demo (sw2[15]), .chk, .over, .drawr, .thinking,
        .depth (sr_depth), .score (sr_score), .nodes (sr_nodes), .cycles (sr_cycles), .level (sw2[2:0]),
        .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS),
        .knps_bcd, .depth_bcd);

    logic [6:0] seg;
    ch_seg u_seg (.clk, .rst_n, .depth_bcd, .knps_bcd, .seg, .an (AN));
    assign {CG, CF, CE, CD, CC, CB, CA} = seg;
    assign DP = 1'b1;

    assign LED = {nlegal, 2'b00, lk_act, over, chk, human, link_mode, eng_busy};
endmodule

// Nexys A7-100T top for the SAT solver: a CDCL solver in RTL (sat_core), no CPU.
//
//   PC      USB-UART 1 Mbaud 8N1: load any CNF, solve, get the answer, the model and a DRAT proof
//           (protocol in rtl/sat_link.sv; host/sat_host.py is the PC side)
//   Sudoku  type a grid on a USB keyboard (the board's USB host chip presents it as PS/2) or pick
//           a built-in one, the board encodes it as CNF itself (sat_sudoku) and solves it; the
//           VGA monitor shows the grid, the solver's digits and its counters
//   keys    arrows, 1-9, 0/Space/Backspace/Delete clear, Enter solve, Esc stop, Tab next built-in
//           grid, F1 clear the grid
//   buttons BTNC solve, BTNU stop, BTNL load built-in grid SW[2:0], BTND next built-in grid,
//           BTNR clear the grid
//   SW[15:12] slow motion: 0 full speed, k > 0 one search clock in 2^(k+5) (watch it think;
//           loading always runs at full speed)
//   LEDs    0 solving, 1 SAT, 2 UNSAT, 3 unknown/stopped, 4 other result, 5 proof bytes going out,
//           6 UART activity
//   7-seg   conflicts of the current / last solve (decimal)
//   clock   CLK_HZ: 100 MHz uses the board clock; any other value is made by an MMCM from it
//           (100 x 9 / CLKOUT0_DIVIDE). In simulation (no SYNTHESIS macro), or with SAT_NO_MMCM
//           (the open-source estimate), the board clock is used as is.
module nexys_a7_sat_top #(
    parameter int CLK_HZ   = 100_000_000,
    parameter int BAUD_DIV = CLK_HZ / 1_000_000,
    parameter int DEB      = CLK_HZ / 100,           // button debounce, clocks (10 ms)
    parameter int PIXDIV   = CLK_HZ / 25_000_000,    // VGA pixel every PIXDIV clocks
    parameter int NV = 4095, parameter int CW = 14, parameter int AW = 15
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
`include "sat_puzzles.svh"
    localparam int VW = $clog2(NV + 1);
    localparam int LW = VW + 1;

    logic clk, locked;
`ifdef SYNTHESIS
`ifndef SAT_NO_MMCM
    if (CLK_HZ != 100_000_000) begin : g_mmcm
        logic clk_fb, clk_u;
        MMCME2_BASE #(.CLKIN1_PERIOD (10.0), .CLKFBOUT_MULT_F (9.0), .DIVCLK_DIVIDE (1),
                      .CLKOUT0_DIVIDE_F (100.0 * 9.0 / (CLK_HZ / 1.0e6))) u_mmcm (
            .CLKIN1 (CLK100MHZ), .CLKFBIN (clk_fb), .CLKFBOUT (clk_fb), .CLKOUT0 (clk_u),
            .LOCKED (locked), .RST (1'b0), .PWRDWN (1'b0),
            .CLKFBOUTB (), .CLKOUT0B (), .CLKOUT1 (), .CLKOUT1B (), .CLKOUT2 (), .CLKOUT2B (),
            .CLKOUT3 (), .CLKOUT3B (), .CLKOUT4 (), .CLKOUT5 (), .CLKOUT6 ());
        BUFG u_bufg (.I (clk_u), .O (clk));
    end else begin : g_direct
        assign clk = CLK100MHZ; assign locked = 1'b1;
    end
`else
    assign clk = CLK100MHZ; assign locked = 1'b1;
`endif
`else
    assign clk = CLK100MHZ; assign locked = 1'b1;
`endif

    logic [3:0] rst_sr;
    wire rst_in_n = CPU_RESETN && locked;
    always_ff @(posedge clk or negedge rst_in_n)
        if (!rst_in_n) rst_sr <= '0; else rst_sr <= {rst_sr[2:0], 1'b1};
    wire rst_n = rst_sr[3];

    logic [15:0] sw1, sw2;
    always_ff @(posedge clk) begin sw1 <= SW; sw2 <= sw1; end

    // ---------------------------------------------------------------- keyboard + buttons
    logic       kb_v, kb_err, kk_v;
    logic [7:0] kb_d;
    logic [4:0] kk;
    sy_ps2 u_ps2 (.clk, .rst_n, .ps2_clk (PS2_CLK), .ps2_dat (PS2_DATA), .byte_v (kb_v), .byte_d (kb_d), .err (kb_err));
    sat_keys u_keys (.clk, .rst_n, .byte_v (kb_v), .byte_d (kb_d), .err (kb_err), .key_v (kk_v), .key (kk));

    logic [4:0] b1, b2, bst, bprev;
    logic [$clog2(DEB+1)-1:0] bcnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin b1 <= '0; b2 <= '0; bst <= '0; bprev <= '0; bcnt <= '0; end
        else begin
            b1 <= {BTNC, BTNU, BTND, BTNL, BTNR}; b2 <= b1; bprev <= bst;
            if (b2 == bst) bcnt <= '0;
            else if (bcnt == ($clog2(DEB+1))'(DEB)) begin bst <= b2; bcnt <= '0; end
            else bcnt <= bcnt + 1'b1;
        end
    end
    wire [4:0] bpress = bst & ~bprev;                    // {C, U, D, L, R}

    // ---------------------------------------------------------------- UART + link
    logic       rx_v, tx_v, tx_busy;
    logic [7:0] rx_d, tx_d;
    ch_uart #(.DIV (BAUD_DIV)) u_uart (.clk, .rst_n, .rxd (UART_TXD_IN), .rx_v, .rx_d, .tx_v, .tx_d,
                                       .tx_busy, .txd (UART_RXD_OUT));

    logic          l_ld_start, l_ld_bad, l_tk_v, l_tk_end, l_go, l_proof, stop, l_sy_go, sudoku_view;
    logic [VW-1:0] l_ld_nv, mr_var;
    logic [15:0]   l_tk_lit;
    logic [31:0]   l_limit;
    logic [19:0]   l_maxl;
    logic          gw_v;
    logic [6:0]    gw_i;
    logic [3:0]    gw_d;

    // solver signals
    logic          ce, searching, ld_start, tk_v, tk_end, tk_rdy, go, go_proof, busy, done;
    logic [VW-1:0] ld_nv, st_nv, vm_var;
    logic [15:0]   tk_lit;
    logic [31:0]   go_limit;
    logic [19:0]   go_maxl;
    logic [2:0]    result;
    logic [31:0]   st_conf, st_dec, st_prop, st_rest, st_red;
    logic [39:0]   st_cyc;
    logic [1:0]    mr_val, vm_val;
    logic          vm_we, pt_v, pt_rdy, pb_v, pb_rdy;
    logic [LW+1:0] pt_tok;
    logic [7:0]    pb_d;

    // board-side solve requests: Enter / BTNC
    wire key_solve = (kk_v && kk == 5'd14) || bpress[4];
    wire key_stop  = (kk_v && kk == 5'd15) || bpress[3];
    logic sy_busy, sy_fin, sy_ld_start, sy_tk_v, sy_tk_end;
    logic [15:0] sy_tk_lit;
    logic [6:0]  sy_gr_i;
    logic        sy_req, local_go;
    // the board's own solve is ignored while solving, encoding, or while
    // the PC is in the middle of a command (it would take the solver from under an upload)
    logic        l_act, pflush;
    assign sy_req = l_sy_go || (key_solve && !busy && !sy_busy && !l_act);
    assign local_go = key_solve && !busy && !sy_busy && !l_act && !l_sy_go;

    sat_link #(.VW (VW)) u_link (
        .clk, .rst_n, .rx_v, .rx_d, .tx_v, .tx_d, .tx_busy,
        .ld_start (l_ld_start), .ld_nv (l_ld_nv), .ld_bad (l_ld_bad), .tk_v (l_tk_v), .tk_end (l_tk_end),
        .tk_lit (l_tk_lit), .tk_rdy (tk_rdy && !sy_busy), .go (l_go), .go_limit (l_limit), .go_maxl (l_maxl),
        .go_proof (l_proof), .stop, .busy (busy || sy_busy), .done, .result, .st_conf, .st_dec, .st_prop,
        .st_rest, .st_red, .st_cyc, .st_nv, .mr_var, .mr_val, .pb_v, .pb_d, .pb_rdy,
        .proof_idle (!pt_v && !u_drat.hi), .flush (pflush), .sy_busy, .act (l_act),
        .gw_v, .gw_i, .gw_d, .sy_go (l_sy_go), .sudoku_view, .sy_go_local (local_go), .stop_local (key_stop));

    // ---------------------------------------------------------------- the grid
    logic [323:0] grid;                                // cell i: bits 4i+3..4i
    logic [6:0] cursor;
    logic [2:0] pz;
    logic       show_sol;
    logic [3:0] gv_d;
    logic [6:0] gv_i;
    logic       sy_proof;
    logic [31:0] sy_limit;
    assign gv_d = grid[4 * gv_i +: 4];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            grid <= sat_puzzle(3'd0);
            cursor <= '0; pz <= '0; show_sol <= 0; sy_proof <= 0; sy_limit <= '0;
        end else begin
            if (gw_v) begin grid[4 * gw_i +: 4] <= gw_d; show_sol <= 0; end
            if (kk_v) begin
                if (kk <= 5'd9) begin grid[4 * cursor +: 4] <= kk[3:0]; show_sol <= 0; end
                else unique case (kk)
                    5'd10: if (cursor >= 7'd9) cursor <= cursor - 7'd9;
                    5'd11: if (cursor < 7'd72) cursor <= cursor + 7'd9;
                    5'd12: if (cursor != '0) cursor <= cursor - 1'b1;
                    5'd13: if (cursor != 7'd80) cursor <= cursor + 1'b1;
                    5'd16: begin
                        grid <= sat_puzzle(pz + 1'b1);
                        pz <= pz + 1'b1; show_sol <= 0;
                    end
                    5'd17: begin grid <= '0; show_sol <= 0; end
                    default: ;
                endcase
            end
            if (bpress[1]) begin                       // BTNL: built-in grid SW[2:0]
                grid <= sat_puzzle(sw2[2:0]);
                pz <= sw2[2:0]; show_sol <= 0;
            end
            if (bpress[2]) begin                       // BTND: next built-in grid
                grid <= sat_puzzle(pz + 1'b1);
                pz <= pz + 1'b1; show_sol <= 0;
            end
            if (bpress[0]) begin grid <= '0; show_sol <= 0; end
            if (sy_req) begin
                show_sol <= 1;
                sy_proof <= l_sy_go ? l_proof : 1'b0;
                sy_limit <= l_sy_go ? l_limit : 32'd0;
            end
        end
    end

    sat_sudoku u_sy (.clk, .rst_n, .start (sy_req), .gr_i (sy_gr_i), .gr_d (grid[4 * sy_gr_i +: 4]),
                     .ld_start (sy_ld_start), .tk_v (sy_tk_v), .tk_end (sy_tk_end), .tk_lit (sy_tk_lit),
                     .tk_rdy (tk_rdy), .busy (sy_busy), .fin (sy_fin));

    // ---------------------------------------------------------------- solver
    assign ld_start = sy_busy ? sy_ld_start : l_ld_start;
    // a load while solving abandons that solve: its proof tokens and bytes are dropped
    assign pflush = ld_start && busy;
    assign ld_nv    = sy_busy ? VW'(729) : l_ld_nv;
    assign tk_v     = sy_busy ? sy_tk_v : l_tk_v;
    assign tk_end   = sy_busy ? sy_tk_end : l_tk_end;
    assign tk_lit   = sy_busy ? sy_tk_lit : l_tk_lit;
    assign go       = sy_fin || l_go;
    assign go_limit = sy_fin ? sy_limit : l_limit;
    assign go_maxl  = sy_fin ? 20'd2000 : l_maxl;
    assign go_proof = sy_fin ? sy_proof : l_proof;

    // slow motion
    // (the speed decode is registered: ce reaches every flop and memory of the core, so only
    //  the OR with !searching stays in front of that fanout)
    logic [20:0] slow;
    logic        tick;
    wire  [3:0]  spd = sw2[15:12];
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin slow <= '0; tick <= 1; end
        else begin
            slow <= slow + 1'b1;
            tick <= (spd == '0) || ((slow + 1'b1) & ((21'd1 << (spd + 5)) - 1'b1)) == '0;
        end
    assign ce = tick || !searching;

    sat_core #(.NV (NV), .CW (CW), .AW (AW)) u_core (
        .clk, .rst_n, .ce, .ld_start, .ld_nv, .ld_bad (!sy_busy && l_ld_bad), .tk_v, .tk_end, .tk_lit,
        .tk_rdy, .go, .go_limit, .go_maxl, .go_proof, .stop, .busy, .searching, .done, .result,
        .st_conf, .st_dec, .st_prop, .st_rest, .st_red, .st_cyc, .st_nv, .mr_var, .mr_val,
        .pt_v, .pt_tok, .pt_rdy, .vm_we, .vm_var, .vm_val,
        .tr_v (), .tr_kind (), .tr_a (), .tr_b (), .tr_c (), .tr_lv (), .tr_lit ());
    sat_drat #(.LW (LW)) u_drat (.clk, .rst_n, .clr (pflush), .t_v (pt_v), .t_tok (pt_tok), .t_rdy (pt_rdy),
                                 .b_v (pb_v), .b_d (pb_d), .b_rdy (pb_rdy));

    // ---------------------------------------------------------------- display
    logic has_res;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) has_res <= 0; else if (ld_start) has_res <= 0; else if (done) has_res <= 1;

    logic [$clog2(PIXDIV+1)-1:0] pcnt;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) pcnt <= '0; else pcnt <= (pcnt == ($clog2(PIXDIV+1))'(PIXDIV - 1)) ? '0 : pcnt + 1'b1;
    wire pix_en = pcnt == '0;

    logic [31:0] conf_bcd;
    sat_vga #(.VW (VW)) u_vga (
        .clk, .rst_n, .pix_en, .vm_we, .vm_var, .vm_val, .sudoku_view, .show_sol, .gv_i, .gv_d, .cursor,
        .busy (busy || sy_busy), .has_res, .result, .st_conf, .st_dec, .st_prop, .st_cyc, .st_nv,
        .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS), .conf_bcd);

    logic [6:0] seg;
    sat_seg u_seg (.clk, .rst_n, .bcd (conf_bcd), .seg, .an (AN));
    assign {CG, CF, CE, CD, CC, CB, CA} = seg;
    assign DP = 1'b1;

    logic [22:0] uact;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) uact <= '0; else if (rx_v || tx_v) uact <= '1; else if (uact != '0) uact <= uact - 1'b1;
    assign LED = {9'd0, uact != '0, pb_v, has_res && result >= 3'd4, has_res && result == 3'd3,
                  has_res && result == 3'd2, has_res && result == 3'd1, busy || sy_busy};
endmodule

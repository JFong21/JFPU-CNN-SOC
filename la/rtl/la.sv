// On-chip logic analyzer: drop into a design, wire the signals to watch to probe, and read
// captures on a PC with la/host/la.py, which writes a VCD for GTKWave (docs/learn/60).
//
//   clk_s  the clock of the probed signals (sample clock); en qualifies samples (1: every clock)
//   clk_h  the clock of the UART link (any; usually the board's 100 MHz)
// The two clocks may be unrelated (la_core.sv: how the crossing works). rst_n is asynchronous
// and is synchronized into each domain here.
//
// META names the probes for the PC, LSB first, e.g.
//   "clk=100000000 rate=4194304 sig=cpu_addr:16,cpu_din:8,fetch:1"
//   clk  = clk_s in Hz; rate = sample ticks per second if en is not every clock (DIV=0);
//   sig  = name:width,... from bit 0 up (the widths add up to W; the rest is named p<bit>).
// SHARE=1: the analyzer sits between the board's UART pins and the design's own UART (la_link.sv).
module la #(
    parameter int W     = 32,
    parameter int TSW   = 16,
    parameter int AW    = 10,
    parameter int DIV   = 100,               // clk_h cycles per UART bit (100 MHz / 1 Mbaud)
    parameter int SHARE = 1,
    parameter int TO    = 1_000_000,
    parameter int MMAX  = 256,
    /* verilator lint_off WIDTHEXPAND */
    parameter logic [8*MMAX-1:0] META = "la"   // a shorter string is zero padded on the left
    /* verilator lint_on WIDTHEXPAND */
)(
    input  logic         rst_n,
    input  logic         clk_s,
    input  logic [W-1:0] probe,
    input  logic         en,
    input  logic         trig_in,
    output logic         trig_o,             // clk_s: one clock at the trigger
    output logic         armed,              // clk_s: capturing
    output logic         trged,              // clk_s: triggered (until the next arm)
    input  logic         clk_h,
    input  logic         pin_rxd,
    output logic         pin_txd,
    output logic         dsg_rxd,
    input  logic         dsg_txd,
    input  logic         own_sw,
    output logic         owner
);
    localparam int EW = TSW + W;

    logic [2:0] rs_s, rs_h;
    always_ff @(posedge clk_s or negedge rst_n)
        if (!rst_n) rs_s <= 3'd0;
        else        rs_s <= {rs_s[1:0], 1'b1};
    always_ff @(posedge clk_h or negedge rst_n)
        if (!rst_n) rs_h <= 3'd0;
        else        rs_h <= {rs_h[1:0], 1'b1};
    wire rst_s_n = rs_s[2], rst_h_n = rs_h[2];

    logic [3:0]    cfg_mode;
    logic [AW-1:0] cfg_pre, res_start, ram_wa, ram_ra;
    logic [15:0]   cfg_count, cfg_div;
    logic [W-1:0]  cfg_mask_a, cfg_val_a, cfg_edge_a, cfg_mask_b, cfg_val_b, cfg_edge_b, cfg_chg;
    logic          arm_t, force_t, halt_t, done_t, trg_t, ram_we;
    logic [AW:0]   res_n, res_trig;
    logic [EW-1:0] ram_wd, ram_rd;

    la_core #(.W (W), .TSW (TSW), .AW (AW)) u_core (
        .clk (clk_s), .rst_n (rst_s_n), .probe, .en, .trig_in, .trig_o, .armed_o (armed),
        .trged_o (trged), .cfg_mode, .cfg_pre, .cfg_count, .cfg_div, .cfg_mask_a, .cfg_val_a,
        .cfg_edge_a, .cfg_mask_b, .cfg_val_b, .cfg_edge_b, .cfg_chg, .arm_t, .force_t, .halt_t,
        .done_t, .trg_t, .res_start, .res_n, .res_trig, .ram_we, .ram_wa, .ram_wd);

    la_ram #(.AW (AW), .DW (EW)) u_ram (
        .wclk (clk_s), .we (ram_we), .wa (ram_wa), .wd (ram_wd),
        .rclk (clk_h), .ra (ram_ra), .rd (ram_rd));

    la_link #(.W (W), .TSW (TSW), .AW (AW), .DIV (DIV), .SHARE (SHARE), .TO (TO), .MMAX (MMAX),
              .META (META)) u_link (
        .clk (clk_h), .rst_n (rst_h_n), .pin_rxd, .pin_txd, .dsg_rxd, .dsg_txd, .own_sw, .owner,
        .cfg_mode, .cfg_pre, .cfg_count, .cfg_div, .cfg_mask_a, .cfg_val_a, .cfg_edge_a,
        .cfg_mask_b, .cfg_val_b, .cfg_edge_b, .cfg_chg, .arm_t, .force_t, .halt_t, .done_t,
        .trg_t, .res_start, .res_n, .res_trig, .ram_ra, .ram_rd);
endmodule

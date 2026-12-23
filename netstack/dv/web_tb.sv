// Wrapper for the web server's cocotb tests (test_web.py, and test_tap.py, where Linux's own
// TCP talks to it): the board's design, net_ptp, with its 50 MHz clock made here in the
// simulator (a cocotb clock costs a Python callback per edge). The tests reach it as dut.u.
// A short SYN-cookie epoch (EPOCH_LOG2) lets a test cross epochs in milliseconds.
`timescale 1ns/1ps
module web_tb #(
    parameter int ARP_TIMEOUT = 5_000_000,
    parameter int EPOCH_LOG2  = 31,
    parameter int UPTIME_DIV  = 50_000_000
)(
    input  logic               rst_n,
    input  logic [47:0]        my_mac,
    input  logic [31:0]        my_ip,
    input  logic [15:0]        sw,
    input  logic               rmii_crs_dv,
    input  logic [1:0]         rmii_rxd,
    output logic               rmii_tx_en,
    output logic [1:0]         rmii_txd
);
    logic clk = 1'b1;
    always #10 clk = ~clk;
    /* verilator lint_off PINCONNECTEMPTY */
    net_ptp #(.ARP_TIMEOUT (ARP_TIMEOUT), .EPOCH_LOG2 (EPOCH_LOG2), .UPTIME_DIV (UPTIME_DIV)) u (
        .clk, .rst_n, .my_mac, .my_ip, .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd, .sw,
        .stats (), .echoed (), .other (), .time_sec (), .time_ns (), .pps (), .servo (),
        .have_master (), .offset (), .mpd (), .rate (), .n_sync (), .n_dreq (), .n_dresp (),
        .n_step (), .tcp_rx (), .tcp_tx (), .n_conn (), .n_page (), .n_404 (), .n_rst ()
    );
    /* verilator lint_on PINCONNECTEMPTY */
endmodule

// Wrapper for the PTP cocotb tests: net_ptp with its 50 MHz clock made here, in the simulator,
// not by cocotb. Seconds of simulated time are billions of edges, and a Python clock costs a
// callback per edge (memory of the full-chip runs: ~100x slower). test_ptp.py reaches the
// design as dut.u.
`timescale 1ns/1ps
module ptp_tb #(
    parameter int KP_Q16 = 3_940_738, parameter int KI_Q16 = 1_688_888,
    parameter int KF_Q16 = 5_629_499, parameter int FEST = 1, parameter int DREQ_TIMEOUT = 100_000_000,
    parameter int MASTER_TIMEOUT = 200_000_000, parameter int ARP_TIMEOUT = 5_000_000
)(
    input  logic               rst_n,
    input  logic [47:0]        my_mac,
    input  logic [31:0]        my_ip,
    input  logic               rmii_crs_dv,
    input  logic [1:0]         rmii_rxd,
    output logic               rmii_tx_en,
    output logic [1:0]         rmii_txd
);
    logic clk = 1'b1;
    always #10 clk = ~clk;
    /* verilator lint_off PINCONNECTEMPTY */
    net_ptp #(.KP_Q16 (KP_Q16), .KI_Q16 (KI_Q16), .KF_Q16 (KF_Q16), .FEST (FEST), .DREQ_TIMEOUT (DREQ_TIMEOUT),
              .MASTER_TIMEOUT (MASTER_TIMEOUT), .ARP_TIMEOUT (ARP_TIMEOUT)) u (
        .clk, .rst_n, .my_mac, .my_ip, .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd,
        .stats (), .echoed (), .other (), .time_sec (), .time_ns (), .pps (), .servo (),
        .have_master (), .offset (), .mpd (), .rate (), .n_sync (), .n_dreq (), .n_dresp (),
        .n_step ()
    );
    /* verilator lint_on PINCONNECTEMPTY */
endmodule

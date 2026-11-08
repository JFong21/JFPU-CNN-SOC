// video_eth with a PHY model on the RMII receive pins, for dv/tests/test_video_eth.py.
//
// The Python driver (send() in test_video_eth.py) costs one cocotb await per dibit, about
// 40 s of wall time per 57600-byte frame. This model sends the same dibits from a byte
// buffer the test fills (phy_mem, 32-bit words, byte 0 in the low bits), so a whole frame
// is one await. It drives exactly what send() drives: dibits change on the eth_clk falling
// edge, preamble 01..01 then SFD 11, CRS_DV optionally toggling over the last 12 dibits as
// the LAN8720 does, then CRS_DV low for phy_gap dibits. phy_reps sends the buffer that many
// times back to back (the counter tests send 65536 frames). While the model is idle the
// test's own rmii_crs_dv / rmii_rxd go through, so the Python driver still works.
//
// It also counts every state transition of both MACs (rx_tr, tx_tr: [from*8 + to]), the
// FSM coverage Verilator 5.020 doesn't measure; the test turns them into fcov bins.
//
// Both clocks are made here (built with --timing), not by cocotb: a Python clock costs a
// callback every edge. CLK_NS 10 is the 100 MHz build, 20 the 50 MHz one (build.tcl
// -clk_mhz 50); eth_clk is always 50 MHz, its first edge ETH_PHASE_NS after clk's.
`timescale 1ns/1ps
module video_eth_tb #(
    parameter        INIT         = "",
    parameter int    FRAME_BYTES  = 57600,
    parameter int    CLK_NS       = 10,
    parameter int    ETH_PHASE_NS = 0
)(
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    input  logic [31:0] adr,
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    output logic        ack,
    output logic [31:0] dat_r,
    input  logic        rmii_crs_dv,
    input  logic [1:0]  rmii_rxd,
    output logic        rmii_tx_en,
    output logic [1:0]  rmii_txd,
    output logic        phy_rst_n,
    output logic        mdc,
    output logic        mdio_o,
    output logic        mdio_oe,
    input  logic        mdio_i,
    // PHY model
    input  logic        phy_go,            // toggle: send
    input  logic [17:0] phy_len,           // bytes of phy_mem, FCS included
    input  logic [7:0]  phy_pre,           // preamble + SFD dibits, >= 1 (32 on a real PHY)
    input  logic        phy_toggle_end,
    input  logic [16:0] phy_reps,          // copies, 0 or 1 = once
    input  logic [7:0]  phy_gap,           // idle dibits after each copy
    output logic        phy_busy
);
    logic [31:0] phy_mem [32768];

    logic clk = 1'b0, eth_clk = 1'b0;
    initial forever #(CLK_NS / 2.0) clk = !clk;
    initial begin
        #(ETH_PHASE_NS);
        forever #10 eth_clk = !eth_clk;
    end

    logic        m_dv;
    logic [1:0]  m_rxd;
    logic        go_q;
    logic [19:0] i;
    logic [16:0] rep;
    logic [19:0] total, k;
    assign total = 20'(phy_pre) + 20'(phy_len) * 20'd4;
    assign k     = i - 20'(phy_pre);       // dibit index in the bytes

    always_ff @(negedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            phy_busy <= 1'b0; m_dv <= 1'b0; m_rxd <= 2'd0; i <= '0; rep <= '0;
            go_q <= phy_go;                // a reset drops the frame in flight, as cutting the cable would
        end else if (phy_go != go_q) begin
            go_q <= phy_go;
            phy_busy <= 1'b1;
            i <= '0;
            rep <= '0;
        end else if (phy_busy) begin
            if (i < total) begin
                m_dv  <= !(phy_toggle_end && total - i <= 20'd12 && (total - i) % 2 == 0);
                m_rxd <= (i < 20'(phy_pre) - 20'd1) ? 2'b01 :
                         (i == 20'(phy_pre) - 20'd1) ? 2'b11 :
                         phy_mem[k[18:4]][8*k[3:2] + 2*k[1:0] +: 2];
            end else begin
                m_dv  <= 1'b0;
                m_rxd <= 2'd0;
            end
            i <= i + 20'd1;
            if (i == total + 20'(phy_gap)) begin
                i <= '0;
                if (rep + 17'd1 < phy_reps) rep <= rep + 17'd1;
                else phy_busy <= 1'b0;
            end
        end
    end

    video_eth #(.INIT(INIT), .FRAME_BYTES(FRAME_BYTES)) u_dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r, .eth_clk,
        .rmii_crs_dv (phy_busy ? m_dv  : rmii_crs_dv),
        .rmii_rxd    (phy_busy ? m_rxd : rmii_rxd),
        .rmii_tx_en, .rmii_txd, .phy_rst_n, .mdc, .mdio_o, .mdio_oe, .mdio_i,
        .cam_own (1'b0), .cam_we (4'd0), .cam_addr ('0), .cam_px (8'd0), .cam_frame_tgl (1'b0),
        .cam_id (16'd0), .disp_req (1'b0), .disp_addr ('0), .disp_gnt (), .disp_data ()
    );

    // ---- FSM transition counters ----------------------------------------------------------
    logic [31:0] rx_tr [64];
    logic [31:0] tx_tr [64];
    logic [2:0]  rx_st_q, tx_st_q;
    initial for (int j = 0; j < 64; j++) begin rx_tr[j] = 0; tx_tr[j] = 0; end
    always_ff @(posedge eth_clk) begin
        rx_st_q <= 3'(u_dut.u_rx_mac.st);
        tx_st_q <= 3'(u_dut.u_tx_mac.st);
        if (rst_n) begin
            rx_tr[{rx_st_q, 3'(u_dut.u_rx_mac.st)}] <= rx_tr[{rx_st_q, 3'(u_dut.u_rx_mac.st)}] + 1;
            tx_tr[{tx_st_q, 3'(u_dut.u_tx_mac.st)}] <= tx_tr[{tx_st_q, 3'(u_dut.u_tx_mac.st)}] + 1;
        end
    end
endmodule

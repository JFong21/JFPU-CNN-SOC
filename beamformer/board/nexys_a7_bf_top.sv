// Nexys A7-100T top for the microphone-array beamformer.
//
// Mics on Pmod JA: JA1 and JA7 carry the PDM clock (one pin per four mics, to share the load),
// JA2/JA3/JA8/JA9 carry the data of mic pairs 0-1, 2-3, 4-5, 6-7. Pins: constraints/nexys_a7_bf.xdc.
// Clocking is the detector SoC's (board/nexys_a7_det_top.sv in the repo root): one MMCM makes
// the 100 MHz system clock, the 50 MHz Ethernet clock, and the PHY's 50 MHz reference at
// 306 degrees, forwarded through an ODDR. Only the RMII transmit side is used.
module nexys_a7_bf_top #(
    parameter     COEF_INIT      = "fir_coef.hex",
    parameter     DELAY_INIT     = "delay_tab.hex",
    parameter int BLOCK_LOG2     = 11,
    parameter int PHY_RST_CYCLES = 1_000_000      // 10 ms of PHY reset after power-up
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    output logic [15:0] LED,
    output logic        CA, CB, CC, CD, CE, CF, CG, DP,
    output logic [7:0]  AN,
    // microphones
    output logic        PDM_CLK0,
    output logic        PDM_CLK1,
    input  logic [3:0]  PDM_DAT,
    // LAN8720 RMII, transmit only
    output logic        ETH_REFCLK,
    output logic        ETH_RSTN,
    output logic        ETH_TXEN,
    output logic [1:0]  ETH_TXD,
    output logic        ETH_MDC
);
    logic clkfb, clk_m, eth_m, ref_m, clk, eth_clk, locked;
    MMCME2_BASE #(
        .CLKIN1_PERIOD    (10.0),
        .CLKFBOUT_MULT_F  (10.0),
        .DIVCLK_DIVIDE    (1),
        .CLKOUT0_DIVIDE_F (10.0),
        .CLKOUT1_DIVIDE   (20),
        .CLKOUT2_DIVIDE   (20),
        .CLKOUT2_PHASE    (306.0)
    ) u_mmcm (
        .CLKIN1   (CLK100MHZ),
        .CLKFBIN  (clkfb),
        .CLKFBOUT (clkfb),
        .CLKOUT0  (clk_m),
        .CLKOUT1  (eth_m),
        .CLKOUT2  (ref_m),
        .LOCKED   (locked),
        .RST      (1'b0),
        .PWRDWN   (1'b0),
        .CLKFBOUTB(), .CLKOUT0B(), .CLKOUT1B(), .CLKOUT2B(), .CLKOUT3(), .CLKOUT3B(),
        .CLKOUT4(), .CLKOUT5(), .CLKOUT6()
    );
    BUFG u_bufg_clk (.I(clk_m), .O(clk));
    BUFG u_bufg_eth (.I(eth_m), .O(eth_clk));
    logic ref_g;
    BUFG u_bufg_ref (.I(ref_m), .O(ref_g));
    ODDR #(.DDR_CLK_EDGE("SAME_EDGE")) u_ref_pin (
        .C (ref_g), .CE (1'b1), .D1 (1'b1), .D2 (1'b0), .R (1'b0), .S (1'b0), .Q (ETH_REFCLK)
    );

    // reset synchronizers, one per clock: assert at once, release on the clock
    logic [3:0] rst_sr, erst_sr;
    always_ff @(posedge clk or negedge CPU_RESETN or negedge locked) begin
        if (!CPU_RESETN || !locked) rst_sr <= '0;
        else                        rst_sr <= {rst_sr[2:0], 1'b1};
    end
    always_ff @(posedge eth_clk or negedge CPU_RESETN or negedge locked) begin
        if (!CPU_RESETN || !locked) erst_sr <= '0;
        else                        erst_sr <= {erst_sr[2:0], 1'b1};
    end

    // the LAN8720A wants a reset pulse of at least 100 us; with its pins strapped for
    // auto-negotiation it then needs no MDIO setup at all
    // (the PHY's mode straps are its RX pins, read as reset releases: the XDC keeps Vivado's
    // default pull-down off unused pins so they stay at the board's auto-negotiate setting)
    logic [$clog2(PHY_RST_CYCLES + 1)-1:0] phy_cnt;
    always_ff @(posedge clk or negedge rst_sr[3]) begin
        if (!rst_sr[3]) begin
            phy_cnt  <= '0;
            ETH_RSTN <= 1'b0;
        end else begin
            if (phy_cnt != PHY_RST_CYCLES) phy_cnt <= phy_cnt + 1'b1;
            ETH_RSTN <= phy_cnt == PHY_RST_CYCLES;
        end
    end
    assign ETH_MDC  = 1'b0;

    logic       pdm_clk;
    logic [7:0] seg_n;
    bf_core #(.COEF_INIT (COEF_INIT), .DELAY_INIT (DELAY_INIT), .BLOCK_LOG2 (BLOCK_LOG2)) u_core (
        .clk, .rst_n (rst_sr[3]), .eth_clk, .eth_rst_n (erst_sr[3]),
        .pdm_clk, .pdm_dat (PDM_DAT), .sw (SW), .led (LED), .seg_n, .an_n (AN),
        .rmii_tx_en (ETH_TXEN), .rmii_txd (ETH_TXD));
    assign PDM_CLK0 = pdm_clk;
    assign PDM_CLK1 = pdm_clk;
    assign {DP, CG, CF, CE, CD, CC, CB, CA} = seg_n;
endmodule

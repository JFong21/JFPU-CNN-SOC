// Nexys A7-100T top for the hardware UDP/IP stack: plug the board into a PC's Ethernet port
// and it answers ping and echoes UDP on port 7, with no CPU and no firmware.
//
//   address   192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0 (read at any time)
//   MAC       02:4a:46:50:00:<last octet of the IP> (02 = locally administered)
//   LED0      flashes for every frame received with a good FCS, LED1 for every frame sent
//   LED15..8  the IP's last octet
//   7-segment eight hex digits, a pair of 16-bit counters picked by SW[15:14]:
//             00 pings answered | UDP sent       01 frames OK | frames with a bad FCS
//             10 frames ignored | ARP sent       11 UDP received | UDP dropped (no ARP answer)
//
// Clocking is the detector SoC's (board/nexys_a7_det_top.sv in the repo root): one MMCM makes
// the 50 MHz RMII clock and the PHY's 50 MHz REF_CLK at 306 degrees (3 ns early), forwarded
// through an ODDR. Everything here runs on the 50 MHz clock. See docs/learn/08-board-and-wireshark.md.
module nexys_a7_net_top #(
    parameter int PHY_RST_CYCLES = 50_000,       // 1 ms of PHY reset (the LAN8720A needs 100 us)
    parameter int ARP_TIMEOUT    = 5_000_000,    // 100 ms between ARP requests
    parameter int FLASH_CYCLES   = 2_500_000,    // 50 ms LED flash
    parameter int SCAN_LOG2      = 16            // clocks per display digit: 2^16 = 1.3 ms
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    output logic [15:0] LED,
    output logic        CA, CB, CC, CD, CE, CF, CG, DP,
    output logic [7:0]  AN,
    // LAN8720A RMII
    output logic        ETH_REFCLK,
    output logic        ETH_RSTN,
    input  logic        ETH_CRSDV,
    input  logic [1:0]  ETH_RXD,
    output logic        ETH_TXEN,
    output logic [1:0]  ETH_TXD,
    output logic        ETH_MDC,
    inout  wire         ETH_MDIO
);
    import net_pkg::*;

    // ---- clocks ----------------------------------------------------------------------
    logic clkfb, eth_m, ref_m, eth_clk, ref_g, locked;
    MMCME2_BASE #(
        .CLKIN1_PERIOD    (10.0),
        .CLKFBOUT_MULT_F  (10.0),            // VCO 1000 MHz
        .DIVCLK_DIVIDE    (1),
        .CLKOUT0_DIVIDE_F (10.0),
        .CLKOUT1_DIVIDE   (20),              // 50 MHz: the logic and the RMII pins
        .CLKOUT2_DIVIDE   (20),              // 50 MHz: the PHY's REF_CLK, 3 ns early
        .CLKOUT2_PHASE    (306.0)
    ) u_mmcm (
        .CLKIN1   (CLK100MHZ),
        .CLKFBIN  (clkfb),
        .CLKFBOUT (clkfb),
        .CLKOUT1  (eth_m),
        .CLKOUT2  (ref_m),
        .LOCKED   (locked),
        .RST      (1'b0),
        .PWRDWN   (1'b0),
        .CLKOUT0(), .CLKFBOUTB(), .CLKOUT0B(), .CLKOUT1B(), .CLKOUT2B(), .CLKOUT3(), .CLKOUT3B(),
        .CLKOUT4(), .CLKOUT5(), .CLKOUT6()
    );
    BUFG u_bufg_eth (.I (eth_m), .O (eth_clk));
    BUFG u_bufg_ref (.I (ref_m), .O (ref_g));
    ODDR #(.DDR_CLK_EDGE ("SAME_EDGE")) u_ref_pin (
        .C (ref_g), .CE (1'b1), .D1 (1'b1), .D2 (1'b0), .R (1'b0), .S (1'b0), .Q (ETH_REFCLK)
    );

    // reset: the MMCM losing lock clears it at once (locked comes straight from a flip-flop
    // inside the MMCM, so it can't glitch); the button is sampled on the clock, which keeps a
    // gate (that could glitch) off the asynchronous clear. Released 4 clocks after both are up.
    logic [3:0] rst_sr;
    logic       rst_n;
    always_ff @(posedge eth_clk or negedge locked) begin
        if (!locked)          rst_sr <= '0;
        else if (!CPU_RESETN) rst_sr <= '0;
        else                  rst_sr <= {rst_sr[2:0], 1'b1};
    end
    assign rst_n = rst_sr[3];

    // the PHY: a reset pulse, then nothing. Its pins are strapped for auto-negotiation, so it
    // needs no MDIO setup (MDC low, MDIO released).
    localparam int PW = $clog2(PHY_RST_CYCLES + 1);
    logic [PW-1:0] phy_cnt;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            phy_cnt  <= '0;
            ETH_RSTN <= 1'b0;
        end else begin
            if (phy_cnt != PW'(PHY_RST_CYCLES)) phy_cnt <= phy_cnt + 1'b1;
            ETH_RSTN <= phy_cnt == PW'(PHY_RST_CYCLES);
        end
    end
    assign ETH_MDC  = 1'b0;
    assign ETH_MDIO = 1'bz;

    // ---- address from the switches ------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    logic [15:0] sw_m, sw_s;             // two-flop synchronizer (SW13..8 aren't used)
    /* verilator lint_on UNUSEDSIGNAL */
    always_ff @(posedge eth_clk) begin
        sw_m <= SW;
        sw_s <= sw_m;
    end
    logic [7:0]  octet;
    logic [31:0] my_ip;
    logic [47:0] my_mac;
    always_ff @(posedge eth_clk) begin
        octet  <= (sw_s[7:0] == 8'd0) ? 8'd10 : sw_s[7:0];
        my_ip  <= {8'd192, 8'd168, 8'd7, octet};
        my_mac <= {40'h02_4A_46_50_00, octet};
    end

    // ---- the stack and the echo app -----------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    stats_t      stats;                  // the app's own counters aren't shown
    logic [15:0] echoed, other;
    /* verilator lint_on UNUSEDSIGNAL */
    net_echo #(.ARP_TIMEOUT (ARP_TIMEOUT)) u_net (
        .clk (eth_clk), .rst_n, .my_mac, .my_ip,
        .rmii_crs_dv (ETH_CRSDV), .rmii_rxd (ETH_RXD), .rmii_tx_en (ETH_TXEN), .rmii_txd (ETH_TXD),
        .stats, .echoed, .other
    );

    // ---- LEDs ---------------------------------------------------------------------------------
    logic [15:0] rx_q, tx_q;
    localparam int FW = $clog2(FLASH_CYCLES + 1);
    logic [FW-1:0] rx_fl, tx_fl;
    logic [15:0] tx_frames;
    assign tx_frames = stats.arp_tx + stats.icmp_tx + stats.udp_tx;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_q <= '0; tx_q <= '0; rx_fl <= '0; tx_fl <= '0;
        end else begin
            rx_q <= stats.rx_ok;
            tx_q <= tx_frames;
            rx_fl <= (rx_q != stats.rx_ok) ? FW'(FLASH_CYCLES) : (rx_fl != '0 ? rx_fl - 1'b1 : rx_fl);
            tx_fl <= (tx_q != tx_frames)   ? FW'(FLASH_CYCLES) : (tx_fl != '0 ? tx_fl - 1'b1 : tx_fl);
        end
    end
    assign LED = {octet, 6'd0, tx_fl != 0, rx_fl != 0};

    // ---- 7-segment: two counters as eight hex digits -----------------------------------------
    logic [31:0] shown;
    always_ff @(posedge eth_clk) begin
        case (sw_s[15:14])
            2'd0: shown <= {stats.icmp_tx, stats.udp_tx};
            2'd1: shown <= {stats.rx_ok, stats.rx_bad};
            2'd2: shown <= {stats.rx_drop, stats.arp_tx};
            default: shown <= {stats.udp_rx, stats.udp_drop};
        endcase
    end
    logic [SCAN_LOG2+2:0] scan;          // a digit every 2^SCAN_LOG2 clocks: ~95 Hz for all eight at 16
    always_ff @(posedge eth_clk or negedge rst_n)
        if (!rst_n) scan <= '0;
        else        scan <= scan + 1'b1;
    logic [2:0] dig;
    logic [3:0] nib;
    logic [6:0] seg;                     // gfedcba, 1 = lit
    assign dig = scan[SCAN_LOG2+2:SCAN_LOG2];
    assign nib = shown[4*dig +: 4];
    always_comb begin
        case (nib)
            4'h0: seg = 7'b0111111; 4'h1: seg = 7'b0000110; 4'h2: seg = 7'b1011011; 4'h3: seg = 7'b1001111;
            4'h4: seg = 7'b1100110; 4'h5: seg = 7'b1101101; 4'h6: seg = 7'b1111101; 4'h7: seg = 7'b0000111;
            4'h8: seg = 7'b1111111; 4'h9: seg = 7'b1101111; 4'hA: seg = 7'b1110111; 4'hB: seg = 7'b1111100;
            4'hC: seg = 7'b0111001; 4'hD: seg = 7'b1011110; 4'hE: seg = 7'b1111001; default: seg = 7'b1110001;
        endcase
    end
    always_ff @(posedge eth_clk) begin
        {CG, CF, CE, CD, CC, CB, CA} <= ~seg;            // the segments are active low
        DP <= 1'b1;
        AN <= ~(8'd1 << dig);                             // and so are the digit enables
    end
endmodule

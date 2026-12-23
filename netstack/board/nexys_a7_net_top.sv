// Nexys A7-100T top for the hardware UDP/IP stack: plug the board into a PC's Ethernet port
// and it answers ping, echoes UDP on port 7, and follows a PTP master's clock (ptp4l on the
// PC: docs/learn/11-ptp.md), and serves a live status page to a browser at http://192.168.7.10/
// (docs/learn/12-tcp-http.md), with no CPU and no firmware.
//
//   address   192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0 (read at any time)
//   MAC       02:4a:46:50:00:<last octet of the IP> (02 = locally administered)
//   LED0      flashes for every frame received with a good FCS, LED1 for every frame sent
//   LED15..8  the IP's last octet
//   LED2      PTP: locked to a master     LED3  PPS: on for the first 100 ms of every second
//   LED4      PTP: a master is being followed
//   LED5      flashes for every web page served
//   JA1       PPS out (Pmod JA pin 1): high for the first 100 ms of each second of PTP time,
//             from an IOB flip-flop, for a scope against the PC's PPS
//   7-segment SW13 = 0: eight hex digits, a pair of 16-bit counters picked by SW[15:14]:
//             00 pings answered | UDP sent       01 frames OK | frames with a bad FCS
//             10 frames ignored | ARP sent       11 UDP received | UDP dropped (no ARP answer)
//             SW13 = 1: PTP, in decimal with a sign (saturating at 9,999,999):
//             00 offset from the master, ns      01 mean path delay, ns
//             10 frequency correction, ppb       11 (hex) Syncs | Delay_Resps
//             SW12 = 1 (and SW13 = 0): the web server, hex: pages served | connections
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
    inout  wire         ETH_MDIO,
    output logic        PPS_OUT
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
    logic [15:0] sw_m, sw_s;             // two-flop synchronizer (SW11..8 aren't used)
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

    // ---- the stack, the echo app and PTP ------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    stats_t      stats;                  // the app's own counters aren't shown
    logic [15:0] echoed, other, n_dreq, n_step;
    logic [47:0] time_sec;
    /* verilator lint_on UNUSEDSIGNAL */
    logic [31:0] time_ns;
    logic        pps, have_master;
    logic [1:0]  servo;
    logic signed [31:0] offset, mpd, rate;
    logic [15:0] n_sync, n_dresp;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [15:0] tcp_rx, tcp_tx, n_404, n_rst;
    /* verilator lint_on UNUSEDSIGNAL */
    logic [15:0] n_conn, n_page;
    net_ptp #(.ARP_TIMEOUT (ARP_TIMEOUT)) u_net (
        .clk (eth_clk), .rst_n, .my_mac, .my_ip,
        .rmii_crs_dv (ETH_CRSDV), .rmii_rxd (ETH_RXD), .rmii_tx_en (ETH_TXEN), .rmii_txd (ETH_TXD),
        .sw (sw_s),
        .stats, .echoed, .other, .time_sec, .time_ns, .pps, .servo, .have_master, .offset, .mpd,
        .rate, .n_sync, .n_dreq, .n_dresp, .n_step,
        .tcp_rx, .tcp_tx, .n_conn, .n_page, .n_404, .n_rst
    );

    // PPS: high while the PTP time is in the first 100 ms of a second. time_ns is the time
    // of the edge before (ptp_clock), so compare one clock ahead: the pin then rises at the
    // first edge whose time is past the second, not one or two clocks (20-40 ns) after it
    (* IOB = "TRUE" *) logic pps_o;
    always_ff @(posedge eth_clk)
        pps_o <= time_ns >= 32'd999_999_980 || time_ns < 32'd99_999_980;
    assign PPS_OUT = pps_o;
    /* verilator lint_off UNUSEDSIGNAL */
    logic pps_seen;                      // (pps itself: the pulse at the second's first clock)
    /* verilator lint_on UNUSEDSIGNAL */
    assign pps_seen = pps;

    // ---- LEDs ---------------------------------------------------------------------------------
    logic [15:0] rx_q, tx_q;
    localparam int FW = $clog2(FLASH_CYCLES + 1);
    logic [FW-1:0] rx_fl, tx_fl, pg_fl;
    logic [15:0] tx_frames, pg_q;
    assign tx_frames = stats.arp_tx + stats.icmp_tx + stats.udp_tx + tcp_tx;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_q <= '0; tx_q <= '0; rx_fl <= '0; tx_fl <= '0; pg_q <= '0; pg_fl <= '0;
        end else begin
            rx_q <= stats.rx_ok;
            tx_q <= tx_frames;
            pg_q <= n_page;
            pg_fl <= (pg_q != n_page) ? FW'(FLASH_CYCLES) : (pg_fl != '0 ? pg_fl - 1'b1 : pg_fl);
            rx_fl <= (rx_q != stats.rx_ok) ? FW'(FLASH_CYCLES) : (rx_fl != '0 ? rx_fl - 1'b1 : rx_fl);
            tx_fl <= (tx_q != tx_frames)   ? FW'(FLASH_CYCLES) : (tx_fl != '0 ? tx_fl - 1'b1 : tx_fl);
        end
    end
    assign LED = {octet, 2'd0, pg_fl != 0, have_master, pps_o, servo == 2'd3, tx_fl != 0, rx_fl != 0};

    // ---- 7-segment: two counters as eight hex digits, or a PTP number in decimal -------------
    // ppb from the rate: 1 ppb = 85.9 units, and 763 / 2^16 = 1 / 85.9
    /* verilator lint_off UNUSEDSIGNAL */
    logic signed [47:0] ppb_w;           // |rate| < 2^31: the top bits only copy the sign
    /* verilator lint_on UNUSEDSIGNAL */
    assign ppb_w = (48'(rate) * 48'sd763) >>> 16;
    logic signed [31:0] dec_in;          // the signed number to show in decimal
    always_ff @(posedge eth_clk) begin
        case (sw_s[15:14])
            2'd0:    dec_in <= offset;
            2'd1:    dec_in <= mpd;
            default: dec_in <= 32'(ppb_w);
        endcase
    end
    // binary to BCD, one bit a clock (double dabble), 7 digits: |v| saturates at 9,999,999
    logic [23:0] mag, bin_sh;
    logic [27:0] bcd, bcd_q;
    logic        neg, neg_q;
    logic [4:0]  dd_n;
    logic signed [32:0] dec_abs;
    assign dec_abs = (dec_in < 0) ? -33'(dec_in) : 33'(dec_in);
    assign mag     = (dec_abs > 33'sd9_999_999) ? 24'd9_999_999 : 24'(dec_abs);
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            dd_n <= '0; bcd <= '0; bin_sh <= '0; bcd_q <= '0; neg <= 1'b0; neg_q <= 1'b0;
        end else if (dd_n == 5'd0) begin
            bcd_q  <= bcd;                   // the last conversion is done: show it
            neg_q  <= neg;
            bcd    <= '0;
            bin_sh <= mag;
            neg    <= dec_in < 0;
            dd_n   <= 5'd24;
        end else begin
            /* verilator lint_off UNUSEDSIGNAL */
            logic [27:0] adj;                // its top bit shifts out
            /* verilator lint_on UNUSEDSIGNAL */
            for (int d = 0; d < 7; d++)
                adj[4*d +: 4] = (bcd[4*d +: 4] >= 4'd5) ? bcd[4*d +: 4] + 4'd3 : bcd[4*d +: 4];
            bcd    <= {adj[26:0], bin_sh[23]};
            bin_sh <= {bin_sh[22:0], 1'b0};
            dd_n   <= dd_n - 5'd1;
        end
    end
    logic        ptp_view, dec_view;
    logic [31:0] shown;
    assign ptp_view = sw_s[13];
    assign dec_view = ptp_view && sw_s[15:14] != 2'd3;
    always_ff @(posedge eth_clk) begin
        if (ptp_view)
            shown <= dec_view ? {neg_q ? 4'hA : 4'hB, bcd_q} : {n_sync, n_dresp};
        else if (sw_s[12])
            shown <= {n_page, n_conn};
        else case (sw_s[15:14])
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
        if (dec_view && dig == 3'd7)     // the sign digit: A = minus, B = blank
            seg = (nib == 4'hA) ? 7'b1000000 : 7'b0000000;
        else case (nib)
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

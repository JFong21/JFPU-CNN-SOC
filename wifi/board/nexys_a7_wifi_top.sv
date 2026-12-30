// Nexys A7-100T top for the hardware 802.11a/g (Wi-Fi) receiver. The board has no radio, so the
// PC plays the radio: it sends baseband samples (int8 I/Q at 20 Msample/s, made by
// wifi/host/wf_send.py from generated packets) over the 100 Mbit/s Ethernet port, and the board
// sends back every frame it decodes. The whole receive chain is RTL, no CPU: wifi/rtl/wf_rx.sv.
// The netstack UDP/IP stack carries it (wifi/rtl/wf_udp.sv is the protocol, wifi/README.md).
//
//   address   192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0; answers ping
//   samples   UDP 28100 (frames go back to where they came from), statistics UDP 28101
//   LED0/1    an Ethernet frame received / sent      LED2  a packet's preamble found (blinks)
//   LED3      a frame decoded, CRC right (blinks)    LED4  a frame with a bad CRC or SIGNAL field
//   LED5      samples waiting in the FIFO            LED15..8  the IP's last octet
//   7-segment picked by SW[12:11]:  00 frames with the right CRC    01 bad CRC | bad SIGNAL
//             10 preambles found | false alarms      11 samples received (millions are 0xF4240)
//
// Clocking, reset and the PHY are netstack's board top's (netstack/board/nexys_a7_net_top.sv):
// one MMCM, everything on the 50 MHz RMII clock.
module nexys_a7_wifi_top #(
    parameter int PHY_RST_CYCLES = 50_000,
    parameter int ARP_TIMEOUT    = 5_000_000,
    parameter int FLASH_CYCLES   = 2_500_000,
    parameter int SCAN_LOG2      = 16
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
`ifdef OSS_EST
    // the open-source estimate (study/timing/jpeg) has no MMCM model: the pin clock stands in
    // for the 50 MHz one, and the estimate's period is 20 ns
    assign {clkfb, eth_m, ref_m, eth_clk, ref_g, locked} = {5'b0, 1'b1} | {3'b0, CLK100MHZ, 2'b0};
    assign ETH_REFCLK = 1'b0;
`else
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

`endif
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

    // ---- switches, address -------------------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    logic [15:0] sw_m, sw_s;             // two-flop synchronizer (SW15..13 aren't used)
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

    // ---- the stack -------------------------------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    stats_t        stats;                // (only some counters are shown)
    /* verilator lint_on UNUSEDSIGNAL */
    logic          m_tvalid, m_tready, m_tlast, s_tvalid, s_tready, s_tlast;
    logic [7:0]    m_tdata, s_tdata;
    udp_rx_meta_t  m_tuser;
    udp_tx_meta_t  s_tuser;
    logic [79:0]   m_tts, tx_ts;
    logic          tx_ts_v, s_tsreq, rx_pend;   // (no timestamps here)
    logic [31:0]   now;                  // the clock counter: the stack's timestamps
    always_ff @(posedge eth_clk or negedge rst_n)
        if (!rst_n) now <= '0;
        else        now <= now + 1'b1;
    /* verilator lint_off UNUSEDSIGNAL */
    logic          tm_tvalid, tm_tlast;
    logic [7:0]    tm_tdata;
    tcp_rx_meta_t  tm_tuser;
    logic          ts_tready;
    logic [15:0]   tcp_rx, tcp_tx;
    /* verilator lint_on UNUSEDSIGNAL */
    net_stack #(.TCP_EN (0), .ARP_TIMEOUT (ARP_TIMEOUT)) u_net (
        .clk (eth_clk), .rst_n, .my_mac, .my_ip, .mc_ip (32'd0), .ts_now ({48'd0, now}),
        .rmii_crs_dv (ETH_CRSDV), .rmii_rxd (ETH_RXD), .rmii_tx_en (ETH_TXEN), .rmii_txd (ETH_TXD),
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .m_tts,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .s_tsreq, .tx_ts_v, .tx_ts,
        .tm_tvalid, .tm_tready (1'b1), .tm_tdata, .tm_tlast, .tm_tuser,
        .ts_tvalid (1'b0), .ts_tready, .ts_tdata (8'd0), .ts_tlast (1'b0), .ts_tuser ('0),
        .stats, .tcp_rx, .tcp_tx, .rx_pend,
        /* verilator lint_off PINCONNECTEMPTY */
        .rx_sof (), .rx_bv (), .rx_bd (), .rx_bn (), .rx_eof (), .rx_fcs_ok (), .rx_len ()   // (the ids/ sniffer's tap)
        /* verilator lint_on PINCONNECTEMPTY */
    );

    // ---- the receiver ----------------------------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    logic             tx_ts_v_u;
    /* verilator lint_on UNUSEDSIGNAL */
    assign s_tsreq = 1'b0;
    logic             rx_valid, rx_ready, rep_valid, rep_take, fifo_any, rx_busy;
    logic signed [7:0] rx_i, rx_q;
    logic [1:0]       rep_status;
    logic [5:0]       rep_mbps;
    logic [11:0]      rep_len, ob_raddr;
    logic [31:0]      rep_npk, n_samples, n_det, n_false, n_ok, n_fcs, n_sig, n_drop;
    logic signed [23:0] rep_cfo;
    logic [23:0]      rep_signal;
    logic [7:0]       ob_rdata;
    wf_udp u_udp (
        .clk (eth_clk), .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .rx_pend,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser,
        .rx_valid, .rx_ready, .rx_i, .rx_q, .rep_valid, .rep_status, .rep_mbps, .rep_len, .rep_npk, .rep_cfo,
        .rep_signal, .rep_take, .ob_raddr, .ob_rdata, .n_samples, .n_det, .n_false,
        .n_ok, .n_fcs, .n_sig, .n_drop, .fifo_any
    );
    wf_rx u_rx (
        .clk (eth_clk), .rst_n, .in_valid (rx_valid), .in_ready (rx_ready), .in_i (rx_i), .in_q (rx_q),
        .rep_valid, .rep_status, .rep_mbps, .rep_len, .rep_npk, .rep_cfo, .rep_signal, .rep_take,
        .ob_raddr, .ob_rdata, .n_samples, .n_det, .n_false, .busy (rx_busy)
    );

    // ---- LEDs ----------------------------------------------------------------------------------
    localparam int FW = $clog2(FLASH_CYCLES + 1);
    logic [15:0]   rx_q16, tx_q16;
    logic [31:0]   det_q, ok_q, bad_q;
    logic [FW-1:0] rx_fl, tx_fl, det_fl, ok_fl, bad_fl;
    logic [15:0]   tx_frames;
    logic [31:0]   n_bad;
    assign tx_frames = stats.arp_tx + stats.icmp_tx + stats.udp_tx;
    assign n_bad     = n_fcs + n_sig;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_q16 <= '0; tx_q16 <= '0; det_q <= '0; ok_q <= '0; bad_q <= '0;
            rx_fl <= '0; tx_fl <= '0; det_fl <= '0; ok_fl <= '0; bad_fl <= '0;
        end else begin
            rx_q16 <= stats.rx_ok; tx_q16 <= tx_frames; det_q <= n_det; ok_q <= n_ok; bad_q <= n_bad;
            rx_fl  <= (rx_q16 != stats.rx_ok) ? FW'(FLASH_CYCLES) : (rx_fl  != '0 ? rx_fl  - 1'b1 : rx_fl);
            tx_fl  <= (tx_q16 != tx_frames)   ? FW'(FLASH_CYCLES) : (tx_fl  != '0 ? tx_fl  - 1'b1 : tx_fl);
            det_fl <= (det_q != n_det)        ? FW'(FLASH_CYCLES) : (det_fl != '0 ? det_fl - 1'b1 : det_fl);
            ok_fl  <= (ok_q != n_ok)          ? FW'(FLASH_CYCLES) : (ok_fl  != '0 ? ok_fl  - 1'b1 : ok_fl);
            bad_fl <= (bad_q != n_bad)        ? FW'(FLASH_CYCLES) : (bad_fl != '0 ? bad_fl - 1'b1 : bad_fl);
        end
    end
    assign LED = {octet, 2'b00, fifo_any, bad_fl != 0, ok_fl != 0, det_fl != 0, tx_fl != 0, rx_fl != 0};

    // ---- 7-segment: eight hex digits -------------------------------------------------------------
    logic [31:0] shown;
    always_ff @(posedge eth_clk) begin
        case (sw_s[12:11])
            2'd0:    shown <= n_ok;
            2'd1:    shown <= {n_fcs[15:0], n_sig[15:0]};
            2'd2:    shown <= {n_det[15:0], n_false[15:0]};
            default: shown <= n_samples;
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

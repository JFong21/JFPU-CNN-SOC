// Nexys A7-100T top for the ADS-B receiver. The PC sends 1090 MHz baseband samples (8-bit I/Q at
// 2.4 Msps, the rtl_sdr format: from a recording, or made up by adsb/host/ab_host.py) over the
// 100 Mbit/s Ethernet port, 512 samples a datagram. The board, with no CPU, finds the Mode S
// replies, checks and corrects their CRC, decodes identity, altitude, velocity and position (CPR),
// keeps a table of 64 aircraft and draws a live map with flight labels and a list on the VGA port,
// 640x480 at 60 Hz; each accepted message also goes back to the PC (adsb/rtl/ab_core.sv; protocol
// in adsb/README.md). Receive only: nothing is transmitted on 1090 MHz.
//
//   address   192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0; answers ping
//   samples   UDP 29100 (reports come back from it), control/statistics/table UDP 29101
//   SW8       7-segment: 0 messages accepted | per second, 1 datagrams lost | reports dropped
//   BTNC      (held) 7-segment: candidates (preambles) found
//   LED0/1    an Ethernet frame received / sent       LED2  a message accepted (blinks)
//   LED3      the map was drawn (each frame)          LED4  the engine is working
//   LED15..8  the IP's last octet
//
// Clocking, reset and the PHY are netstack's board top's (netstack/board/nexys_a7_net_top.sv):
// one MMCM, everything on the 50 MHz RMII clock, the VGA pixel every other clock (25 MHz).
module nexys_a7_ab_top #(
    parameter int PHY_RST_CYCLES = 50_000,
    parameter int ARP_TIMEOUT    = 5_000_000,
    parameter int FLASH_CYCLES   = 2_500_000,
    parameter int SCAN_LOG2      = 16,
    parameter int AGE_LOG2       = 16            // a report waits at most 2^AGE_LOG2 clocks
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    output logic [15:0] LED,
    output logic        CA, CB, CC, CD, CE, CF, CG, DP,
    output logic [7:0]  AN,
    output logic [3:0]  VGA_R,
    output logic [3:0]  VGA_G,
    output logic [3:0]  VGA_B,
    output logic        VGA_HS,
    output logic        VGA_VS,
    // LAN8720A RMII
    output logic        ETH_REFCLK,
    output logic        ETH_RSTN,
    input  logic        ETH_CRSDV,
    input  logic [1:0]  ETH_RXD,
    output logic        ETH_TXEN,
    output logic [1:0]  ETH_TXD,
    output logic        ETH_MDC,
    inout  wire         ETH_MDIO,
    input  logic        BTNC
);
    import net_pkg::*;

    // ---- clocks ----------------------------------------------------------------------
    logic clkfb, eth_m, ref_m, eth_clk, ref_g, locked;
`ifdef OSS_EST
    // the open-source estimate (study/timing) has no MMCM model: the pin clock stands in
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
    logic [15:0] sw_m, sw_s;             // two-flop synchronizer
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
    /* verilator lint_off UNUSEDSIGNAL */
    logic [79:0]   m_tts, tx_ts;
    logic          tx_ts_v;
    /* verilator lint_on UNUSEDSIGNAL */
    logic          s_tsreq, rx_pend;     // (no timestamps here)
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
        .stats, .tcp_rx, .tcp_tx, .rx_pend, .tx_wire (),
        /* verilator lint_off PINCONNECTEMPTY */
        .rx_sof (), .rx_bv (), .rx_bd (), .rx_bn (), .rx_eof (), .rx_fcs_ok (), .rx_len ()   // (the ids/ sniffer's tap)
        /* verilator lint_on PINCONNECTEMPTY */
    );

    // ---- the receiver ----------------------------------------------------------------------------
    assign s_tsreq = 1'b0;
    ab_pkg::cfg_t  cfg;
    ab_pkg::msg_t  r_msg;
    ab_pkg::rec_t  d_rec;
    logic          cfg_upd, smp_valid, smp_ready, smp_zero, r_push, d_req, d_ack, d_live, busy;
    logic [7:0]    smp_i, smp_q;
    logic [5:0]    d_slot;
    logic [23:0]   tnow;
    logic [39:0]   wcount;
    logic [15:0]   rate;
    logic [31:0]   n_dgram, n_bad, n_lost, n_resync, n_wait, n_rep, n_repdrop;
    logic [31:0]   n_cand, n_skip, n_tries, n_acc0, n_acc1, n_acc2, n_pos, n_cprfail, n_created, n_full;
    logic [31:0]   stv [20];
    assign stv = '{n_dgram, n_bad, n_lost, n_resync, wcount[31:0], n_cand, n_skip, n_tries, n_acc0, n_acc1, n_acc2,
                   n_pos, n_cprfail, n_created, n_full, n_rep, n_repdrop, n_wait, {16'd0, rate},
                   {stats.rx_drop, stats.rx_bad}};
    ab_udp #(.AGE_LOG2 (AGE_LOG2)) u_udp (
        .clk (eth_clk), .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .rx_pend,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser,
        .smp_valid, .smp_ready, .smp_i, .smp_q, .smp_zero, .cfg, .cfg_upd, .r_push, .r_msg,
        .d_req, .d_slot, .d_ack, .d_rec, .d_live,
        .stv, .n_dgram, .n_bad, .n_lost, .n_resync, .n_wait, .n_rep, .n_repdrop
    );
    ab_core u_core (
        .clk (eth_clk), .rst_n, .cfg, .cfg_upd, .smp_valid, .smp_ready, .smp_i, .smp_q, .smp_zero,
        .r_push, .r_msg, .d_req, .d_slot, .d_ack, .d_rec, .d_live, .now (tnow),
        .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS),
        .wcount, .n_cand, .n_skip, .n_tries, .n_acc0, .n_acc1, .n_acc2, .n_pos, .n_cprfail, .n_created, .n_full,
        .rate, .busy
    );
    logic [2:0] bc;                      // BTNC: two-flop synchronizer + the sampled value
    always_ff @(posedge eth_clk) bc <= {bc[1:0], BTNC};

    // ---- LEDs ----------------------------------------------------------------------------------
    localparam int FW = $clog2(FLASH_CYCLES + 1);
    logic [15:0]   rx_q16, tx_q16;
    logic [FW-1:0] rx_fl, tx_fl, acc_fl, vs_fl;
    logic [15:0]   tx_frames;
    logic          vs_q;
    assign tx_frames = stats.arp_tx + stats.icmp_tx + stats.udp_tx;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_q16 <= '0; tx_q16 <= '0; vs_q <= 1'b1;
            rx_fl <= '0; tx_fl <= '0; acc_fl <= '0; vs_fl <= '0;
        end else begin
            rx_q16 <= stats.rx_ok; tx_q16 <= tx_frames; vs_q <= VGA_VS;
            rx_fl  <= (rx_q16 != stats.rx_ok) ? FW'(FLASH_CYCLES) : (rx_fl  != '0 ? rx_fl  - 1'b1 : rx_fl);
            tx_fl  <= (tx_q16 != tx_frames)   ? FW'(FLASH_CYCLES) : (tx_fl  != '0 ? tx_fl  - 1'b1 : tx_fl);
            acc_fl <= r_push                  ? FW'(FLASH_CYCLES) : (acc_fl != '0 ? acc_fl - 1'b1 : acc_fl);
            vs_fl  <= (vs_q && !VGA_VS)       ? FW'(FLASH_CYCLES) : (vs_fl  != '0 ? vs_fl  - 1'b1 : vs_fl);
        end
    end
    assign LED = {octet, 3'b000, busy, vs_fl != 0, acc_fl != 0, tx_fl != 0, rx_fl != 0};

    // ---- 7-segment: eight hex digits -------------------------------------------------------------
    logic [31:0] shown;
    always_ff @(posedge eth_clk) begin
        if (bc[2])        shown <= n_cand;
        else if (sw_s[8]) shown <= {n_lost[15:0], n_repdrop[15:0]};
        else              shown <= {16'(n_acc0 + n_acc1 + n_acc2), rate};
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

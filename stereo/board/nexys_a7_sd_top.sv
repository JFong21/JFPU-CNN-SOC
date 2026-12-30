// Nexys A7-100T top for the stereo depth camera. The PC sends rectified left/right grey picture
// pairs over the 100 Mbit/s Ethernet port (stereo/host/sd_send.py: 320x240, one row of both
// pictures a datagram), and the board, with no CPU, works out every pixel's disparity (census +
// semi-global matching, 64 disparities) and shows the depth map on the VGA port, 640x480 at 60 Hz
// (stereo/rtl/sd_core.sv; protocol in stereo/README.md).
//
//   address   192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0; answers ping
//   video     UDP 28500, control/statistics UDP 28501
//   SW[15:14] view: 00 depth, 01 the left camera (grey), 10 side by side at 1x, 11 depth over grey
//   SW13      colours for half the disparities (2 x) - for far scenes
//   SW[12:11] smoothing preset (P1, P2): 00 (4, 32), 01 (8, 48), 10 (16, 120), 11 (2, 24)
//   SW10      median off            SW9   left-right check off (every pixel shown)
//   SW8       7-segment: 0 frames processed | shown in the last second, 1 rows lost | frames given up
//   BTNC      (held) 7-segment: the engine's clocks for the last frame
//   LED0/1    an Ethernet frame received / sent       LED2  a frame processed (blinks)
//   LED3      a row lost or a frame given up          LED4  the engine is working
//   LED15..8  the IP's last octet
//
// Clocking, reset and the PHY are netstack's board top's (netstack/board/nexys_a7_net_top.sv):
// one MMCM, everything on the 50 MHz RMII clock, the VGA pixel every other clock (25 MHz).
module nexys_a7_sd_top #(
    parameter int PHY_RST_CYCLES = 50_000,
    parameter int ARP_TIMEOUT    = 5_000_000,
    parameter int FLASH_CYCLES   = 2_500_000,
    parameter int SCAN_LOG2      = 16,
    parameter int SEC_CYCLES     = 50_000_000,   // one second (the frame rate counters)
    parameter int TIMEOUT        = 12_500_000    // an unfinished frame is given up after 0.25 s quiet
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

    // ---- the depth camera ---------------------------------------------------------------------------
    assign s_tsreq = 1'b0;
    logic        vin_valid, vin_sop, vin_newf, busy;
    /* verilator lint_off UNUSEDSIGNAL */
    logic        vin_news;               // (a new stream needs nothing special here)
    /* verilator lint_on UNUSEDSIGNAL */
    logic [7:0]  vin_data, vin_pair;
    logic [31:0] n_frames, n_rlost, n_rlate, n_proc, n_shown, n_abort, n_drop, last_cycles;
    logic [31:0] n_dgram, n_bad, n_late;
    logic [15:0] fps_proc, fps_shown;
    logic [31:0] stv [18];
    assign stv = '{n_frames, n_rlost, n_rlate, n_proc, n_shown, n_abort, n_drop, last_cycles, n_dgram, n_bad,
                   n_late, {16'd0, sw_s}, {fps_proc, fps_shown}, 32'd0, 32'd0, 32'd0, 32'd0, 32'd0};
    vs_udp #(.PORT (16'd28500), .CPORT (16'd28501), .MAGIC0 ("S"), .MAGIC1 ("D"), .NPAIR (240), .PBYTES (640),
             .PW (8)) u_udp (
        .clk (eth_clk), .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .rx_pend,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser,
        .vin_valid, .vin_data, .vin_sop, .vin_pair, .vin_newf, .vin_news,
        .stv, .n_dgram, .n_bad, .n_late
    );
    sd_core #(.TIMEOUT (TIMEOUT)) u_core (
        .clk (eth_clk), .rst_n, .vin_valid, .vin_data, .vin_sop, .vin_pair, .vin_newf,
        .view (sw_s[15:14]), .scale (sw_s[13]), .preset (sw_s[12:11]), .lr_on (!sw_s[9]), .med_on (!sw_s[10]),
        .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS),
        .n_frames, .n_rlost, .n_rlate, .n_proc, .n_shown, .n_abort, .n_drop, .last_cycles, .busy
    );
    logic [2:0] bc;                      // BTNC: two-flop synchronizer + the sampled value
    always_ff @(posedge eth_clk) bc <= {bc[1:0], BTNC};

    // ---- frames a second ----------------------------------------------------------------------------
    localparam int SW_ = $clog2(SEC_CYCLES + 1);
    logic [SW_-1:0] sec;
    logic [31:0]    p0, s0;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin sec <= '0; p0 <= '0; s0 <= '0; fps_proc <= '0; fps_shown <= '0; end
        else if (sec == SW_'(SEC_CYCLES - 1)) begin
            sec <= '0; p0 <= n_proc; s0 <= n_shown;
            fps_proc <= 16'(n_proc - p0); fps_shown <= 16'(n_shown - s0);
        end else sec <= sec + 1'b1;
    end

    // ---- LEDs ----------------------------------------------------------------------------------
    localparam int FW = $clog2(FLASH_CYCLES + 1);
    logic [15:0]   rx_q16, tx_q16;
    logic [31:0]   proc_q, lost_q;
    logic [FW-1:0] rx_fl, tx_fl, proc_fl, lost_fl;
    logic [15:0]   tx_frames;
    logic [31:0]   n_gone;
    assign tx_frames = stats.arp_tx + stats.icmp_tx + stats.udp_tx;
    assign n_gone    = n_rlost + n_abort;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_q16 <= '0; tx_q16 <= '0; proc_q <= '0; lost_q <= '0;
            rx_fl <= '0; tx_fl <= '0; proc_fl <= '0; lost_fl <= '0;
        end else begin
            rx_q16 <= stats.rx_ok; tx_q16 <= tx_frames; proc_q <= n_proc; lost_q <= n_gone;
            rx_fl   <= (rx_q16 != stats.rx_ok) ? FW'(FLASH_CYCLES) : (rx_fl   != '0 ? rx_fl   - 1'b1 : rx_fl);
            tx_fl   <= (tx_q16 != tx_frames)   ? FW'(FLASH_CYCLES) : (tx_fl   != '0 ? tx_fl   - 1'b1 : tx_fl);
            proc_fl <= (proc_q != n_proc)      ? FW'(FLASH_CYCLES) : (proc_fl != '0 ? proc_fl - 1'b1 : proc_fl);
            lost_fl <= (lost_q != n_gone)      ? FW'(FLASH_CYCLES) : (lost_fl != '0 ? lost_fl - 1'b1 : lost_fl);
        end
    end
    assign LED = {octet, 3'b000, busy, lost_fl != 0, proc_fl != 0, tx_fl != 0, rx_fl != 0};

    // ---- 7-segment: eight hex digits -------------------------------------------------------------
    logic [31:0] shown;
    always_ff @(posedge eth_clk) begin
        if (bc[2])       shown <= last_cycles;
        else if (sw_s[8]) shown <= {n_rlost[15:0], n_abort[15:0]};
        else             shown <= {fps_proc, fps_shown};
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

// Nexys A7-100T top for the JPEG video streamer: a camera (OV7670 on Pmods JC/JD) or a moving
// test picture, compressed to baseline JPEG in hardware and sent as RTP/JPEG (RFC 2435) over the
// 100 Mbit/s Ethernet port by the netstack UDP/IP stack. No CPU, no firmware. Any RTP/JPEG
// player shows it: jpeg/host/jpeg_view.py, or ffplay/VLC with jpeg/host/jpeg.sdp.
//
//   address   192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0; answers ping
//   video     to whoever subscribed (a "JS" datagram to UDP 5004, jpeg_ctl.sv), or with SW15 up
//             to 255.255.255.255:5004 (any player on the cable, no subscription)
//   source    set by the subscription, else by the switches: SW14 up camera 320x240 (~15 frames
//             a second), else the test picture, 320x240 with SW13 up, else 640x480 (30 a second)
//   quality   set by the subscription (1..99), 50 after reset
//   LED0/1    a frame received / sent      LED2  streaming          LED3  camera set up
//   LED4      camera frames (blinks)       LED5  a frame skipped    LED7..6  source (1 2 3)
//   LED15..8  the IP's last octet
//   7-segment two 16-bit counters, picked by SW[12:11]:
//             00 frames sent | datagrams sent         01 frames encoded | frames skipped
//             10 frames with stale strips | frames thrown away (nobody watching)
//             11 control commands | camera frames
//
// Clocking, reset and the PHY are netstack's board top's (netstack/board/nexys_a7_net_top.sv):
// one MMCM, everything on the 50 MHz RMII clock, the camera sampled on it too.
module nexys_a7_jpeg_top #(
    parameter int PHY_RST_CYCLES = 50_000,
    parameter int ARP_TIMEOUT    = 5_000_000,
    parameter int FLASH_CYCLES   = 2_500_000,
    parameter int SCAN_LOG2      = 16,
    parameter int FRAME_CYCLES   = 1_666_666,    // test picture: 30 frames a second
    parameter int SUB_TIMEOUT    = 500_000_000,  // a subscription lasts 10 s
    parameter int CAM_STEP       = 250,          // ov7670_init timing (smaller in simulation)
    parameter int CAM_WAIT       = 500_000,
    parameter int FIFO_DEPTH     = 16384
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
    // OV7670
    input  logic [7:0]  CAM_D,
    input  logic        CAM_PCLK,
    input  logic        CAM_HREF,
    input  logic        CAM_VSYNC,
    output logic        CAM_XCLK,
    output logic        CAM_SIOC,
    inout  wire         CAM_SIOD,
    output logic        CAM_RESET,
    output logic        CAM_PWDN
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
    logic [15:0] sw_m, sw_s;             // two-flop synchronizer (SW10..8 aren't used)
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
    /* verilator lint_off UNUSEDSIGNAL */
    logic [79:0]   m_tts, tx_ts;
    logic          tx_ts_v, tm_tvalid, tm_tlast;
    logic [7:0]    tm_tdata;
    tcp_rx_meta_t  tm_tuser;
    logic          ts_tready;
    logic [15:0]   tcp_rx, tcp_tx;
    /* verilator lint_on UNUSEDSIGNAL */
    net_stack #(.TCP_EN (0), .ARP_TIMEOUT (ARP_TIMEOUT)) u_net (
        .clk (eth_clk), .rst_n, .my_mac, .my_ip, .mc_ip (32'd0), .ts_now (80'd0),
        .rmii_crs_dv (ETH_CRSDV), .rmii_rxd (ETH_RXD), .rmii_tx_en (ETH_TXEN), .rmii_txd (ETH_TXD),
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .m_tts,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .s_tsreq (1'b0), .tx_ts_v, .tx_ts,
        .tm_tvalid, .tm_tready (1'b1), .tm_tdata, .tm_tlast, .tm_tuser,
        .ts_tvalid (1'b0), .ts_tready, .ts_tdata (8'd0), .ts_tlast (1'b0), .ts_tuser ('0),
        .stats, .tcp_rx, .tcp_tx, .rx_pend (),
        /* verilator lint_off PINCONNECTEMPTY */
        .rx_sof (), .rx_bv (), .rx_bd (), .rx_bn (), .rx_eof (), .rx_fcs_ok (), .rx_len ()   // (the ids/ sniffer's tap)
        /* verilator lint_on PINCONNECTEMPTY */
    );

    // ---- control: who watches, quality, source ---------------------------------------------------
    logic        en;
    logic [31:0] dip;
    logic [15:0] dport, n_cmds;
    logic [6:0]  q;
    logic [1:0]  src, src_eff;
    jpeg_ctl #(.TIMEOUT (SUB_TIMEOUT)) u_ctl (
        .clk (eth_clk), .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .bcast (sw_s[15]), .en, .dip, .dport, .q, .src, .n_cmds
    );
    always_ff @(posedge eth_clk) src_eff <= src != 2'd0 ? src : sw_s[14] ? 2'd3 : sw_s[13] ? 2'd2 : 2'd1;
    logic [5:0] w16;
    logic [4:0] h16;
    assign w16 = src_eff == 2'd1 ? 6'd40 : 6'd20;
    assign h16 = src_eff == 2'd1 ? 5'd30 : 5'd15;

    // ---- sources ----------------------------------------------------------------------------------
    logic        pv, ps, pl, cv, cs, cl, cam_done, siod_oe;
    logic [15:0] pd, cd, n_pat, n_cam;
    jpeg_pattern #(.FRAME_CYCLES (FRAME_CYCLES)) u_pat (
        .clk (eth_clk), .rst_n, .run (src_eff != 2'd3), .w16, .h16,
        .px_valid (pv), .px_sof (ps), .px_sol (pl), .px_data (pd), .n_frames (n_pat)
    );
    ov7670_init #(.STEP (CAM_STEP), .RST_WAIT (CAM_WAIT), .COM7_WAIT (CAM_WAIT)) u_init (
        .clk (eth_clk), .rst_n, .cam_rst_n (CAM_RESET), .cam_pwdn (CAM_PWDN), .sioc (CAM_SIOC),
        .siod_oe, .done (cam_done)
    );
    assign CAM_SIOD = siod_oe ? 1'b0 : 1'bz;
    jpeg_cam u_cam (
        .clk (eth_clk), .rst_n, .run (src_eff == 2'd3 && cam_done), .xclk_on (1'b1),
        .pclk (CAM_PCLK), .href (CAM_HREF), .vsync (CAM_VSYNC), .d (CAM_D), .xclk (CAM_XCLK),
        .px_valid (cv), .px_sof (cs), .px_sol (cl), .px_data (cd), .n_frames (n_cam)
    );
    logic        px_valid, px_sof, px_sol;
    logic [15:0] px_data;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin px_valid <= 1'b0; px_sof <= 1'b0; px_sol <= 1'b0; px_data <= '0; end
        else if (src_eff == 2'd3) begin px_valid <= cv; px_sof <= cs; px_sol <= cl; px_data <= cd; end
        else begin px_valid <= pv; px_sof <= ps; px_sol <= pl; px_data <= pd; end
    end

    // ---- encoder and packetizer --------------------------------------------------------------------
    logic        e_valid, e_ready, e_last, info_valid, info_ready, building;
    logic [7:0]  e_data;
    logic [31:0] info_ts, ts90k;
    logic [6:0]  info_q;
    logic [5:0]  info_w16;
    logic [4:0]  info_h16;
    logic [15:0] n_frames, n_skipped, n_stale, n_pkts, n_sent, n_quiet;
    jpeg_enc #(.MAX_W (640), .MAX_H (480)) u_enc (
        .clk (eth_clk), .rst_n, .cfg_w16 (w16), .cfg_h16 (h16), .cfg_q (q), .ts_in (ts90k),
        .px_valid, .px_sof, .px_sol, .px_data,
        .o_valid (e_valid), .o_ready (e_ready), .o_data (e_data), .o_last (e_last),
        .info_valid, .info_ready, .info_ts, .info_q, .info_w16, .info_h16,
        .n_frames, .n_skipped, .n_stale, .building
    );
    rtp_jpeg #(.DEPTH (FIFO_DEPTH)) u_rtp (
        .clk (eth_clk), .rst_n,
        .i_valid (e_valid), .i_ready (e_ready), .i_data (e_data), .i_last (e_last),
        .info_valid, .info_ready, .info_ts, .info_q, .info_w16, .info_h16, .ts90k,
        .en, .dip, .dport, .sport (16'd5004), .ssrc ({16'h4A50, 8'h00, octet}),
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser,
        .n_pkts, .n_sent, .n_quiet
    );

    // ---- LEDs ----------------------------------------------------------------------------------
    localparam int FW = $clog2(FLASH_CYCLES + 1);
    logic [15:0]   rx_q, tx_q, sk_q;
    logic [FW-1:0] rx_fl, tx_fl, sk_fl;
    logic [15:0]   tx_frames;
    assign tx_frames = stats.arp_tx + stats.icmp_tx + stats.udp_tx;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_q <= '0; tx_q <= '0; sk_q <= '0; rx_fl <= '0; tx_fl <= '0; sk_fl <= '0;
        end else begin
            rx_q <= stats.rx_ok; tx_q <= tx_frames; sk_q <= n_skipped;
            rx_fl <= (rx_q != stats.rx_ok) ? FW'(FLASH_CYCLES) : (rx_fl != '0 ? rx_fl - 1'b1 : rx_fl);
            tx_fl <= (tx_q != tx_frames)   ? FW'(FLASH_CYCLES) : (tx_fl != '0 ? tx_fl - 1'b1 : tx_fl);
            sk_fl <= (sk_q != n_skipped)   ? FW'(FLASH_CYCLES) : (sk_fl != '0 ? sk_fl - 1'b1 : sk_fl);
        end
    end
    assign LED = {octet, src_eff, sk_fl != 0, n_cam[2], cam_done, en, tx_fl != 0, rx_fl != 0};

    // ---- 7-segment: two counters as eight hex digits ----------------------------------------------
    logic [31:0] shown;
    always_ff @(posedge eth_clk) begin
        case (sw_s[12:11])
            2'd0:    shown <= {n_sent, n_pkts};
            2'd1:    shown <= {n_frames, n_skipped};
            2'd2:    shown <= {n_stale, n_quiet};
            default: shown <= {n_cmds, n_cam};
        endcase
    end
    /* verilator lint_off UNUSEDSIGNAL */
    logic [15:0] unused_cnt;
    assign unused_cnt = n_pat ^ {15'd0, building};
    /* verilator lint_on UNUSEDSIGNAL */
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

// Nexys A7-100T top for the hardware video stabilizer. The PC sends shaky video over the
// 100 Mbit/s Ethernet port (stab/host/vs_send.py: 320x240 frames, one line pair a datagram), and
// the board, with no CPU, finds how the camera moved between frames (corners, block matching,
// RANSAC), smooths the camera's path, and shows each frame warped to cancel the shake on the VGA
// port: 640x480 at 60 Hz, 12-bit colour (stab/rtl/vs_core.sv; protocol in stab/README.md).
//
//   address   192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0; answers ping
//   video     UDP 28300, control/statistics UDP 28301
//   SW[9:8]   smoothing: 00 alpha 1/16 (default), 01 1/8 (lighter), 10 1/32 (stronger), 11 1/4
//   SW10      stabilization off (the frame as it came, still cropped)
//   SW11      no crop zoom (shows the moving black edges)
//   SW[15:14] layout: 00 stabilized, 01 original (both doubled to 640x480),
//             1x: original (left) and stabilized (right) side by side
//   BTNU      video source: Ethernet (at power-up) or an OV7670 camera on Pmods JC/JD
//             (stab/rtl/vs_cam.sv; same pins as the JPEG streamer); LED7 lit = camera
//   LED0/1    an Ethernet frame received / sent       LED2  a frame processed (blinks)
//   LED3      a frame with no motion found (blinks)   LED4  a line pair lost or a frame dropped
//   LED5      the estimator is working                LED6  stabilization on
//   LED7      the camera is the source
//   LED15..8  the IP's last octet
//   7-segment picked by SW[13:12]:  00 frames processed | shown (16 bits each)
//             01 correction x | y (1/16 pixel, signed)  10 pairs lost | frames dropped
//             11 the estimator's clocks for the last frame
//
// Clocking, reset and the PHY are netstack's board top's (netstack/board/nexys_a7_net_top.sv):
// one MMCM, everything on the 50 MHz RMII clock, the VGA pixel every other clock (25 MHz).
module nexys_a7_vs_top #(
    parameter int PHY_RST_CYCLES = 50_000,
    parameter int ARP_TIMEOUT    = 5_000_000,
    parameter int FLASH_CYCLES   = 2_500_000,
    parameter int SCAN_LOG2      = 16,
    parameter int CAM_STEP       = 250,          // ov7670_init timing (smaller in simulation)
    parameter int CAM_WAIT       = 500_000,
    parameter int BTN_LOG2       = 16            // button sampled every 2^BTN_LOG2 clocks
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
    input  logic        BTNU,
    // OV7670 camera (Pmods JC/JD)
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
        .stats, .tcp_rx, .tcp_tx, .rx_pend,
        /* verilator lint_off PINCONNECTEMPTY */
        .rx_sof (), .rx_bv (), .rx_bd (), .rx_bn (), .rx_eof (), .rx_fcs_ok (), .rx_len ()   // (the ids/ sniffer's tap)
        /* verilator lint_on PINCONNECTEMPTY */
    );

    // ---- the stabilizer --------------------------------------------------------------------------
    assign s_tsreq = 1'b0;
    logic        vin_valid, vin_sop, vin_newf, vin_news, busy;
    logic [7:0]  vin_data;
    logic [6:0]  vin_pair;
    logic        ev_valid, ev_sop, ev_newf, ev_news, cv_valid, cv_sop, cv_newf, cv_news;
    logic [7:0]  ev_data, cv_data;
    logic [6:0]  ev_pair, cv_pair;
    logic [31:0] n_frames, n_fdrop, n_plost, n_proc, n_shown, n_skip, n_nofit, last_cycles, shown_id;
    logic [31:0] n_dgram, n_bad, n_late;
    vs_pkg::corr_t last_motion, last_corr;
    logic [5:0]  last_match, last_inl, last_feat;
    logic [31:0] stv [18];
    assign stv = '{n_frames, n_fdrop, n_plost, n_proc, n_shown, n_skip, n_nofit, n_dgram, n_bad, n_late,
                   {last_motion.tx, last_motion.ty}, {last_motion.r, last_motion.z},
                   {last_corr.tx, last_corr.ty}, {last_corr.r, last_corr.z},
                   {2'd0, last_match, 2'd0, last_inl, 2'd0, last_feat, 8'd0}, last_cycles, shown_id,
                   {16'd0, sw_s}};
    vs_udp u_udp (
        .clk (eth_clk), .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .rx_pend,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser,
        .vin_valid (ev_valid), .vin_data (ev_data), .vin_sop (ev_sop), .vin_pair (ev_pair),
        .vin_newf (ev_newf), .vin_news (ev_news),
        .stv, .n_dgram, .n_bad, .n_late
    );

    // ---- the camera ------------------------------------------------------------------------------
    logic        cam_done, siod_oe, px_valid, px_sof, px_sol, use_cam;
    logic [15:0] px_data, n_camf;
    logic [31:0] n_cpairs, n_cbusy;
    ov7670_init #(.STEP (CAM_STEP), .RST_WAIT (CAM_WAIT), .COM7_WAIT (CAM_WAIT)) u_init (
        .clk (eth_clk), .rst_n, .cam_rst_n (CAM_RESET), .cam_pwdn (CAM_PWDN), .sioc (CAM_SIOC),
        .siod_oe, .done (cam_done)
    );
    assign CAM_SIOD = siod_oe ? 1'b0 : 1'bz;
    jpeg_cam u_cam (
        .clk (eth_clk), .rst_n, .run (use_cam && cam_done), .xclk_on (1'b1),
        .pclk (CAM_PCLK), .href (CAM_HREF), .vsync (CAM_VSYNC), .d (CAM_D), .xclk (CAM_XCLK),
        .px_valid, .px_sof, .px_sol, .px_data, .n_frames (n_camf)
    );
    vs_cam u_vcam (
        .clk (eth_clk), .rst_n, .run (use_cam && cam_done), .px_valid, .px_sof, .px_sol, .px_data,
        .vin_valid (cv_valid), .vin_data (cv_data), .vin_sop (cv_sop), .vin_pair (cv_pair),
        .vin_newf (cv_newf), .vin_news (cv_news), .n_pairs (n_cpairs), .n_busy (n_cbusy)
    );

    // ---- the source: BTNU toggles it, and the switch happens between line pairs (vs_in wants a
    // started pair whole) ----------------------------------------------------------------------------
    logic [BTN_LOG2-1:0] btn_t;
    logic [2:0]  btn_s;
    logic        want_cam;
    logic [9:0]  pb;                     // bytes of the selected source's pair still to come
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin btn_t <= '0; btn_s <= '0; want_cam <= 1'b0; use_cam <= 1'b0; pb <= '0; end
        else begin
            btn_t <= btn_t + 1'b1;
            if (btn_t == '0) begin
                btn_s <= {btn_s[1:0], BTNU};
                if (btn_s[1] && !btn_s[2]) want_cam <= !want_cam;
            end
            if (vin_valid) pb <= vin_sop ? 10'd959 : (pb != 0 ? pb - 1'b1 : pb);
            if (pb == 0 && !(vin_valid && vin_sop)) use_cam <= want_cam;
        end
    end
    always_comb begin
        if (use_cam) begin
            vin_valid = cv_valid; vin_data = cv_data; vin_sop = cv_sop; vin_pair = cv_pair;
            vin_newf = cv_newf; vin_news = cv_news;
        end else begin
            vin_valid = ev_valid; vin_data = ev_data; vin_sop = ev_sop; vin_pair = ev_pair;
            vin_newf = ev_newf; vin_news = ev_news;
        end
    end
    vs_core u_core (
        .clk (eth_clk), .rst_n, .vin_valid, .vin_data, .vin_sop, .vin_pair, .vin_newf, .vin_news,
        .ash_sel (sw_s[9:8]), .bypass (sw_s[10]), .zoom (!sw_s[11]), .layout (sw_s[15:14]),
        .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS),
        .n_frames, .n_fdrop, .n_plost, .n_proc, .n_shown, .n_skip, .n_nofit,
        .last_motion, .last_corr, .last_match, .last_inl, .last_feat, .last_cycles, .shown_id, .busy
    );

    // ---- LEDs ----------------------------------------------------------------------------------
    localparam int FW = $clog2(FLASH_CYCLES + 1);
    logic [15:0]   rx_q16, tx_q16;
    logic [31:0]   proc_q, nofit_q, lost_q;
    logic [FW-1:0] rx_fl, tx_fl, proc_fl, nofit_fl, lost_fl;
    logic [15:0]   tx_frames;
    logic [31:0]   n_gone;
    assign tx_frames = stats.arp_tx + stats.icmp_tx + stats.udp_tx;
    assign n_gone    = n_plost + n_fdrop;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_q16 <= '0; tx_q16 <= '0; proc_q <= '0; nofit_q <= '0; lost_q <= '0;
            rx_fl <= '0; tx_fl <= '0; proc_fl <= '0; nofit_fl <= '0; lost_fl <= '0;
        end else begin
            rx_q16 <= stats.rx_ok; tx_q16 <= tx_frames; proc_q <= n_proc; nofit_q <= n_nofit; lost_q <= n_gone;
            rx_fl    <= (rx_q16 != stats.rx_ok) ? FW'(FLASH_CYCLES) : (rx_fl    != '0 ? rx_fl    - 1'b1 : rx_fl);
            tx_fl    <= (tx_q16 != tx_frames)   ? FW'(FLASH_CYCLES) : (tx_fl    != '0 ? tx_fl    - 1'b1 : tx_fl);
            proc_fl  <= (proc_q != n_proc)      ? FW'(FLASH_CYCLES) : (proc_fl  != '0 ? proc_fl  - 1'b1 : proc_fl);
            nofit_fl <= (nofit_q != n_nofit)    ? FW'(FLASH_CYCLES) : (nofit_fl != '0 ? nofit_fl - 1'b1 : nofit_fl);
            lost_fl  <= (lost_q != n_gone)      ? FW'(FLASH_CYCLES) : (lost_fl  != '0 ? lost_fl  - 1'b1 : lost_fl);
        end
    end
    assign LED = {octet, use_cam, !sw_s[10], busy, lost_fl != 0, nofit_fl != 0, proc_fl != 0, tx_fl != 0, rx_fl != 0};

    // ---- 7-segment: eight hex digits -------------------------------------------------------------
    logic [31:0] shown;
    always_ff @(posedge eth_clk) begin
        case (sw_s[13:12])
            2'd0:    shown <= {n_proc[15:0], n_shown[15:0]};
            2'd1:    shown <= {last_corr.tx, last_corr.ty};
            2'd2:    shown <= {n_plost[15:0], n_fdrop[15:0]};
            default: shown <= last_cycles;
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

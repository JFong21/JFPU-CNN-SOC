// Nexys A7-100T top for the song recognizer. Songs' fingerprints are loaded from the PC over the
// 100 Mbit/s Ethernet port (songid/host/si_host.py); then either the PC sends clips of audio over
// Ethernet, or the board listens with its own PDM microphone (SW15), and the recognizer, with no
// CPU, finds the song by landmark hashes and an offset vote (songid/rtl/si_core.sv, protocol in
// songid/README.md). VGA 640x480 at 60 Hz: the spectrogram with its peaks, the votes, the title.
//
//   address   192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0; answers ping
//   UDP 29000 everything (si_udp.sv)
//   SW15      source: 0 Ethernet clips, 1 the microphone (clips of win frames, default ~10 s)
//   SW14      the microphone half: 0 = the low clock half (the board's wiring), 1 = the high half
//   SW8       7-segment: 0 last result (song, votes, clips), 1 microphone samples | overruns
//   LED7..0   microphone level (bit length of the loudest sample of each 256, as a bar)
//   LED8/9    an Ethernet frame received / sent      LED10  the engine is working
//   LED11     the last clip matched                  LED15..12 the matched song's number (low 4 bits)
//
// Clocking, reset and the PHY are netstack's board top's (netstack/board/nexys_a7_net_top.sv):
// one MMCM, everything on the 50 MHz RMII clock, the VGA pixel every other clock (25 MHz), the
// microphone clock 50 / 32 = 1.5625 MHz.
module nexys_a7_si_top #(
    parameter int PHY_RST_CYCLES = 50_000,
    parameter int ARP_TIMEOUT    = 5_000_000,
    parameter int FLASH_CYCLES   = 2_500_000,
    parameter int SCAN_LOG2      = 16,
    parameter     TW_INIT        = "sp_twiddle.hex",
    parameter     COEF_INIT      = "fir_coef.hex"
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
    // PDM microphone
    output logic        M_CLK,
    input  logic        M_DATA,
    output logic        M_LRSEL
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

    // ---- the recognizer ---------------------------------------------------------------------------
    import si_pkg::*;
    assign s_tsreq = 1'b0;
    logic          pix_en;
    always_ff @(posedge eth_clk or negedge rst_n)
        if (!rst_n) pix_en <= 1'b0;
        else        pix_en <= !pix_en;
    logic          in_v, in_rdy, cut_v, cut_rep, cut_rdy, lw_we, res_v, res_rep, busy;
    logic signed [15:0] in_x;
    logic [15:0]   cut_seq, lw_addr, res_seq, level;
    logic [1:0]    lw_region;
    logic [22:0]   lw_data;
    cfg_t          cfg;
    res_t          res, last;
    logic          any;
    logic [31:0]   n_dgram, n_bad, n_samp, n_rep, n_drop, n_lw, n_mic, n_over, n_clips, n_match, n_frames, n_pairs;
    logic [31:0]   stv [16];
    assign stv = '{n_dgram, n_bad, n_samp, n_mic, n_over, n_clips, n_match, n_frames, n_pairs, n_rep, n_drop, n_lw,
                   last.cycles, {7'd0, cfg.thr, cfg.minv, cfg.margin}, {16'd0, sw_s},
                   {stats.rx_drop, stats.rx_bad}};
    si_udp u_udp (
        .clk (eth_clk), .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .rx_pend,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .mic (sw_s[15]),
        .in_v, .in_x, .in_rdy, .cut_v, .cut_rep, .cut_seq, .cut_rdy, .lw_we, .lw_region, .lw_addr, .lw_data, .cfg,
        .res_v, .res_rep, .res_seq, .res, .stv, .n_dgram, .n_bad, .n_samp, .n_rep, .n_drop, .n_lw
    );
    si_core #(.TW_INIT (TW_INIT), .COEF_INIT (COEF_INIT)) u_core (
        .clk (eth_clk), .rst_n, .pix_en, .mic_sel (sw_s[15]), .mic_ch (!sw_s[14]), .pdm_clk (M_CLK),
        .pdm_dat (M_DATA), .cfg, .u_in_v (in_v), .u_in_x (in_x), .u_in_rdy (in_rdy), .u_cut_v (cut_v),
        .u_cut_rep (cut_rep), .u_cut_seq (cut_seq), .u_cut_rdy (cut_rdy), .lw_we, .lw_region, .lw_addr, .lw_data,
        .res_v, .res_rep, .res_seq, .res, .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS),
        .vga_vs (VGA_VS), .level, .n_mic, .n_over, .n_clips, .n_match, .n_frames, .n_pairs, .busy
    );
    assign M_LRSEL = 1'b0;
    always_ff @(posedge eth_clk or negedge rst_n)
        if (!rst_n)     begin last <= '0; any <= 1'b0; end
        else if (res_v) begin last <= res; any <= 1'b1; end

    // ---- LEDs ----------------------------------------------------------------------------------
    localparam int FW = $clog2(FLASH_CYCLES + 1);
    logic [15:0]   rx_q16, tx_q16;
    logic [FW-1:0] rx_fl, tx_fl;
    logic [15:0]   tx_frames;
    assign tx_frames = stats.arp_tx + stats.icmp_tx + stats.udp_tx;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_q16 <= '0; tx_q16 <= '0; rx_fl <= '0; tx_fl <= '0;
        end else begin
            rx_q16 <= stats.rx_ok; tx_q16 <= tx_frames;
            rx_fl <= (rx_q16 != stats.rx_ok) ? FW'(FLASH_CYCLES) : (rx_fl != '0 ? rx_fl - 1'b1 : rx_fl);
            tx_fl <= (tx_q16 != tx_frames)   ? FW'(FLASH_CYCLES) : (tx_fl != '0 ? tx_fl - 1'b1 : tx_fl);
        end
    end
    logic [7:0] bar;
    always_ff @(posedge eth_clk)
        for (int i = 0; i < 8; i++) bar[i] <= level > 16'((1 << (2 * i + 1)) - 1);
    assign LED = {last.s1[3:0], any && last.match, busy, tx_fl != 0, rx_fl != 0, bar};

    // ---- 7-segment: eight hex digits -------------------------------------------------------------
    logic [31:0] shown;
    always_ff @(posedge eth_clk) begin
        if (sw_s[8]) shown <= {n_mic[15:0], n_over[15:0]};
        else         shown <= {(any && last.match) ? {3'd0, last.s1} : 8'hFF, last.c1, n_clips[15:0]};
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

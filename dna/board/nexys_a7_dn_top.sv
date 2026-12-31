// Nexys A7-100T top for the DNA search engine. The PC loads a reference sequence (up to 2^20
// bases) and sends short reads over the 100 Mbit/s Ethernet port (dna/host/dn_host.py); the board,
// with no CPU, finds each read's best local alignment (Smith-Waterman with affine gaps, a 128-cell
// systolic array, both strands), answers with the score, the place and the alignment, and shows
// the hits along the reference and the last alignment on the VGA port, 640x480 at 60 Hz
// (dna/rtl/dn_core.sv; protocol in dna/README.md).
//
//   address   192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0; answers ping
//   requests  UDP 28700 (reference, length, queries, statistics); answers from 28700
//   SW8       7-segment: 0 queries | good hits, 1 the last query's engine clocks
//   BTNC      (held) 7-segment: the last score
//   LED0/1    an Ethernet frame received / sent       LED2  a query answered (blinks)
//   LED3      a good hit (blinks)                     LED4  the engine is working
//   LED15..8  the IP's last octet
//
// Clocks: one MMCM. The stack and the RMII pins run on 50 MHz (netstack's board top,
// netstack/board/nexys_a7_net_top.sv); the engine, its memories and the VGA on 100 MHz. dn_udp
// crosses between them.
module nexys_a7_dn_top #(
    parameter int PHY_RST_CYCLES = 50_000,
    parameter int ARP_TIMEOUT    = 5_000_000,
    parameter int FLASH_CYCLES   = 2_500_000,
    parameter int SCAN_LOG2      = 16,
    parameter int SEC_CYCLES     = 100_000_000,  // one second of the engine clock
    parameter int REF_AW         = 20            // reference capacity: 2^REF_AW bases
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
    logic clkfb, eng_m, eth_m, ref_m, eng_clk, eth_clk, ref_g, locked;
`ifdef OSS_EST
    // the open-source estimate (study/timing) has no MMCM model: the pin clock stands in for
    // both clocks, and the estimate's period is 10 ns (the stack's paths are judged at 100 MHz too)
    assign {clkfb, eng_m, eth_m, ref_m, ref_g} = '0;
    assign eth_clk = CLK100MHZ;
    assign eng_clk = CLK100MHZ;
    assign locked = 1'b1;
    assign ETH_REFCLK = 1'b0;
`else
    MMCME2_BASE #(
        .CLKIN1_PERIOD    (10.0),
        .CLKFBOUT_MULT_F  (10.0),            // VCO 1000 MHz
        .DIVCLK_DIVIDE    (1),
        .CLKOUT0_DIVIDE_F (10.0),            // 100 MHz: the engine
        .CLKOUT1_DIVIDE   (20),              // 50 MHz: the logic and the RMII pins
        .CLKOUT2_DIVIDE   (20),              // 50 MHz: the PHY's REF_CLK, 3 ns early
        .CLKOUT2_PHASE    (306.0)
    ) u_mmcm (
        .CLKIN1   (CLK100MHZ),
        .CLKFBIN  (clkfb),
        .CLKFBOUT (clkfb),
        .CLKOUT0  (eng_m),
        .CLKOUT1  (eth_m),
        .CLKOUT2  (ref_m),
        .LOCKED   (locked),
        .RST      (1'b0),
        .PWRDWN   (1'b0),
        .CLKFBOUTB(), .CLKOUT0B(), .CLKOUT1B(), .CLKOUT2B(), .CLKOUT3(), .CLKOUT3B(),
        .CLKOUT4(), .CLKOUT5(), .CLKOUT6()
    );
    BUFG u_bufg_eth (.I (eth_m), .O (eth_clk));
    BUFG u_bufg_eng (.I (eng_m), .O (eng_clk));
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
    // the engine's reset: the same, on its own clock (both domains reset together)
    logic [3:0] arst_sr;
    logic       arst_n;
    always_ff @(posedge eng_clk or negedge locked) begin
        if (!locked)          arst_sr <= '0;
        else if (!CPU_RESETN) arst_sr <= '0;
        else                  arst_sr <= {arst_sr[2:0], 1'b1};
    end
    assign arst_n = arst_sr[3];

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

    // ---- the engine ------------------------------------------------------------------------------
    assign s_tsreq = 1'b0;
    logic        r_valid, r_pop, w_push, w_full, done_t, busy;
    logic [9:0]  r_data;
    logic [8:0]  w_data;
    logic [31:0] a_wait, a_stack, n_query, n_good, last_clocks;
    logic [11:0] last_score;
    dn_udp u_udp (
        .eclk (eth_clk), .e_rst_n (rst_n), .aclk (eng_clk), .a_rst_n (arst_n),
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser,
        .st_drop (stats.rx_drop), .st_bad (stats.rx_bad),
        .r_valid, .r_data, .r_pop, .w_push, .w_data, .w_full, .done_t, .a_wait, .a_stack
    );
    /* verilator lint_off UNUSEDSIGNAL */
    logic dbg_rx_pend;
    assign dbg_rx_pend = rx_pend;                 // (dn_udp sends whenever a whole answer is ready)
    /* verilator lint_on UNUSEDSIGNAL */
    dn_core #(.REF_AW (REF_AW), .SEC_CYCLES (SEC_CYCLES)) u_core (
        .clk (eng_clk), .rst_n (arst_n), .r_valid, .r_data, .r_pop, .w_push, .w_data, .w_full, .done_t,
        .ext_wait (a_wait), .ext_stack (a_stack),
        .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS),
        .busy, .n_query, .n_good, .last_clocks, .last_score
    );

    // ---- LEDs: the frames on the stack's clock, the engine's on its own ------------------------------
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
    localparam int AW2 = $clog2(2 * FLASH_CYCLES + 1);
    logic [31:0]    q_q, g_q;
    logic [AW2-1:0] q_fl, g_fl;
    logic [2:0]     bc;                      // BTNC: two-flop synchronizer + the sampled value
    logic [1:0]     s8;                      // SW8, the same
    always_ff @(posedge eng_clk or negedge arst_n) begin
        if (!arst_n) begin
            q_q <= '0; g_q <= '0; q_fl <= '0; g_fl <= '0; bc <= '0; s8 <= '0;
        end else begin
            bc <= {bc[1:0], BTNC}; s8 <= {s8[0], SW[8]};
            q_q <= n_query; g_q <= n_good;
            q_fl <= (q_q != n_query) ? AW2'(2 * FLASH_CYCLES) : (q_fl != '0 ? q_fl - 1'b1 : q_fl);
            g_fl <= (g_q != n_good)  ? AW2'(2 * FLASH_CYCLES) : (g_fl != '0 ? g_fl - 1'b1 : g_fl);
        end
    end
    assign LED = {octet, 3'b000, busy, g_fl != 0, q_fl != 0, tx_fl != 0, rx_fl != 0};

    // ---- 7-segment: eight hex digits (engine clock) ------------------------------------------------
    logic [31:0] shown;
    always_ff @(posedge eng_clk) begin
        if (bc[2])      shown <= {20'd0, last_score};
        else if (s8[1]) shown <= last_clocks;
        else            shown <= {n_query[15:0], n_good[15:0]};
    end
    logic [SCAN_LOG2+3:0] scan;          // a digit every 2^(SCAN_LOG2+1) clocks: ~95 Hz for all eight at 16
    always_ff @(posedge eng_clk or negedge arst_n)
        if (!arst_n) scan <= '0;
        else         scan <= scan + 1'b1;
    logic [2:0] dig;
    logic [3:0] nib;
    logic [6:0] seg;                     // gfedcba, 1 = lit
    assign dig = scan[SCAN_LOG2+3:SCAN_LOG2+1];
    assign nib = shown[4*dig +: 4];
    always_comb begin
        case (nib)
            4'h0: seg = 7'b0111111; 4'h1: seg = 7'b0000110; 4'h2: seg = 7'b1011011; 4'h3: seg = 7'b1001111;
            4'h4: seg = 7'b1100110; 4'h5: seg = 7'b1101101; 4'h6: seg = 7'b1111101; 4'h7: seg = 7'b0000111;
            4'h8: seg = 7'b1111111; 4'h9: seg = 7'b1101111; 4'hA: seg = 7'b1110111; 4'hB: seg = 7'b1111100;
            4'hC: seg = 7'b0111001; 4'hD: seg = 7'b1011110; 4'hE: seg = 7'b1111001; default: seg = 7'b1110001;
        endcase
    end
    always_ff @(posedge eng_clk) begin
        {CG, CF, CE, CD, CC, CB, CA} <= ~seg;            // the segments are active low
        DP <= 1'b1;
        AN <= ~(8'd1 << dig);                             // and so are the digit enables
    end
endmodule

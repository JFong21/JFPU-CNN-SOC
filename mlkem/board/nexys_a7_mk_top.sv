// Nexys A7-100T top for ML-KEM (FIPS 203) in hardware: key generation, encapsulation and
// decapsulation in RTL with no CPU (mlkem/rtl/mk_engine.sv), served to a PC over the 100 Mbit/s
// Ethernet port (UDP 28910, mlkem/rtl/mk_udp.sv; protocol in mlkem/README.md), a self-checking
// bench loop, and a status and speed screen on the VGA port, 640x480 at 60 Hz.
//
//   address   192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0; answers ping
//   SW15      test mode: the PC may supply the seeds (d, z, m) and read the TRNG's raw bits
//   SW14      the bench (keygen -> encaps -> decaps -> same key?) runs; SW13:12 its set
//             (0 ML-KEM-512, 1 768, 2 1024, 3 all three in turn)
//   SW10      7-segment: 0 bench passes, 1 the last job's clocks
//   LED0/1    an Ethernet frame received / sent       LED2  a job done (blinks)
//   LED3      TRNG ok       LED4  the engine is busy  LED5  test mode
//   LED6      the bench is on                         LED7  TRNG failed (a health test)
//   LED15..8  the IP's last octet
//
// Clocking, reset and the PHY are netstack's board top's (netstack/board/nexys_a7_net_top.sv):
// one MMCM, everything on the 50 MHz RMII clock, the VGA pixel every other clock (25 MHz).
module nexys_a7_mk_top #(
    parameter int PHY_RST_CYCLES = 50_000,
    parameter int ARP_TIMEOUT    = 5_000_000,
    parameter int FLASH_CYCLES   = 2_500_000,
    parameter int SCAN_LOG2      = 16,
    parameter int SEC_CYCLES     = 50_000_000,   // one second (jobs per second)
    parameter int TRNG_DIV       = 4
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
    input  logic        BTNC             // (unused)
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
    logic [3:0] rst_sr = 4'd0;      // the FPGA powers up with it clear (sim too)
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

    // ---- ML-KEM ----------------------------------------------------------------------------------------
    assign s_tsreq = 1'b0;
    wire test_mode = sw_s[15];
    logic        na_req, na_gnt, n_we, j_go, j_det, j_done, bench_on, bench_off, bench, key_v;
    logic        trng_ok, trng_fail, busy;
    logic [1:0]  j_ps, key_ps, trng_why, last_ps;
    logic [2:0]  j_job, last_job;
    logic [3:0]  j_status, last_st;
    logic [11:0] j_len, out_len;
    logic [13:0] n_addr;
    logic [7:0]  n_wdata, n_rdata, t_addr, t_data;
    logic [15:0] trng_ones;
    logic [15:0] rate [3][3];
    logic [31:0] j_cyc, cnt [3][3], last [3][3];
    logic [31:0] n_jobs, n_err, n_ekbad, n_dkbad, n_pass, n_fail, trng_bits, last_cyc, n_req, n_bad, n_drop;
    logic [31:0] stv [64];
    always_comb begin
        stv[0] = n_req; stv[1] = n_bad; stv[2] = n_drop; stv[3] = n_jobs; stv[4] = n_err; stv[5] = n_ekbad;
        stv[6] = n_dkbad; stv[7] = n_pass; stv[8] = n_fail; stv[9] = trng_bits;
        stv[10] = {trng_ok, trng_fail, trng_why, 12'd0, trng_ones};
        stv[11] = {key_v, 13'd0, key_ps, 4'd0, last_st, 1'b0, last_job, 2'd0, last_ps};
        stv[12] = {bench, busy, 14'd0, sw_s};
        stv[13] = last_cyc;
        for (int s = 0; s < 3; s++) for (int k = 0; k < 3; k++) begin
            stv[14 + 3 * s + k] = cnt[s][k];
            stv[23 + 3 * s + k] = last[s][k];
            stv[32 + 3 * s + k] = 32'(rate[s][k]);
        end
        for (int i = 41; i < 64; i++) stv[i] = 32'd0;
    end
    mk_udp u_udp (
        .clk (eth_clk), .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser,
        .na_req, .na_gnt, .n_we, .n_addr, .n_wdata, .n_rdata, .t_addr, .t_data,
        .j_go, .j_ps, .j_job, .j_det, .j_done, .j_status, .j_len, .j_cyc, .out_len, .test_mode, .trng_fail, .trng_bits,
        .bench_on, .bench_off, .stv, .n_req, .n_bad, .n_drop
    );
    mk_core #(.SEC_CYCLES (SEC_CYCLES), .TRNG_DIV (TRNG_DIV)) u_core (
        .clk (eth_clk), .rst_n, .test_mode, .bench_sw (sw_s[14]), .bench_set (sw_s[13:12]),
        .na_req, .na_gnt, .n_we, .n_addr, .n_wdata, .n_rdata, .t_addr, .t_data,
        .j_go, .j_ps, .j_job, .j_det, .j_done, .j_status, .j_len, .j_cyc, .out_len,
        .bench_on, .bench_off, .bench, .cnt, .last, .rate,
        .n_jobs, .n_err, .n_ekbad, .n_dkbad, .n_pass, .n_fail, .key_v, .key_ps,
        .last_job, .last_ps, .last_st, .last_cyc, .trng_ok, .trng_fail, .trng_why, .trng_bits, .trng_ones, .busy
    );

    // ---- the screen ------------------------------------------------------------------------------------
    logic [31:0] vals [46];
    always_ff @(posedge eth_clk) begin
        vals[0] <= {31'd0, test_mode};
        vals[1] <= trng_fail ? 32'(trng_why == 2'd1 ? 2 : trng_why == 2'd2 ? 3 : 4) : {31'd0, trng_ok};
        vals[2] <= {31'd0, bench};
        for (int s = 0; s < 3; s++) for (int k = 0; k < 3; k++) begin
            vals[3 + 3 * s + k]  <= last[s][k];
            vals[12 + 3 * s + k] <= 32'(rate[s][k]);
            vals[21 + 3 * s + k] <= cnt[s][k];
        end
        vals[30] <= n_jobs; vals[31] <= n_err; vals[32] <= n_ekbad; vals[33] <= n_dkbad;
        vals[34] <= key_v ? 32'(key_ps) + 32'd1 : 32'd0;
        vals[35] <= n_pass; vals[36] <= n_fail; vals[37] <= trng_bits; vals[38] <= 32'(trng_ones);
        vals[39] <= (n_jobs == 0 && n_pass == 0 && n_fail == 0) ? 32'd6 : 32'(last_job);
        vals[40] <= (n_jobs == 0 && n_pass == 0 && n_fail == 0) ? 32'd3 : 32'(last_ps);
        vals[41] <= (n_jobs == 0 && n_pass == 0 && n_fail == 0) ? 32'd9 : 32'(last_st);
        vals[42] <= last_cyc; vals[43] <= n_req; vals[44] <= n_drop; vals[45] <= 32'(octet);
    end
    logic        tw_we, pix_en;
    logic [11:0] tw_addr;
    logic [8:0]  tw_data;
    mk_text u_text (.clk (eth_clk), .rst_n, .vals, .tw_we, .tw_addr, .tw_data);
    always_ff @(posedge eth_clk or negedge rst_n)
        if (!rst_n) pix_en <= 1'b0;
        else        pix_en <= !pix_en;
    mk_vga u_vga (
        .clk (eth_clk), .rst_n, .pix_en, .tw_we, .tw_addr, .tw_data,
        .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS)
    );

    // ---- LEDs ----------------------------------------------------------------------------------
    localparam int FW = $clog2(FLASH_CYCLES + 1);
    logic [15:0]   rx_q16, tx_q16;
    logic [31:0]   job_q;
    logic [FW-1:0] rx_fl, tx_fl, job_fl;
    logic [15:0]   tx_frames;
    wire  [31:0]   jobs_all = n_jobs + n_pass + n_fail;
    assign tx_frames = stats.arp_tx + stats.icmp_tx + stats.udp_tx;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_q16 <= '0; tx_q16 <= '0; job_q <= '0;
            rx_fl <= '0; tx_fl <= '0; job_fl <= '0;
        end else begin
            rx_q16 <= stats.rx_ok; tx_q16 <= tx_frames; job_q <= jobs_all;
            rx_fl  <= (rx_q16 != stats.rx_ok) ? FW'(FLASH_CYCLES) : (rx_fl  != '0 ? rx_fl  - 1'b1 : rx_fl);
            tx_fl  <= (tx_q16 != tx_frames)   ? FW'(FLASH_CYCLES) : (tx_fl  != '0 ? tx_fl  - 1'b1 : tx_fl);
            job_fl <= (job_q != jobs_all)     ? FW'(FLASH_CYCLES) : (job_fl != '0 ? job_fl - 1'b1 : job_fl);
        end
    end
    assign LED = {octet, trng_fail, bench, test_mode, busy, trng_ok, job_fl != 0, tx_fl != 0, rx_fl != 0};

    // ---- 7-segment: eight hex digits -------------------------------------------------------------
    logic [31:0] shown;
    always_ff @(posedge eth_clk) shown <= sw_s[10] ? last_cyc : n_pass;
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

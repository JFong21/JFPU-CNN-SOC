// Nexys A7-100T top for the hardware memcached server (guide 76): memcached's text protocol over
// UDP port 11211 on the 100 Mbit/s Ethernet port, keys and values in the board's 128 MB DDR2, and
// no CPU anywhere. Any memcached client that speaks UDP (libmemcached's memccp/memcslap -U,
// pymemcache-style raw frames, kvs/host/kv_client.py) talks to it like to a memcached server.
//
//   address   192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0; answers ping
//   LED0/1    a frame received / sent          LED2  DDR2 calibrated and the index cleared
//   LED3      a request answered (blinks)      LED4  an eviction (blinks)
//   LED15..8  the IP's last octet
//   7-segment picked by SW[12:11]:
//             00 requests | datagrams sent (16 bits each)     01 items stored
//             10 get hits | get misses (16 bits each)         11 evictions
//
// Clocks, one MMCM (VCO 1000 MHz): the 50 MHz RMII clock that the stack and the whole engine run
// on, the PHY's 50 MHz reference at 306 degrees through the ODDR u_ref_pin (nexys_a7_eth.xdc's
// RMII timing is written against it), and the MIG's 200 MHz. ddr_bridge crosses to the MIG's
// 81.25 MHz ui_clk. The MIG resets only with the MMCM: CPU_RESETN restarts the engine, which
// clears the index again (an empty store, as a restarted memcached).
// Pins: constraints/nexys_a7.xdc + nexys_a7_eth.xdc + nexys_a7_ddr.xdc (the ui_clk crossing; the
// MIG brings its own pins), see kvs/scripts/build.tcl.
module nexys_a7_kv_top #(
    parameter int HB             = 20,        // 2^20 buckets: the index is the first 16 MB
    parameter int PW             = 16,        // 1 MB pages
    parameter int NPAGES         = 112,       // the other 112 MB
    parameter int SWEEP          = 16,
    parameter int CLK_HZ         = 50_000_000,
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
    inout  wire         ETH_MDIO,
    // DDR2: pin names as in the MIG's project file, scripts/mig/mig_ddr2.prj
    inout  wire  [15:0] ddr2_dq,
    inout  wire  [1:0]  ddr2_dqs_p,
    inout  wire  [1:0]  ddr2_dqs_n,
    output logic [12:0] ddr2_addr,
    output logic [2:0]  ddr2_ba,
    output logic        ddr2_ras_n,
    output logic        ddr2_cas_n,
    output logic        ddr2_we_n,
    output logic [0:0]  ddr2_ck_p,
    output logic [0:0]  ddr2_ck_n,
    output logic [0:0]  ddr2_cke,
    output logic [0:0]  ddr2_cs_n,
    output logic [1:0]  ddr2_dm,
    output logic [0:0]  ddr2_odt
);
    import net_pkg::*;
    import kv_pkg::*;

    // ---- clocks ----------------------------------------------------------------------
    logic clkfb, eth_m, ref_m, mig_m, eth_clk, ref_g, mig_clk, locked;
    MMCME2_BASE #(
        .CLKIN1_PERIOD    (10.0),
        .CLKFBOUT_MULT_F  (10.0),            // VCO 1000 MHz
        .DIVCLK_DIVIDE    (1),
        .CLKOUT0_DIVIDE_F (10.0),
        .CLKOUT1_DIVIDE   (20),              // 50 MHz: the logic and the RMII pins
        .CLKOUT2_DIVIDE   (20),              // 50 MHz: the PHY's REF_CLK, 3 ns early
        .CLKOUT2_PHASE    (306.0),
        .CLKOUT3_DIVIDE   (5)                // 200 MHz for the MIG
    ) u_mmcm (
        .CLKIN1   (CLK100MHZ),
        .CLKFBIN  (clkfb),
        .CLKFBOUT (clkfb),
        .CLKOUT1  (eth_m),
        .CLKOUT2  (ref_m),
        .CLKOUT3  (mig_m),
        .LOCKED   (locked),
        .RST      (1'b0),
        .PWRDWN   (1'b0),
        .CLKOUT0(), .CLKFBOUTB(), .CLKOUT0B(), .CLKOUT1B(), .CLKOUT2B(), .CLKOUT3B(),
        .CLKOUT4(), .CLKOUT5(), .CLKOUT6()
    );
    BUFG u_bufg_eth (.I (eth_m), .O (eth_clk));
    BUFG u_bufg_ref (.I (ref_m), .O (ref_g));
    BUFG u_bufg_mig (.I (mig_m), .O (mig_clk));
    ODDR #(.DDR_CLK_EDGE ("SAME_EDGE")) u_ref_pin (
        .C (ref_g), .CE (1'b1), .D1 (1'b1), .D2 (1'b0), .R (1'b0), .S (1'b0), .Q (ETH_REFCLK)
    );

    // reset: the MMCM losing lock clears it at once; the button is sampled on the clock (no gate
    // on the asynchronous clear). Released 4 clocks after both are up.
    (* ASYNC_REG = "TRUE" *) logic [3:0] rst_sr;
    logic       rst_n;
    always_ff @(posedge eth_clk or negedge locked) begin
        if (!locked)          rst_sr <= '0;
        else if (!CPU_RESETN) rst_sr <= '0;
        else                  rst_sr <= {rst_sr[2:0], 1'b1};
    end
    assign rst_n = rst_sr[3];

    // the PHY: a reset pulse, then nothing (strapped for auto-negotiation, no MDIO setup)
    localparam int PRW = $clog2(PHY_RST_CYCLES + 1);
    logic [PRW-1:0] phy_cnt;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            phy_cnt  <= '0;
            ETH_RSTN <= 1'b0;
        end else begin
            if (phy_cnt != PRW'(PHY_RST_CYCLES)) phy_cnt <= phy_cnt + 1'b1;
            ETH_RSTN <= phy_cnt == PRW'(PHY_RST_CYCLES);
        end
    end
    assign ETH_MDC  = 1'b0;
    assign ETH_MDIO = 1'bz;

    // ---- switches, address -------------------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    (* ASYNC_REG = "TRUE" *) logic [15:0] sw_m;
    logic [15:0] sw_s;                   // (SW15..13 and 10..8 aren't used)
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
        my_mac <= {40'h02_4A_46_4B_00, octet};
    end

    // ---- the stack -------------------------------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    stats_t        nstats;               // (only some counters are shown)
    logic [79:0]   m_tts, tx_ts;
    logic          tx_ts_v;
    logic          tm_tvalid, tm_tlast;
    logic [7:0]    tm_tdata;
    tcp_rx_meta_t  tm_tuser;
    logic          ts_tready;
    logic [15:0]   tcp_rx, tcp_tx;
    /* verilator lint_on UNUSEDSIGNAL */
    logic          m_tvalid, m_tready, m_tlast, s_tvalid, s_tready, s_tlast, rx_pend, tx_wire;
    logic [7:0]    m_tdata, s_tdata;
    udp_rx_meta_t  m_tuser;
    udp_tx_meta_t  s_tuser;
    net_stack #(.TCP_EN (0), .ARP_TIMEOUT (ARP_TIMEOUT)) u_net (
        .clk (eth_clk), .rst_n, .my_mac, .my_ip, .mc_ip (32'd0), .ts_now (80'd0),
        .rmii_crs_dv (ETH_CRSDV), .rmii_rxd (ETH_RXD), .rmii_tx_en (ETH_TXEN), .rmii_txd (ETH_TXD),
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .m_tts,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .s_tsreq (1'b0), .tx_ts_v, .tx_ts,
        .tm_tvalid, .tm_tready (1'b1), .tm_tdata, .tm_tlast, .tm_tuser,
        .ts_tvalid (1'b0), .ts_tready, .ts_tdata (8'd0), .ts_tlast (1'b0), .ts_tuser ('0),
        .stats (nstats), .tcp_rx, .tcp_tx, .rx_pend, .tx_wire,
        /* verilator lint_off PINCONNECTEMPTY */
        .rx_sof (), .rx_bv (), .rx_bd (), .rx_bn (), .rx_eof (), .rx_fcs_ok (), .rx_len ()   // (the ids/ sniffer's tap)
        /* verilator lint_on PINCONNECTEMPTY */
    );

    // ---- memcached's clock: seconds since reset, from 2 (kv_model.KVS) ---------------------------
    localparam int TW = $clog2(CLK_HZ);
    logic [TW-1:0] tick;
    logic [31:0]   now_s;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            tick <= '0; now_s <= 32'd2;
        end else if (tick == TW'(CLK_HZ - 1)) begin
            tick <= '0; now_s <= now_s + 1'b1;
        end else tick <= tick + 1'b1;
    end

    // ---- the engine and DDR2 ---------------------------------------------------------------------
    logic         c_valid, c_ready, c_we, r_valid, calib, link_rst_n, ready, busy;
    logic [22:0]  c_addr;
    logic [127:0] c_wdata, r_data;
    logic [15:0]  c_wbe, n_req, n_sent;
    logic [NCTR-1:0][31:0] st;
    kv_engine #(.HB (HB), .PW (PW), .NPAGES (NPAGES), .SWEEP (SWEEP)) u_kv (
        .clk (eth_clk), .rst_n (rst_n && link_rst_n), .now_s,
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .rx_pend, .tx_wire,
        .calib, .c_valid, .c_ready, .c_we, .c_addr, .c_wdata, .c_wbe, .r_valid, .r_data,
        .ready, .busy, .n_req, .n_sent, .stats (st)
    );

    logic         ui_clk, ui_rst, ddr_calib_done, app_en, app_rdy, app_wdf_wren, app_wdf_end;
    logic         app_wdf_rdy, app_rd_data_valid;
    logic [26:0]  app_addr;
    logic [2:0]   app_cmd;
    logic [127:0] app_wdf_data, app_rd_data;
    logic [15:0]  app_wdf_mask;
    ddr_bridge u_bridge (
        .clk (eth_clk), .rst_n, .c_valid, .c_ready, .c_we, .c_addr, .c_wdata, .c_wbe, .r_valid, .r_data,
        .calib, .link_rst_n,
        .ui_clk, .ui_rst, .init_calib_complete (ddr_calib_done),
        .app_addr, .app_cmd, .app_en, .app_rdy, .app_wdf_data, .app_wdf_mask, .app_wdf_wren,
        .app_wdf_end, .app_wdf_rdy, .app_rd_data, .app_rd_data_valid
    );
    mig_ddr2 u_mig (
        .ddr2_dq, .ddr2_dqs_p, .ddr2_dqs_n, .ddr2_addr, .ddr2_ba, .ddr2_ras_n, .ddr2_cas_n,
        .ddr2_we_n, .ddr2_ck_p, .ddr2_ck_n, .ddr2_cke, .ddr2_cs_n, .ddr2_dm, .ddr2_odt,
        .sys_clk_i           (mig_clk),
        .sys_rst             (locked),          // active low (the .prj's SysResetPolarity)
        .app_addr, .app_cmd, .app_en, .app_wdf_data, .app_wdf_end, .app_wdf_mask, .app_wdf_wren,
        .app_rd_data, .app_rd_data_end (), .app_rd_data_valid, .app_rdy, .app_wdf_rdy,
        .app_sr_req (1'b0), .app_ref_req (1'b0), .app_zq_req (1'b0),
        .app_sr_active (), .app_ref_ack (), .app_zq_ack (),
        .ui_clk, .ui_clk_sync_rst (ui_rst), .init_calib_complete (ddr_calib_done)
    );

    // ---- LEDs ----------------------------------------------------------------------------------
    localparam int FW = $clog2(FLASH_CYCLES + 1);
    logic [15:0]   rx_q, tx_q, rq_q, tx_frames;
    logic [31:0]   ev_q;
    logic [FW-1:0] rx_fl, tx_fl, rq_fl, ev_fl;
    assign tx_frames = nstats.arp_tx + nstats.icmp_tx + nstats.udp_tx;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_q <= '0; tx_q <= '0; rq_q <= '0; ev_q <= '0;
            rx_fl <= '0; tx_fl <= '0; rq_fl <= '0; ev_fl <= '0;
        end else begin
            rx_q <= nstats.rx_ok; tx_q <= tx_frames; rq_q <= n_req; ev_q <= st[C_EVICTIONS];
            rx_fl <= (rx_q != nstats.rx_ok)     ? FW'(FLASH_CYCLES) : (rx_fl != '0 ? rx_fl - 1'b1 : rx_fl);
            tx_fl <= (tx_q != tx_frames)        ? FW'(FLASH_CYCLES) : (tx_fl != '0 ? tx_fl - 1'b1 : tx_fl);
            rq_fl <= (rq_q != n_req)            ? FW'(FLASH_CYCLES) : (rq_fl != '0 ? rq_fl - 1'b1 : rq_fl);
            ev_fl <= (ev_q != st[C_EVICTIONS])  ? FW'(FLASH_CYCLES) : (ev_fl != '0 ? ev_fl - 1'b1 : ev_fl);
        end
    end
    assign LED = {octet, 3'b000, ev_fl != 0, rq_fl != 0, ready, tx_fl != 0, rx_fl != 0};

    // ---- 7-segment: eight hex digits -------------------------------------------------------------
    logic [31:0] shown;
    always_ff @(posedge eth_clk) begin
        case (sw_s[12:11])
            2'd0:    shown <= {n_req, n_sent};
            2'd1:    shown <= st[C_CURR_ITEMS];
            2'd2:    shown <= {st[C_GET_HITS][15:0], st[C_GET_MISSES][15:0]};
            default: shown <= st[C_EVICTIONS];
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

// Nexys A7-100T top for the galaxy simulator: a gravitational N-body simulation in RTL with no
// CPU. The PC sends the starting stars over the 100 Mbit/s Ethernet port (gx/host/gx_host.py); 32
// force pipelines work out every star's pull on every other (all pairs, up to 8,192 stars), the
// stars move by leapfrog steps, and the VGA port shows them, 640x480 at 60 Hz, turned, zoomed and
// panned with a USB keyboard (gx/rtl/gx_core.sv; protocol in gx/README.md).
//
//   address   192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0; answers ping
//   UDP 28940 load / read back stars, star count, settings, view, run / pause / n steps, counters
//   keys      arrows turn, W A S D pan, Q E (PgUp PgDn, + -) zoom, Space run/pause, [ ] time step,
//             , . steps a frame cap, T trails, Home view back
//   7-segment steps per second | stars (decimal); SW15: the last step's clocks (hex)
//   LED0/1    an Ethernet frame received / sent    LED2  running   LED3  a step under way
//   LED4      a key held                           LED15..8  the IP's last octet
//
// Clocks: one MMCM makes 100 MHz (the simulator, VGA, keyboard) and 50 MHz (the RMII pins and the
// stack, netstack/board/nexys_a7_net_top.sv's), edge-aligned, so commands cross between them as
// plain toggles timed by Vivado (gx_udp <-> gx_core).
module nexys_a7_gx_top #(
    parameter int PHY_RST_CYCLES = 50_000,
    parameter int ARP_TIMEOUT    = 5_000_000,
    parameter int FLASH_CYCLES   = 2_500_000,
    parameter int SEG_REF        = 17,
    parameter int SEC_CYCLES     = 100_000_000,
    parameter int P              = 32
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
    input  logic        PS2_CLK,
    input  logic        PS2_DATA,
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
    import gx_pkg::*;

    // ---- clocks ----------------------------------------------------------------------
    logic clkfb, sys_m, eth_m, ref_m, clk, eth_clk, ref_g, locked;
`ifdef OSS_EST
    // the open-source estimate (study/timing) has no MMCM model: the pin clock stands in for both
    assign {clkfb, sys_m, eth_m, ref_m, ref_g, locked} = 6'b000001;
    assign clk = CLK100MHZ;
    assign eth_clk = CLK100MHZ;
    assign ETH_REFCLK = 1'b0;
`else
    MMCME2_BASE #(
        .CLKIN1_PERIOD    (10.0),
        .CLKFBOUT_MULT_F  (10.0),            // VCO 1000 MHz
        .DIVCLK_DIVIDE    (1),
        .CLKOUT0_DIVIDE_F (10.0),            // 100 MHz: the simulator
        .CLKOUT1_DIVIDE   (20),              // 50 MHz: the RMII pins and the stack
        .CLKOUT2_DIVIDE   (20),              // 50 MHz: the PHY's REF_CLK, 3 ns early
        .CLKOUT2_PHASE    (306.0)
    ) u_mmcm (
        .CLKIN1   (CLK100MHZ),
        .CLKFBIN  (clkfb),
        .CLKFBOUT (clkfb),
        .CLKOUT0  (sys_m),
        .CLKOUT1  (eth_m),
        .CLKOUT2  (ref_m),
        .LOCKED   (locked),
        .RST      (1'b0),
        .PWRDWN   (1'b0),
        .CLKFBOUTB(), .CLKOUT0B(), .CLKOUT1B(), .CLKOUT2B(), .CLKOUT3(), .CLKOUT3B(),
        .CLKOUT4(), .CLKOUT5(), .CLKOUT6()
    );
    BUFG u_bufg_sys (.I (sys_m), .O (clk));
    BUFG u_bufg_eth (.I (eth_m), .O (eth_clk));
    BUFG u_bufg_ref (.I (ref_m), .O (ref_g));
    ODDR #(.DDR_CLK_EDGE ("SAME_EDGE")) u_ref_pin (
        .C (ref_g), .CE (1'b1), .D1 (1'b1), .D2 (1'b0), .R (1'b0), .S (1'b0), .Q (ETH_REFCLK)
    );
`endif

    // resets: the MMCM losing lock clears them at once; the button is sampled on each clock;
    // released 4 clocks after both are up
    logic [3:0] rst_sr = 4'd0, erst_sr = 4'd0;
    logic       rst_n, erst_n;
    always_ff @(posedge clk or negedge locked) begin
        if (!locked)          rst_sr <= '0;
        else if (!CPU_RESETN) rst_sr <= '0;
        else                  rst_sr <= {rst_sr[2:0], 1'b1};
    end
    always_ff @(posedge eth_clk or negedge locked) begin
        if (!locked)          erst_sr <= '0;
        else if (!CPU_RESETN) erst_sr <= '0;
        else                  erst_sr <= {erst_sr[2:0], 1'b1};
    end
    assign rst_n  = rst_sr[3];
    assign erst_n = erst_sr[3];

    // the PHY: a reset pulse, then nothing (strapped for auto-negotiation)
    localparam int PW = $clog2(PHY_RST_CYCLES + 1);
    logic [PW-1:0] phy_cnt;
    always_ff @(posedge eth_clk or negedge erst_n) begin
        if (!erst_n) begin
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
    logic [15:0] sw_m, sw_s;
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

    // ---- the stack (50 MHz) -----------------------------------------------------------------------
    /* verilator lint_off UNUSEDSIGNAL */
    stats_t        stats;
    /* verilator lint_on UNUSEDSIGNAL */
    logic          m_tvalid, m_tready, m_tlast, s_tvalid, s_tready, s_tlast;
    logic [7:0]    m_tdata, s_tdata;
    udp_rx_meta_t  m_tuser;
    udp_tx_meta_t  s_tuser;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [79:0]   m_tts, tx_ts;
    logic          tx_ts_v, rx_pend;
    logic          tm_tvalid, tm_tlast;
    logic [7:0]    tm_tdata;
    tcp_rx_meta_t  tm_tuser;
    logic          ts_tready;
    logic [15:0]   tcp_rx, tcp_tx;
    /* verilator lint_on UNUSEDSIGNAL */
    logic [31:0]   now;
    always_ff @(posedge eth_clk or negedge erst_n)
        if (!erst_n) now <= '0;
        else         now <= now + 1'b1;
    net_stack #(.TCP_EN (0), .ARP_TIMEOUT (ARP_TIMEOUT)) u_net (
        .clk (eth_clk), .rst_n (erst_n), .my_mac, .my_ip, .mc_ip (32'd0), .ts_now ({48'd0, now}),
        .rmii_crs_dv (ETH_CRSDV), .rmii_rxd (ETH_RXD), .rmii_tx_en (ETH_TXEN), .rmii_txd (ETH_TXD),
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .m_tts,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .s_tsreq (1'b0), .tx_ts_v, .tx_ts,
        .tm_tvalid, .tm_tready (1'b1), .tm_tdata, .tm_tlast, .tm_tuser,
        .ts_tvalid (1'b0), .ts_tready, .ts_tdata (8'd0), .ts_tlast (1'b0), .ts_tuser ('0),
        .stats, .tcp_rx, .tcp_tx, .rx_pend, .tx_wire (),
        /* verilator lint_off PINCONNECTEMPTY */
        .rx_sof (), .rx_bv (), .rx_bd (), .rx_bn (), .rx_eof (), .rx_fcs_ok (), .rx_len ()
        /* verilator lint_on PINCONNECTEMPTY */
    );

    // ---- the network side (50 MHz) and the simulator (100 MHz) ------------------------------------
    logic          cmd_t, cmd_a, done_t;
    op_t           cmd_op;
    logic [IW-1:0] cmd_i;
    logic [15:0]   cmd_n;
    rec_t          cmd_rec, cmd_q;
    cfg_t          cmd_cfg, cfg;
    view_t         cmd_view, view;
    logic          run, stepping;
    logic [31:0]   steps, step_clk, sps, frames, loaded, n_dgram, n_bad, n_rep;
    logic [NW-1:0] n;
    logic [9:0]    held;
    logic [31:0]   stv [16];
    assign stv = '{steps, 32'(n), {6'd0, held, 13'd0, stepping, !stepping, run}, step_clk, sps, frames, loaded,
                   n_dgram, n_bad, n_rep, cfg.eps2, {2'd0, cfg.ks, 2'd0, cfg.ds, 5'd0, cfg.k, cfg.spf},
                   {view.yaw, view.pitch, 2'd0, view.zoom, 6'd0, view.trails}, 32'(view.pu), 32'(view.pv),
                   {stats.rx_drop, stats.rx_bad}};
    gx_udp u_udp (
        .clk (eth_clk), .rst_n (erst_n), .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser,
        .cmd_t, .cmd_op, .cmd_i, .cmd_n, .cmd_rec, .cmd_cfg, .cmd_view, .cmd_a, .cmd_q, .done_t,
        .stv, .n_dgram, .n_bad, .n_rep
    );

    logic       kb_v, kb_err;
    logic [7:0] kb_d;
    sy_ps2 #(.TO (SEC_CYCLES / 3052)) u_ps2 (.clk, .rst_n, .ps2_clk (PS2_CLK), .ps2_dat (PS2_DATA),
                                             .byte_v (kb_v), .byte_d (kb_d), .err (kb_err));
    gx_core #(.P (P), .SEC (SEC_CYCLES)) u_core (
        .clk, .rst_n, .cmd_t, .cmd_op, .cmd_i, .cmd_n, .cmd_rec, .cmd_cfg, .cmd_view, .cmd_a, .cmd_q, .done_t,
        .kb_v, .kb_d, .kb_err,
        .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS),
        .cfg, .view, .run, .stepping, .steps, .step_clk, .n, .sps, .frames, .loaded, .held
    );

    // ---- LEDs ----------------------------------------------------------------------------------
    localparam int FW = $clog2(FLASH_CYCLES + 1);
    logic [15:0]   rx_q16, tx_q16;
    logic [FW-1:0] rx_fl, tx_fl;
    logic [15:0]   tx_frames;
    assign tx_frames = stats.arp_tx + stats.icmp_tx + stats.udp_tx;
    always_ff @(posedge eth_clk or negedge erst_n) begin
        if (!erst_n) begin
            rx_q16 <= '0; tx_q16 <= '0; rx_fl <= '0; tx_fl <= '0;
        end else begin
            rx_q16 <= stats.rx_ok; tx_q16 <= tx_frames;
            rx_fl <= (rx_q16 != stats.rx_ok) ? FW'(FLASH_CYCLES) : (rx_fl != '0 ? rx_fl - 1'b1 : rx_fl);
            tx_fl <= (tx_q16 != tx_frames)   ? FW'(FLASH_CYCLES) : (tx_fl != '0 ? tx_fl - 1'b1 : tx_fl);
        end
    end
    logic [4:0] led_s;
    always_ff @(posedge clk) led_s <= {held != '0, stepping, run, 2'b00};
    assign LED = {octet, 3'b000, led_s[4:2], tx_fl != 0, rx_fl != 0};

    // ---- 7-segment -----------------------------------------------------------------------------------
    logic [6:0] seg;
    logic       sw15;
    always_ff @(posedge clk) sw15 <= sw_s[15];
    gx_seg #(.REF (SEG_REF)) u_seg (
        .clk, .rst_n, .a ((sps > 32'd9999) ? 14'd9999 : 14'(sps)), .b (14'(n)), .hex (sw15), .hv (step_clk),
        .seg, .an (AN)
    );
    assign {CG, CF, CE, CD, CC, CB, CA} = seg;
    assign DP = 1'b1;
endmodule

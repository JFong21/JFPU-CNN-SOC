// Nexys A7-100T top for the FM broadcast receiver. The PC streams the FM band as 8-bit I/Q at 2.048 Msps
// (the rtl_sdr format: a recording, or a band made up by fm/host/fm_host.py) over the 100 Mbit/s
// Ethernet port, 512 samples a datagram. The board, with no CPU, tunes one station, demodulates it,
// recovers stereo from the 19 kHz pilot, applies de-emphasis and decodes RDS (fm/rtl/fm_core.sv); the
// mono mix plays on the audio jack through a clock-drift resampler (fm_asrc), stereo (32 kHz, 16-bit)
// and the RDS groups go back to the PC, and the VGA screen shows the band and multiplex spectra, the
// tuning, signal quality and the RDS text. Tuning and settings come from a USB keyboard (the board's
// PS/2 emulation) or the PC. Protocol in fm/README.md. Receive only: nothing is transmitted.
//
//   address   192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0; answers ping
//   samples   UDP 29200 (stereo audio + RDS groups come back from it), control/statistics UDP 29201
//   keys      Left/Right tune, Up/Down seek, M mode, D de-emphasis, +/- volume, R clear RDS
//   SW8       7-segment: 0 tuned kHz offset (signed, hex) | RDS PI, 1 datagrams | datagrams lost
//   LED0/1    an Ethernet frame received / sent       LED2  stereo pilot        LED3  RDS in sync
//   LED4      the jack is playing (ASRC running)      LED5  seeking
//   LED15..8  the IP's last octet
//
// Clocking, reset and the PHY are netstack's board top's (netstack/board/nexys_a7_net_top.sv): one
// MMCM, everything on the 50 MHz RMII clock, the VGA pixel every other clock (25 MHz).
module nexys_a7_fm_top #(
    parameter int PHY_RST_CYCLES = 50_000,
    parameter int ARP_TIMEOUT    = 5_000_000,
    parameter int FLASH_CYCLES   = 2_500_000,
    parameter int SCAN_LOG2      = 16,
    parameter int SPC            = 20,        // fm_core: at most a sample every SPC clocks (2.5 Msps)
    parameter int TICK_LOG2      = 10         // the jack: a sample every 2^TICK_LOG2 clocks (48.8 kHz)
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
    output tri          AUD_PWM,
    output logic        AUD_SD,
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
    // rst_sr starts at 0 as the FPGA's flip-flops do after configuration; without it a simulation
    // with random start values could run the first clock edge out of reset (seen in the review)
    logic [3:0] rst_sr = '0;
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

    // ---- the network side ------------------------------------------------------------------------
    assign s_tsreq = 1'b0;
    logic          smp_valid, smp_ready, cfg_v;
    logic [7:0]    smp_i, smp_q;
    logic [7:0]    cfg_b [12];
    logic          av, gv, gcp, mv, kv, rds_sync, pi_v, tp, ta, ct_v, stereo, chip_v;
    logic signed [15:0] al, ar, amono, mpx;
    logic [63:0]   gd;
    logic [7:0]    gs;
    logic [2:0]    kt;
    logic [1:0]    ks;
    logic [15:0]   n_sync, n_loss, pi;
    logic [4:0]    pty, ct_h, blend;
    logic [16:0]   ct_mjd;
    logic [5:0]    ct_m;
    logic signed [5:0] ct_off;
    logic [23:0]   q_m1;
    logic [41:0]   q_var;
    logic [32:0]   q_pw;
    logic signed [20:0] p_li4, chip_d;
    logic signed [11:0] p_snr;
    logic [24:0]   rds_amp;
    logic [2:0]    ps_a;
    logic [5:0]    rt_a;
    logic [7:0]    ps_c, rt_c;
    logic [31:0]   n_dgram, n_bad, n_lost, n_resync, n_wait, n_asent, n_adrop, n_gdrop;
    logic [31:0]   n_smp, n_bok, n_bbad, n_grp;
    logic [16:0]   rds_q;
    // settings
    logic signed [11:0] tune;
    logic [15:0]   tune_inc, n_keys;
    logic [1:0]    mode, deemph;
    logic [4:0]    vol;
    logic [2:0]    maxb;
    logic [19:0]   centre;
    logic          rds_clr, seeking;
    // the jack
    logic          as_ov, as_run;
    logic signed [15:0] as_y;
    logic [15:0]   as_fill, as_resync, as_under;
    logic signed [34:0] as_step;
    logic [31:0]   stv [24];
    wire  [31:0]   step32 = (as_step > 35'sd2147483647) ? 32'h7FFF_FFFF : (as_step < -35'sd2147483648) ? 32'h8000_0000 :
                            32'(as_step);
    assign stv = '{n_dgram, n_bad, n_lost, n_resync, n_wait, n_asent, n_adrop, n_gdrop, n_smp,
                   {8'd0, q_m1}, (q_var > 42'hFFFF_FFFF) ? 32'hFFFF_FFFF : 32'(q_var),
                   (q_pw > 33'hFFFF_FFFF) ? 32'hFFFF_FFFF : 32'(q_pw),
                   32'(p_snr), 32'(p_li4), {16'd0, stereo, blend, rds_sync, pi_v, tp, ta, pty, seeking}, {16'd0, pi},
                   {n_sync, n_loss}, n_bok, n_bbad, n_grp, step32, {as_fill, as_under}, {as_resync, 15'd0, as_run},
                   {16'(tune), 1'b0, vol, mode, deemph, 3'b000, maxb}};
    fm_udp u_udp (
        .clk (eth_clk), .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .rx_pend,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser,
        .smp_valid, .smp_ready, .smp_i, .smp_q, .cfg_v, .cfg_b, .av, .al, .ar, .gv, .gd, .gs, .gcp, .stv,
        .n_dgram, .n_bad, .n_lost, .n_resync, .n_wait, .n_asent, .n_adrop, .n_gdrop
    );

    // ---- settings: keyboard and PC --------------------------------------------------------------------
    logic       kb_v, kb_err, sk_req, sk_ack;
    logic [7:0] kb_d;
    logic [8:0] sk_bin;
    logic [12:0] sk_d;
    sy_ps2 #(.TO (16384)) u_ps2 (.clk (eth_clk), .rst_n, .ps2_clk (PS2_CLK), .ps2_dat (PS2_DATA),
                                 .byte_v (kb_v), .byte_d (kb_d), .err (kb_err));
    fm_ctl u_ctl (.clk (eth_clk), .rst_n, .kb_v, .kb_d, .kb_err, .cfg_v, .cfg_b, .sk_req, .sk_bin, .sk_ack, .sk_d,
                  .tune, .tune_inc, .mode, .deemph, .vol, .maxb, .centre, .rds_clr, .seeking, .n_keys);

    // ---- the receiver ------------------------------------------------------------------------------------
    /* verilator lint_off PINCONNECTEMPTY */
    fm_core #(.SPC (SPC)) u_core (
        .clk (eth_clk), .rst_n, .tune_inc, .mode, .deemph, .maxb, .rds_clr,
        .s_valid (smp_valid), .s_ready (smp_ready), .s_i (smp_i), .s_q (smp_q),
        .av, .al, .ar, .amono, .mv, .mpx, .kv, .kt, .ks, .gv, .gd, .gs, .gcp, .rds_sync, .n_sync, .n_loss,
        .pi_v, .pi, .pty, .tp, .ta, .ct_v, .ct_mjd, .ct_h, .ct_m, .ct_off, .ps_a, .ps_c, .rt_a, .rt_c,
        .q_m1, .q_var, .q_pw, .p_li4, .p_snr, .stereo, .blend, .chip_v, .chip_d, .rds_amp
    );
    /* verilator lint_on PINCONNECTEMPTY */
    wire take = smp_valid && smp_ready;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            n_smp <= '0; n_bok <= '0; n_bbad <= '0; n_grp <= '0; rds_q <= '0;
        end else begin
            if (take) n_smp <= n_smp + 1'b1;
            if (gv) n_grp <= n_grp + 1'b1;
            if (kv) begin
                // blocks received good or corrected, as a running share (Q16, 1/32 per block)
                automatic logic signed [18:0] e = $signed({2'b0, (ks != 2'd2) ? 17'd65536 : 17'd0}) - $signed({2'b0, rds_q});
                rds_q <= 17'($signed({2'b0, rds_q}) + (e >>> 5));
                if (ks != 2'd2) n_bok <= n_bok + 1'b1;
                else            n_bbad <= n_bbad + 1'b1;
            end
        end
    end

    // ---- the jack: resampler, volume, interpolation + delta-sigma (synth's sy_out) ------------------------
    logic [TICK_LOG2-1:0] tcnt;
    always_ff @(posedge eth_clk or negedge rst_n)
        if (!rst_n) tcnt <= '0;
        else        tcnt <= tcnt + 1'b1;
    wire tick   = tcnt == '1;
    wire ds_stb = tcnt[4:0] == 5'd15;                    // 32 steps a sample, half way between ticks
    fm_asrc u_asrc (.clk (eth_clk), .rst_n, .wv (av), .wd (amono), .tick, .ov (as_ov), .y (as_y), .run (as_run),
                    .fill (as_fill), .step_o (as_step), .n_resync (as_resync), .n_under (as_under));
    logic signed [15:0] jack;
    always_ff @(posedge eth_clk or negedge rst_n)
        if (!rst_n)     jack <= '0;
        else if (as_ov) jack <= 16'((21'(as_y) * $signed({16'd0, vol})) >>> 4);
    logic aud;
    /* verilator lint_off PINCONNECTEMPTY */
    sy_out u_out (.clk (eth_clk), .rst_n, .tick, .ds_stb, .smp (jack), .aud, .x_dbg ());
    /* verilator lint_on PINCONNECTEMPTY */
    assign AUD_PWM = aud ? 1'bz : 1'b0;
    assign AUD_SD  = 1'b1;

    // ---- the screen --------------------------------------------------------------------------------------
    logic [9:0]  lv_a;
    logic [12:0] lv_d;
    logic [7:0]  sl_a, sl_d;
    /* verilator lint_off UNUSEDSIGNAL */
    logic        fr_v, fr_sel, tx_pass, px_de;
    logic [15:0] n_frames;
    logic [9:0]  px_x, px_y;
    /* verilator lint_on UNUSEDSIGNAL */
    fm_spec u_spec (.clk (eth_clk), .rst_n, .bv (take), .bi (smp_i), .bq (smp_q), .mv, .mx (mpx), .rd_a (lv_a), .rd_d (lv_d),
                    .sk_req, .sk_bin, .sk_ack, .sk_d, .fr_v, .fr_sel, .n_frames);
    fm_text u_text (.clk (eth_clk), .rst_n, .centre, .tune, .vol, .pi_v, .pi, .pty, .tp, .ta, .ct_v, .ct_h, .ct_m, .ct_off,
                    .ct_mjd, .q_pw, .q_m1, .q_var, .p_snr, .stereo, .blend, .rds_q, .sync (rds_sync), .n_sync, .n_grp,
                    .n_dgram, .n_lost, .n_resync, .n_asent, .n_adrop, .n_gdrop, .as_step, .as_fill, .as_under,
                    .as_resync, .as_run, .mode, .deemph, .maxb, .rd_a (sl_a), .rd_d (sl_d), .pass (tx_pass));
    fm_disp u_disp (.clk (eth_clk), .rst_n, .tune, .lv_a, .lv_d, .sl_a, .sl_d, .ps_a, .ps_c, .rt_a, .rt_c,
                    .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS), .px_de, .px_x, .px_y);

    // ---- LEDs ----------------------------------------------------------------------------------------------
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
            rx_fl  <= (rx_q16 != stats.rx_ok) ? FW'(FLASH_CYCLES) : (rx_fl != '0 ? rx_fl - 1'b1 : rx_fl);
            tx_fl  <= (tx_q16 != tx_frames)   ? FW'(FLASH_CYCLES) : (tx_fl != '0 ? tx_fl - 1'b1 : tx_fl);
        end
    end
    assign LED = {octet, 2'b00, seeking, as_run, rds_sync, stereo, tx_fl != 0, rx_fl != 0};

    // ---- 7-segment ------------------------------------------------------------------------------------------
    logic [31:0] shown;
    always_ff @(posedge eth_clk) begin
        if (sw_s[8]) shown <= {n_dgram[15:0], n_lost[15:0]};
        else         shown <= {16'(tune), pi_v ? pi : 16'd0};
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

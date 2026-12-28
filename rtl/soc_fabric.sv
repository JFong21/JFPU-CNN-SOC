// Everything in the SoC below the CPU: the Wishbone interconnect and every slave
// (GPIO/7-seg, UART, image ROM or the video subsystem, the CNN accelerator) plus the bus SVAs. soc_top puts
// the core in front of it. dv/ drives this module directly with a Wishbone master
// for integration tests that need no firmware.
module soc_fabric
    import soc_pkg::*;
#(
    parameter        WEIGHT_INIT = "",
    parameter        BIAS_INIT   = "",
    parameter        IMAGE_INIT  = "",
    parameter int    IMAGE_WORDS = 19600,   // image ROM words (100 images; the learning build 130)
    parameter        SND_COEF    = "",      // beamformer/mem/fir_coef.hex, BIG only
    parameter        SND_DELAY   = "",      // beamformer/mem/delay_tab.hex, BIG only
    parameter int    SND_BLOCK_LOG2 = 11,   // audio block, 2048 samples = 42 ms
    parameter bit    SND_RING    = 1'b0,    // 1: circular mic array, 72 beams (SND_DELAY = delay_tab_ring.hex)
    parameter int    STEP_UPD_HZ = 1_000,   // stepper speed updates per second
    parameter int    STEP_CLK_HZ = 0,       // the stepper's idea of clk; 0 = CLK_HZ (tests: lower = faster)
    parameter int    SERVO_PERIOD_US = 20_000,
    parameter int    MAV_BAUD        = 115_200,  // the flight controller's MAVLink port (sar_io)
    parameter int    LEP_RESYNC      = 0,        // Lepton resync hold, clocks; 0 = 185 ms (tests: shorter)
    parameter int    SAR_TIME_DIV    = 1,        // tests: payload/beacon timers this many times faster
    parameter bit    BIG         = 0,       // the detector build: see accel_top, video_eth
    parameter bit    KWS         = 0,       // the keyword-spotting build (BIG = 0): kws_io in slot 8
    parameter        KWS_HANN    = "",      // KWS: spectro/mem/sp_hann.hex
    parameter        KWS_TW      = "",      // KWS: spectro/mem/sp_twiddle.hex
    parameter        KWS_MEL     = "",      // KWS: kws/mem/kws_mel.hex (SND_COEF: the front end's FIR)
    parameter bit    GFX         = 0,       // the graphics build (BIG = KWS = 0): gfx_unit in slot 8,
                                            // drawing into DDR2 and driving the VGA pins (guide 39)
    parameter bit    SD          = 0,       // the microSD controller in slot 9 (BIG = 0; sd/rtl/sd_spi.sv, guide 44)
    parameter bit    NIC         = 0,       // the CPU's Ethernet controller in slot 8 (BIG = KWS = GFX = 0;
                                            // nic/rtl/nic.sv, guide 45) on the RMII pins
    parameter bit    LLM         = 0,       // the language-model build (BIG = KWS = GFX = NIC = WMEM = 0):
                                            // the matrix-vector engine in slot 8 on the DDR2 port (guide 46)
    parameter bit    LEARN       = 0,       // the learning build (BIG = KWS = GFX = NIC = LLM = 0): the
                                            // on-device learning engine in slot 8 (guide 50)
    parameter bit    GPS         = 0,       // the GPS receiver build (BIG = KWS = GFX = NIC = LLM = LEARN = 0):
                                            // gps_unit in slot 8 on the RMII pins (gps/, guide 56)
    parameter bit    WG          = 0,       // the WireGuard build (BIG = KWS = GFX = NIC = LLM = LEARN = GPS = 0):
                                            // wg_unit in slot 8 on the RMII pins (wg/, guide 62)
    parameter bit    SECURE      = 0,       // the secure boot unit in slot 10 (sboot/rtl/sbu.sv, guide 49)
    parameter logic [255:0] SB_KEYHASH = '0,  // SECURE: SHA-256 of the trusted signing key
    parameter logic [31:0]  SB_MIN_SVN = '0,  // SECURE: the lowest security version the boot ROM accepts
    parameter bit    SB_DBG_OK   = 0,       // SECURE: a debug-signed image may open JTAG on this board
    parameter int    COLS        = 8,       // accelerator array columns
    parameter bit    WMEM        = 0,       // 1: the accelerator's weights in DDR2 (accel_top, guide 22)
    parameter bit    SPEC_RD     = 0,       // the CPU reads the accelerator's buffers speculatively (OOO, guide 57)
    // reads of the block-RAM slaves (the accelerator's four memories, the image ROM, slot 8's
    // engine) answered from a flop and acked on the second cycle, as the BIG build does: the
    // RAMs' clock-to-out then stops at that flop instead of running through the bus into the
    // CPU, which was the path that kept the learning and language-model boards from 100 MHz
    // (guide 58). Costs a cycle per CPU read of those slaves. The keyword-spotter and graphics
    // builds too since guide 64: Vivado showed act0's RAM read into the CPU there as well
    parameter bit    RD_REG      = !BIG && (LLM || LEARN || KWS || GFX),
    parameter int    CLK_HZ      = 100_000_000,
    parameter int    DEBOUNCE_CYCLES = CLK_HZ / 100,
    parameter int    REFRESH_CYCLES  = CLK_HZ / 8000,
    parameter int    UART_BAUD       = 1_000_000,
    parameter int    UART_DIV        = CLK_HZ / UART_BAUD
)(
    input  logic        clk,
    input  logic        rst_n,
    // Wishbone slave, from the core's MMIO port
    input  logic        cyc,
    input  logic        stb,
    input  logic        we,
    input  logic [31:0] adr,
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    output logic        ack,
    output logic [31:0] dat_r,
    // board
    output logic [15:0] leds,
    input  logic [15:0] sw,
    input  logic [4:0]  btn,
    output logic [7:0]  seg_n,
    output logic [7:0]  an_n,
    input  logic        uart_rxd,
    output logic        uart_txd,
    output logic        irq_ext,        // the core's external interrupt: the console UART's irq OR
                                        // the MAVLink UART's (sar_io, BIG) or the SD card's (SD) OR the
                                        // Ethernet controller's (NIC); the handler asks each
    // Ethernet, BIG or NIC
    input  logic        eth_clk,
    input  logic        rmii_crs_dv,
    input  logic [1:0]  rmii_rxd,
    output logic        rmii_tx_en,
    output logic [1:0]  rmii_txd,
    output logic        phy_rst_n,
    output logic        mdc,
    output logic        mdio_o,
    output logic        mdio_oe,
    input  logic        mdio_i,
    // camera and VGA, BIG only (video_sys.sv)
    input  logic        cam_pclk,
    input  logic        cam_href,
    input  logic        cam_vsync,
    input  logic [7:0]  cam_d,
    output logic        cam_xclk,
    output logic        cam_rst_n,
    output logic        cam_pwdn,
    output logic        cam_sioc,
    output logic        cam_siod_oe,
    input  logic        cam_siod_i,
    output logic [3:0]  vga_r,
    output logic [3:0]  vga_g,
    output logic [3:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_sof,
    // microphone array and pan servo, BIG only (snd_track.sv); the keyword spotter's one
    // mic (pdm_clk, pdm_dat[0]), KWS only
    output logic        pdm_clk,
    input  logic [3:0]  pdm_dat,
    output logic        servo,
    output logic        stp_step,
    output logic        stp_dir,
    output logic        stp_en_n,
    input  logic        stp_home,
    // search-and-rescue payload, BIG only (sar_io.sv)
    output logic        lep_sck,
    output logic        lep_cs_n,
    input  logic        lep_miso,
    input  logic        mav_rxd,
    output logic        mav_txd,
    input  logic        drop_safe,
    output logic        drop_pwm,
    output logic        strobe,
    output logic        siren,
    // microSD card, SD only (sd_spi.sv): SPI mode
    output logic        sd_sck,
    output logic        sd_cs_n,
    output logic        sd_mosi,
    input  logic        sd_miso,
    output logic        sd_pwr_n,
    input  logic        sd_cd_n,
    // testbench hooks
    output logic        scratch_we,
    output logic        console_we,
    output logic [31:0] scratch,
    output logic [7:0]  console_data,
    output logic        accel_busy,
    // WMEM: the accelerator's DDR port, to ddr_bridge (soc_top)
    input  logic        ddr_link_rst_n,
    input  logic        ddr_calib,
    output logic        ddr_c_valid,
    input  logic        ddr_c_ready,
    output logic        ddr_c_we,
    output logic [22:0] ddr_c_addr,
    output logic [127:0] ddr_c_wdata,
    output logic [15:0] ddr_c_wbe,
    input  logic        ddr_r_valid,
    input  logic [127:0] ddr_r_data,
    input  logic [4:0]  cache_ev,           // the CPU's cache events, counted in GPIO 0x40-0x50
    output logic        sb_dbg_en           // SECURE: a signed image allows JTAG debug (sbu dbg_en)
);

    logic [N_SLAVES-1:0] s_stb, s_ack;
    // DDR2 command port, from the accelerator (WMEM) or the graphics unit (GFX)
    logic         acc_c_valid, acc_c_we, gfx_c_valid, gfx_c_we, mve_c_valid, mve_c_we, mve_busy;
    logic [22:0]  acc_c_addr, gfx_c_addr, mve_c_addr;
    logic [127:0] acc_c_wdata, gfx_c_wdata, mve_c_wdata;
    logic [15:0]  acc_c_wbe, gfx_c_wbe, mve_c_wbe;
    logic [31:0]         s_dat [N_SLAVES];

    if (SD && BIG) begin : g_bad_sd
        $error("soc_fabric: SD uses slot 9, which the detector build (BIG) gives to sar_io");
    end
    if (NIC && (BIG || KWS || GFX)) begin : g_bad_nic
        $error("soc_fabric: NIC uses slot 8 and the RMII pins: not with BIG, KWS or GFX");
    end
    if (GFX && (BIG || KWS || WMEM)) begin : g_bad_gfx
        $error("soc_fabric: GFX is a build of its own (BIG = KWS = WMEM = 0): slot 8, VGA and DDR2 are its");
    end

    if (LLM && (BIG || KWS || GFX || NIC || WMEM)) begin : g_bad_llm
        $error("soc_fabric: LLM is a build of its own (BIG = KWS = GFX = NIC = WMEM = 0): slot 8 and DDR2 are its");
    end
    if (LEARN && (BIG || KWS || GFX || NIC || LLM)) begin : g_bad_learn
        $error("soc_fabric: LEARN uses slot 8: not with BIG, KWS, GFX, NIC or LLM");
    end
    if (GPS && (BIG || KWS || GFX || NIC || LLM || LEARN)) begin : g_bad_gps
        $error("soc_fabric: GPS uses slot 8 and the RMII pins: not with BIG, KWS, GFX, NIC, LLM or LEARN");
    end
    if (WG && (BIG || KWS || GFX || NIC || LLM || LEARN || GPS)) begin : g_bad_wg
        $error("soc_fabric: WG uses slot 8 and the RMII pins: not with BIG, KWS, GFX, NIC, LLM, LEARN or GPS");
    end
`ifndef SYNTHESIS
    // the simulation flow builds with -Wno-fatal, which makes Verilator's elaboration $error above
    // a warning: stop the run here instead of simulating a SoC with the wrong slave in slot 8
    initial if ((SD && BIG) || (NIC && (BIG || KWS || GFX)) || (GFX && (BIG || KWS || WMEM))
                || (LLM && (BIG || KWS || GFX || NIC || WMEM)) || (LEARN && (BIG || KWS || GFX || NIC || LLM))
                || (GPS && (BIG || KWS || GFX || NIC || LLM || LEARN))
                || (WG && (BIG || KWS || GFX || NIC || LLM || LEARN || GPS)))
        $fatal(1, "soc_fabric: these builds can't be combined (BIG %0d KWS %0d GFX %0d NIC %0d LLM %0d LEARN %0d GPS %0d WG %0d WMEM %0d SD %0d)",
               BIG, KWS, GFX, NIC, LLM, LEARN, GPS, WG, WMEM, SD);
`endif

    soc_bus #(.BIG(BIG), .KWS(KWS && !BIG), .GFX(GFX && !BIG && !KWS), .SD(SD && !BIG),
              .NIC(NIC && !BIG && !KWS && !GFX), .LLM(LLM && !BIG && !KWS && !GFX && !NIC),
              .LEARN(LEARN && !BIG && !KWS && !GFX && !NIC && !LLM),
              .GPS(GPS && !BIG && !KWS && !GFX && !NIC && !LLM && !LEARN),
              .WG(WG && !BIG && !KWS && !GFX && !NIC && !LLM && !LEARN && !GPS), .SB(SECURE), .RD_REG(RD_REG && !BIG)) u_bus (
        .clk     (clk),
        .rst_n   (rst_n),
        .m_cyc   (cyc),
        .m_stb   (stb),
        .m_we    (we),
        .m_adr   (adr),
        .m_ack   (ack),
        .m_dat_r (dat_r),
        .s_stb   (s_stb),
        .s_ack   (s_ack),
        .s_dat_r (s_dat)
    );

    gpio #(
        .CLK_HZ          (CLK_HZ),
        .DEBOUNCE_CYCLES (DEBOUNCE_CYCLES),
        .REFRESH_CYCLES  (REFRESH_CYCLES)
    ) u_gpio (
        .clk        (clk),
        .rst_n      (rst_n),
        .stb        (s_stb[S_GPIO]),
        .we         (we),
        .adr        (adr),
        .dat_w      (dat_w),
        .sel        (sel),
        .ack        (s_ack[S_GPIO]),
        .dat_r      (s_dat[S_GPIO]),
        .leds       (leds),
        .sw         (sw),
        .btn        (btn),
        .seg_n      (seg_n),
        .an_n       (an_n),
        .scratch_we (scratch_we),
        .console_we (console_we),
        .scratch    (scratch),
        .console_data (console_data),
        .cache_ev   (cache_ev)
    );

    // no PLIC (docs/learn/25): the OR of the devices' lines, registered here. Not every line is a
    // flop (the UART's TX interrupt is a compare of its FIFO pointers), and in the core irq_ext
    // runs through irq_pending into the trap and every commit enable: Vivado had the UART's
    // tx_wp -> mepc/mcause/mtval enables failing at 100 MHz (guide 64). One cycle later to arrive
    logic uart_irq, sar_irq, nic_irq, wg_irq;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) irq_ext <= 1'b0;
        else        irq_ext <= uart_irq | sar_irq | nic_irq | wg_irq;

    uart #(.DIV(UART_DIV)) u_uart (
        .clk   (clk),
        .rst_n (rst_n),
        .stb   (s_stb[S_UART]),
        .we    (we),
        .adr   (adr),
        .dat_w (dat_w),
        .sel   (sel),
        .ack   (s_ack[S_UART]),
        .dat_r (s_dat[S_UART]),
        .rxd   (uart_rxd),
        .txd   (uart_txd),
        .irq   (uart_irq)
    );

    if (BIG) begin : g_video
        video_sys #(.INIT(IMAGE_INIT)) u_video (
            .clk (clk), .rst_n (rst_n),
            .stb (s_stb[S_ROM]), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
            .ack (s_ack[S_ROM]), .dat_r (s_dat[S_ROM]),
            .eth_clk, .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd,
            .phy_rst_n, .mdc, .mdio_o, .mdio_oe, .mdio_i,
        .cam_pclk, .cam_href, .cam_vsync, .cam_d, .cam_xclk, .cam_rst_n, .cam_pwdn, .cam_sioc,
        .cam_siod_oe, .cam_siod_i, .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs, .vga_sof
        );
    end else begin : g_rom
        image_rom #(.INIT(IMAGE_INIT), .WORDS(IMAGE_WORDS), .RD_REG(RD_REG)) u_rom (
            .clk   (clk),
            .rst_n (rst_n),
            .stb   (s_stb[S_ROM]),
            .we    (we),
            .adr   (adr),
            .ack   (s_ack[S_ROM]),
            .dat_r (s_dat[S_ROM])
        );
        if (!NIC && !GPS && !WG) begin : g_no_eth // the Ethernet, GPS and WireGuard builds drive these from slot 8 (below)
            assign rmii_tx_en = 1'b0;
            assign rmii_txd   = 2'd0;
            assign phy_rst_n  = 1'b0;
            assign mdc        = 1'b0;
            assign mdio_o     = 1'b0;
            assign mdio_oe    = 1'b0;
        end
        assign {cam_xclk, cam_sioc, cam_siod_oe, cam_rst_n, cam_pwdn} = 5'b0_1_0_0_1;
        if (!GFX) begin : g_no_vga         // the graphics build drives VGA from slot 8 (g_gfx below)
            assign {vga_r, vga_g, vga_b, vga_hs, vga_vs, vga_sof} = {12'd0, 1'b1, 1'b1, 1'b0};
        end
    end

    // the mic ring's samples, from the sound tracker's front end to the voice detector (sar_io)
    logic               mic_v;
    logic [2:0]         mic_ch;
    logic signed [15:0] mic_y;
    logic               vd_v;
    logic [2:0]         vd_ch;
    logic signed [15:0] vd_y;
`ifndef SYNTHESIS
    // simulation only: a testbench (dv/tb/sar_soc_tb.sv) sets tb_mic_on and plays samples
    // straight into the voice detector; the PDM mics would take minutes per second of sound
    logic               tb_mic_on = 1'b0, tb_mic_v = 1'b0;
    logic [2:0]         tb_mic_ch = '0;
    logic signed [15:0] tb_mic_y = '0;
    assign {vd_v, vd_ch, vd_y} = tb_mic_on ? {tb_mic_v, tb_mic_ch, tb_mic_y} : {mic_v, mic_ch, mic_y};
`else
    assign {vd_v, vd_ch, vd_y} = {mic_v, mic_ch, mic_y};
`endif

    if (BIG) begin : g_snd
        snd_track #(.COEF_INIT (SND_COEF), .DELAY_INIT (SND_DELAY), .BLOCK_LOG2 (SND_BLOCK_LOG2),
                    .CLK_HZ (CLK_HZ), .PERIOD_US (SERVO_PERIOD_US), .RING (SND_RING),
                    .STEP_UPD_HZ (STEP_UPD_HZ),
                    .STEP_CLK_HZ (STEP_CLK_HZ != 0 ? STEP_CLK_HZ : CLK_HZ)) u_snd (
            .clk (clk), .rst_n (rst_n),
            .stb (s_stb[S_SND]), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
            .ack (s_ack[S_SND]), .dat_r (s_dat[S_SND]),
            .pdm_clk, .pdm_dat, .servo, .stp_step, .stp_dir, .stp_en_n, .stp_home,
            .mic_v, .mic_ch, .mic_y
        );
    end else if (KWS) begin : g_kws
        // the keyword spotter's microphone and features (kws/rtl/kws_io.sv, docs/learn/29)
        kws_io #(.COEF_INIT (SND_COEF), .HANN_INIT (KWS_HANN), .TW_INIT (KWS_TW),
                 .MEL_INIT (KWS_MEL)) u_kws (
            .clk (clk), .rst_n (rst_n),
            .stb (s_stb[S_SND]), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
            .ack (s_ack[S_SND]), .dat_r (s_dat[S_SND]),
            .pdm_clk, .pdm_dat (pdm_dat[0])
        );
        assign servo        = 1'b0;
        assign {stp_step, stp_dir, stp_en_n} = 3'b001;
        assign {mic_v, mic_ch, mic_y} = '0;
    end else if (GFX) begin : g_gfx
        // the 3D graphics unit (gfx/rtl/gfx_unit.sv, guide 39): triangles in, VGA out, its
        // framebuffers in DDR2 on the port the accelerator's weight cache has in the detector
        gfx_unit u_gfx (
            .clk (clk), .rst_n (rst_n),
            .stb (s_stb[S_SND]), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
            .ack (s_ack[S_SND]), .dat_r (s_dat[S_SND]),
            .ddr_link_rst_n, .ddr_calib, .ddr_c_valid (gfx_c_valid), .ddr_c_ready, .ddr_c_we (gfx_c_we),
            .ddr_c_addr (gfx_c_addr), .ddr_c_wdata (gfx_c_wdata), .ddr_c_wbe (gfx_c_wbe),
            .ddr_r_valid, .ddr_r_data,
            .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs, .vga_sof
        );
        assign pdm_clk      = 1'b0;
        assign servo        = 1'b0;
        assign {stp_step, stp_dir, stp_en_n} = 3'b001;
        assign {mic_v, mic_ch, mic_y} = '0;
    end else if (NIC) begin : g_nic
        // the CPU's Ethernet controller (nic/rtl/nic.sv, guide 45): packet buffers in its own
        // window, the MAC on the RMII pins (eth_clk), its interrupt on irq_ext
        nic u_nic (
            .clk (clk), .rst_n (rst_n),
            .stb (s_stb[S_SND]), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
            .ack (s_ack[S_SND]), .dat_r (s_dat[S_SND]), .irq (nic_irq),
            .eth_clk, .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd,
            .phy_rst_n, .mdc, .mdio_o, .mdio_oe, .mdio_i
        );
        assign pdm_clk      = 1'b0;
        assign servo        = 1'b0;
        assign {stp_step, stp_dir, stp_en_n} = 3'b001;
        assign {mic_v, mic_ch, mic_y} = '0;
    end else if (LLM) begin : g_llm
        // the language model's matrix-vector engine (llm/rtl/mve.sv, guide 46): int8 matrices
        // streamed out of DDR2 on the port the detector's weight cache has
        mve #(.RD_REG(RD_REG)) u_mve (
            .clk (clk), .rst_n (rst_n),
            .stb (s_stb[S_SND]), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
            .ack (s_ack[S_SND]), .dat_r (s_dat[S_SND]),
            .ddr_link_rst_n, .ddr_calib, .ddr_c_valid (mve_c_valid), .ddr_c_ready, .ddr_c_we (mve_c_we),
            .ddr_c_addr (mve_c_addr), .ddr_c_wdata (mve_c_wdata), .ddr_c_wbe (mve_c_wbe),
            .ddr_r_valid, .ddr_r_data, .busy (mve_busy)
        );
        assign pdm_clk      = 1'b0;
        assign servo        = 1'b0;
        assign {stp_step, stp_dir, stp_en_n} = 3'b001;
        assign {mic_v, mic_ch, mic_y} = '0;
    end else if (LEARN) begin : g_learn
        // the on-device learning engine (learn/rtl/odl.sv, guide 50): trains the digit network's
        // last layer on the chip, from feature vectors the CPU copies out of the accelerator
        odl #(.RD_REG(RD_REG)) u_odl (
            .clk (clk), .rst_n (rst_n),
            .stb (s_stb[S_SND]), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
            .ack (s_ack[S_SND]), .dat_r (s_dat[S_SND]), .busy ()
        );
        assign pdm_clk      = 1'b0;
        assign servo        = 1'b0;
        assign {stp_step, stp_dir, stp_en_n} = 3'b001;
        assign {mic_v, mic_ch, mic_y} = '0;
    end else if (GPS) begin : g_gps
        // the GPS receiver (gps/rtl/gps_unit.sv, guide 56): samples over Ethernet (UDP), the
        // acquisition engine, 12 tracking channels and their loop engine
        gps_unit u_gps (
            .clk (clk), .rst_n (rst_n),
            .stb (s_stb[S_SND]), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
            .ack (s_ack[S_SND]), .dat_r (s_dat[S_SND]),
            .eth_clk, .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd,
            .phy_rst_n, .mdc, .mdio_o, .mdio_oe, .mdio_i, .locked ()
        );
        assign pdm_clk      = 1'b0;
        assign servo        = 1'b0;
        assign {stp_step, stp_dir, stp_en_n} = 3'b001;
        assign {mic_v, mic_ch, mic_y} = '0;
    end else if (WG) begin : g_wg
        // the WireGuard endpoint (wg/rtl/wg_unit.sv, guide 62): netstack on the RMII pins, the
        // data plane's crypto and keypairs, X25519 for the firmware's handshake; irq on irq_ext
        wg_unit u_wg (
            .clk (clk), .rst_n (rst_n),
            .stb (s_stb[S_SND]), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
            .ack (s_ack[S_SND]), .dat_r (s_dat[S_SND]), .irq (wg_irq),
            .eth_clk, .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd,
            .phy_rst_n, .mdc, .mdio_o, .mdio_oe, .mdio_i
        );
        assign pdm_clk      = 1'b0;
        assign servo        = 1'b0;
        assign {stp_step, stp_dir, stp_en_n} = 3'b001;
        assign {mic_v, mic_ch, mic_y} = '0;
    end else begin : g_no_snd
        // slot 8 is the default slave here (soc_bus), so nothing in it is ever selected
        assign s_ack[S_SND] = 1'b0;
        assign s_dat[S_SND] = '0;
        assign pdm_clk      = 1'b0;
        assign servo        = 1'b0;
        assign {stp_step, stp_dir, stp_en_n} = 3'b001;
        assign {mic_v, mic_ch, mic_y} = '0;
    end

    if (!(NIC && !BIG && !KWS && !GFX)) begin : g_no_nic_irq
        assign nic_irq = 1'b0;
    end
    if (!(WG && !BIG && !KWS && !GFX && !NIC && !LLM && !LEARN && !GPS)) begin : g_no_wg_irq
        assign wg_irq = 1'b0;
    end

    if (BIG) begin : g_sar
        sar_io #(.CLK_HZ (CLK_HZ), .MAV_BAUD (MAV_BAUD),
                 .LEP_RESYNC (LEP_RESYNC != 0 ? LEP_RESYNC : CLK_HZ / 1000 * 185),
                 .DROP_ARM_MS (10_000 / SAR_TIME_DIV), .DROP_OPEN_MS (1_500 / SAR_TIME_DIV),
                 .DROP_PERIOD_US (SERVO_PERIOD_US),
                 .BEACON_CLK_HZ (CLK_HZ / SAR_TIME_DIV)) u_sar (
            .clk (clk), .rst_n (rst_n),
            .stb (s_stb[S_SAR]), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
            .ack (s_ack[S_SAR]), .dat_r (s_dat[S_SAR]), .irq (sar_irq),
            .lep_sck, .lep_cs_n, .lep_miso, .mav_rxd, .mav_txd, .drop_safe, .drop_pwm, .strobe, .siren,
            .mic_v (vd_v), .mic_ch (vd_ch), .mic_y (vd_y)
        );
    end else begin : g_no_sar
        assign {lep_sck, lep_cs_n, mav_txd} = 3'b111;
        assign {drop_pwm, strobe, siren}    = 3'b000;
        if (SD) begin : g_sd
            // the microSD card controller (sd/rtl/sd_spi.sv, guide 44); its interrupt shares
            // irq_ext like the MAVLink UART's does in the detector build
            sd_spi #(.CLK_HZ (CLK_HZ)) u_sd (
                .clk (clk), .rst_n (rst_n),
                .stb (s_stb[S_SAR]), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
                .ack (s_ack[S_SAR]), .dat_r (s_dat[S_SAR]), .irq (sar_irq),
                .sd_sck, .sd_cs_n, .sd_mosi, .sd_miso, .sd_pwr_n, .sd_cd_n
            );
        end else begin : g_no_sd
            // slot 9 is the default slave here too
            assign s_ack[S_SAR] = 1'b0;
            assign s_dat[S_SAR] = '0;
            assign sar_irq      = 1'b0;
        end
    end
    if (!SD || BIG) begin : g_sd_pins
        // no card controller: the card unpowered, every pin low
        assign {sd_sck, sd_cs_n, sd_mosi} = 3'b000;
        assign sd_pwr_n = 1'b1;
    end

    // ---- slot 10: the secure boot unit (SECURE, guide 49), else the default slave
    if (SECURE) begin : g_sb
        sbu #(.KEYHASH (SB_KEYHASH), .MIN_SVN (SB_MIN_SVN), .DBG_OK (SB_DBG_OK)) u_sbu (
            .clk (clk), .rst_n (rst_n),
            .stb (s_stb[S_SB]), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
            .ack (s_ack[S_SB]), .dat_r (s_dat[S_SB]), .dbg_en (sb_dbg_en)
        );
    end else begin : g_no_sb
        assign s_ack[S_SB] = 1'b0;
        assign s_dat[S_SB] = '0;
        assign sb_dbg_en   = 1'b0;
    end

    accel_top #(.WEIGHT_INIT(WEIGHT_INIT), .BIAS_INIT(BIAS_INIT), .BIG(BIG), .COLS(COLS), .WMEM(WMEM), .ZSKIP(BIG),
                .SPEC_RD(SPEC_RD), .BUS_REG(BIG || RD_REG)) u_accel (
        .clk      (clk),
        .rst_n    (rst_n),
        .we       (we),
        .adr      (adr),
        .dat_w    (dat_w),
        .sel      (sel),
        .csr_stb  (s_stb[S_CSR]),  .csr_ack  (s_ack[S_CSR]),  .csr_dat  (s_dat[S_CSR]),
        .act0_stb (s_stb[S_ACT0]), .act0_ack (s_ack[S_ACT0]), .act0_dat (s_dat[S_ACT0]),
        .act1_stb (s_stb[S_ACT1]), .act1_ack (s_ack[S_ACT1]), .act1_dat (s_dat[S_ACT1]),
        .wbuf_stb (s_stb[S_WBUF]), .wbuf_ack (s_ack[S_WBUF]), .wbuf_dat (s_dat[S_WBUF]),
        .bias_stb (s_stb[S_BIAS]), .bias_ack (s_ack[S_BIAS]), .bias_dat (s_dat[S_BIAS]),
        .busy     (accel_busy),
        .ddr_link_rst_n, .ddr_calib, .ddr_c_valid (acc_c_valid), .ddr_c_ready, .ddr_c_we (acc_c_we),
        .ddr_c_addr (acc_c_addr), .ddr_c_wdata (acc_c_wdata), .ddr_c_wbe (acc_c_wbe),
        .ddr_r_valid, .ddr_r_data
    );

    // the DDR2 command port: the weight cache's (WMEM), the graphics unit's (GFX) or the matrix
    // engine's (LLM)
    if (!GFX) begin : g_no_gfx_ddr
        assign {gfx_c_valid, gfx_c_we, gfx_c_addr, gfx_c_wdata, gfx_c_wbe} = '0;
    end
    if (!(LLM && !BIG && !KWS && !GFX && !NIC)) begin : g_no_mve_ddr
        assign {mve_c_valid, mve_c_we, mve_c_addr, mve_c_wdata, mve_c_wbe, mve_busy} = '0;
    end
    assign ddr_c_valid = GFX ? gfx_c_valid : LLM ? mve_c_valid : acc_c_valid;
    assign ddr_c_we    = GFX ? gfx_c_we    : LLM ? mve_c_we    : acc_c_we;
    assign ddr_c_addr  = GFX ? gfx_c_addr  : LLM ? mve_c_addr  : acc_c_addr;
    assign ddr_c_wdata = GFX ? gfx_c_wdata : LLM ? mve_c_wdata : acc_c_wdata;
    assign ddr_c_wbe   = GFX ? gfx_c_wbe   : LLM ? mve_c_wbe   : acc_c_wbe;

`ifndef SYNTHESIS
    wb_checker u_wb_chk (
        .clk (clk), .rst_n (rst_n),
        .cyc (cyc), .stb (stb), .ack (ack), .s_stb (s_stb), .s_ack (s_ack)
    );
`endif
endmodule

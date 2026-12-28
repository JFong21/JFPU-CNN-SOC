// The SoC, board-independent: jfpu_riscv core + soc_fabric (Wishbone interconnect,
// GPIO/7-seg, UART, image ROM, CNN accelerator; spec 5). Board tops add clocking,
// reset and pins.
//
// DEBUG (on by default): the core's RISC-V debug module, so OpenOCD + GDB can halt, step, set
// breakpoints and watchpoints and read/write registers and memory over JTAG (guide 36). The
// JTAG pins are plain inputs sampled with clk (TCK up to clk/16 on a board): a Pmod in a board top, or
// OpenOCD's remote_bitbang in the simulation (sim/tb_soc.cpp +jtag=PORT). The debugger's
// ndmreset resets the core and the peripherals; the debug module itself only resets with rst_n.
//
// ICACHE_SETS / DCACHE_SETS > 0 (guide 37): the core's instruction and data caches, in front of
// DDR2 mapped at 0x8000_0000-0x87FF_FFFF (all 128 MB: address 0x8000_0000 + x is DDR2 byte x).
// Code and data there run through the caches; the on-chip memories at 0 and the peripherals
// work as before. The caches' port shares the DDR2 bridge with the accelerator's weight cache
// (WMEM) through ddr_arb. In simulation the DDR2 model starts with DDR_IMAGE at byte
// DDR_IMAGE_BYTE (a program linked for DDR2, fw/link_ddr.ld); on a board a boot loader in the
// on-chip memory puts it there (fw/ddrboot.c)
//
// HARTS = 2 (guide 42): a second core, hart 1, with its own on-chip memories (the same FW_HEX)
// and no debugger. The two share DDR2 through rv32i_coh, which keeps their caches coherent
// (write-through data caches, DC_WB = 0, plus invalidation) and gives out the bus lock for
// atomics, and share the peripherals through wb_arb. The timer is a shared rv32i_clint at
// 0x1F00_0000 (one mtime, an msip and an mtimecmp per hart: inter-processor interrupts), in
// place of the one inside the core. The UART's interrupt goes to hart 0 only.
//
// SD = 1 (guide 44, BIG = 0): a microSD card controller in slot 9 (0x1900_0000, sd/rtl/sd_spi.sv),
// SPI mode, on the sd_* pins. In simulation (SD_MODEL = 1) the card itself is here too,
// sd/model/sd_card.sv, holding the raw image +sd_image=<file> (or SD_IMAGE), which outlives the
// simulation; a board top sets SD_MODEL = 0 and takes the pins to the card slot.
//
// NIC = 1 (guide 45, BIG = KWS = GFX = 0): an Ethernet controller the CPU drives, in slot 8
// (0x1800_0000, nic/rtl/nic.sv): packet buffers in its 64 KB window, a 10/100 MAC on the RMII
// pins (eth_clk, unrelated to clk as far as it knows), its interrupt on irq_ext. xv6's driver
// is os/xv6/kernel/nic.c; in simulation sim/tb_soc.cpp +tap=NAME puts a Linux TAP device on the pins.
//
// LLM = 1 (guide 46, BIG = KWS = GFX = NIC = WMEM = 0): the language model's matrix-vector engine
// in slot 8 (0x1800_0000, llm/rtl/mve.sv), streaming int8 matrices out of DDR2 on the
// accelerator's side of ddr_arb. The CPU reads the model's floats through its caches (so the
// build has them); in simulation the DDR2 model starts out holding LLM_INIT (mem/llm/model.hex).
//
// LEARN = 1 (guide 50, BIG = KWS = GFX = NIC = LLM = 0): the on-device learning engine in slot 8
// (0x1800_0000, learn/rtl/odl.sv): trains the digit network's last layer on the chip (forward pass,
// softmax, gradient, weight update), so the SoC adapts to one person's handwriting. The image ROM
// holds 130 images (IMAGE_WORDS): the 100 test images, then 30 training images to rehearse.
//
// GPS = 1 (guide 56, BIG = KWS = GFX = NIC = LLM = LEARN = 0): the GPS receiver in slot 8
// (0x1800_0000, gps/rtl/gps_unit.sv): a PC plays a radio recording to it over Ethernet (UDP), the
// acquisition engine finds the satellites, 12 channels track them in hardware and the CPU decodes
// their navigation messages and works out where the recording was made (fw/gps.c).
//
// WG = 1 (guide 62, BIG = KWS = GFX = NIC = LLM = LEARN = GPS = 0): a WireGuard endpoint in slot 8
// on the RMII pins (wg/rtl/wg_unit.sv): netstack, the data plane's crypto and keypairs in hardware,
// X25519 for the handshake that fw/wg.c runs; its event interrupt on irq_ext.
// SECURE = 1 (guide 49, one hart, the caches): the secure boot unit in slot 10 (0x1A00_0000,
// sboot/rtl/sbu.sv): a SHA-256 engine, the trusted key's hash SB_KEYHASH (the stand-in for fuses)
// and the boot lock. FW_HEX is the secure boot ROM (fw/sboot.c), which starts only programs signed
// with that key. The debugger is cut off until a signed image that allows it has booted (sbu
// dbg_en): its JTAG pins read as idle and the debug module is held in reset, so nothing can halt
// the CPU in the boot ROM, change what it checks, or write the on-chip memories meanwhile.
// SB_DBG_OK = 0 (the default) keeps it cut off even then: signed images aren't tied to one board,
// so only boards built with SB_DBG_OK = 1 (development boards) let a debug-signed image open it.
module soc_top
    import soc_pkg::*;
#(
    parameter        FW_HEX      = "",
    parameter        WEIGHT_INIT = "",
    parameter        BIAS_INIT   = "",
    parameter        IMAGE_INIT  = "",
    parameter int    IMAGE_WORDS = 19600,      // image ROM words: 100 images (the learning build: 130)
    parameter        SND_COEF    = "",
    parameter        SND_DELAY   = "",
    parameter int    SND_BLOCK_LOG2  = 11,
    parameter bit    SND_RING        = 1'b0,
    parameter int    STEP_UPD_HZ     = 1_000,
    parameter int    STEP_CLK_HZ     = 0,
    parameter int    SERVO_PERIOD_US = 20_000,
    parameter int    MAV_BAUD        = 115_200,  // the flight controller's MAVLink port (sar_io)
    parameter int    LEP_RESYNC      = 0,        // Lepton resync hold, clocks; 0 = 185 ms (tests: shorter)
    parameter int    SAR_TIME_DIV    = 1,        // tests: payload/beacon timers this many times faster
    parameter bit    BIG         = 0,
    parameter bit    KWS         = 0,          // keyword spotter in slot 8 (BIG = 0; docs/learn/29)
    parameter        KWS_HANN    = "",
    parameter        KWS_TW      = "",
    parameter        KWS_MEL     = "",
    parameter bit    GFX         = 0,          // 3D graphics unit in slot 8 + VGA, framebuffers in DDR2
                                               // (BIG = KWS = WMEM = 0; guide 39)
    parameter int    COLS        = 8,
    parameter bit    WMEM        = 0,          // 1: the accelerator's weights in DDR2 (guide 22)
    parameter bit    DDR_MODEL   = 1,          // WMEM: 1 = mig_ui_model here, preloaded with WEIGHT_INIT
                                               // (simulation); 0 = the MIG outside (board top)
    parameter int    MEM_WORDS   = 4096,       // IMEM and DMEM each; fw/link.ld must match
    parameter int    CLK_HZ      = 100_000_000,
    parameter int    DEBOUNCE_CYCLES = CLK_HZ / 100,
    parameter int    REFRESH_CYCLES  = CLK_HZ / 8000,
    parameter int    UART_BAUD       = 1_000_000,
    parameter int    UART_DIV        = CLK_HZ / UART_BAUD,
    parameter bit    DEBUG           = 1'b1,       // JTAG debug (guide 36)
    parameter int    ICACHE_SETS     = 0,          // CPU instruction cache, 16-byte lines (guide 37)
    parameter int    DCACHE_SETS     = 0,          // CPU data cache
    parameter bit    DC_WB           = 1'b1,       // data cache write-back (1) or write-through (0)
    parameter bit    MMU             = 1'b0,       // S/U modes + Sv32 MMU (guide 41; needs both caches)
    parameter bit    A_EXT           = 1'b0,       // lr/sc + AMOs (guide 41)
    parameter bit    F_EXT           = 1'b0,       // single-precision floating point (guide 43)
    parameter bit    V_EXT           = 1'b0,       // vectors, Zve32x (guide 54)
    parameter int    VLANES          = 4,          // V_EXT: elements a cycle
    parameter int    DDR_SIM_AW      = 0,          // simulation: DDR2 model words 2^N x 16 B (0: 4 MB cached, 1 MB not)
    parameter        DDR_IMAGE       = "",         // simulation: the DDR2 model's CPU image ...
    parameter int    DDR_IMAGE_BYTE  = 32'h0010_0000, // ... at this DDR2 byte (fw/link_ddr.ld)
    parameter int    HARTS           = 1,          // 2: two coherent harts (guide 42; needs the caches, DC_WB = 0)
    parameter bit    SD              = 1'b0,       // microSD controller in slot 9 (guide 44; BIG = 0)
    parameter bit    SD_MODEL        = 1'b1,       // SD: 1 = the card model here (simulation); 0 = the pins (board top)
    parameter        SD_IMAGE        = "",         // simulation: the card's image file (+sd_image= overrides)
    parameter bit    SD_SDHC         = 1'b1,       // simulation: 1 = a high-capacity card model, 0 = standard (byte addresses)
    parameter bit    NIC             = 1'b0,       // the CPU's Ethernet controller in slot 8 (guide 45; BIG = KWS = GFX = 0)
    parameter bit    LLM             = 1'b0,       // the language model's matrix engine in slot 8 + DDR2 (guide 46)
    parameter int    ISSUE           = 1,          // 2: the dual-issue CPU (guide 48; needs DEBUG = 0, no caches)
    parameter bit    OOO             = 1'b0,       // the out-of-order CPU (guide 57; needs DEBUG = 0, no caches)
    parameter        LLM_INIT        = "",         // simulation, LLM: the DDR2 model's image (mem/llm/model.hex)
    parameter bit    LEARN           = 1'b0,       // the on-device learning engine in slot 8 (guide 50; BIG = KWS = GFX = NIC = LLM = 0)
    parameter bit    GPS             = 1'b0,       // the GPS receiver in slot 8 on the RMII pins (guide 56; BIG = KWS = GFX = NIC = LLM = LEARN = 0)
    parameter bit    WG              = 1'b0,       // the WireGuard endpoint in slot 8 on the RMII pins (guide 62; BIG = KWS = GFX = NIC = LLM = LEARN = GPS = 0)
    parameter bit    SECURE          = 1'b0,       // secure boot: the secure boot unit in slot 10, JTAG held off (guide 49)
    parameter logic [255:0] SB_KEYHASH = '0,       // SECURE: SHA-256 of the trusted HSS public key ('0: none, nothing boots)
    parameter logic [31:0]  SB_MIN_SVN = '0,       // SECURE: the lowest security version the boot ROM accepts
    parameter bit    SB_DBG_OK       = 1'b0        // SECURE: 1 on development boards only: a debug-signed image may open JTAG
)(
    input  logic        clk,
    input  logic        rst_n,
    // JTAG to the debug module (DEBUG): tie tck/tms/tdi low when unused
    input  logic        jtag_tck,
    input  logic        jtag_tms,
    input  logic        jtag_tdi,
    output logic        jtag_tdo,
    output logic [15:0] leds,
    input  logic [15:0] sw,
    input  logic [4:0]  btn,
    output logic [7:0]  seg_n,
    output logic [7:0]  an_n,
    input  logic        uart_rxd,
    output logic        uart_txd,
    // Ethernet, BIG (video_eth) or NIC (nic): RMII on eth_clk, the PHY's 50 MHz reference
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
    // microphone array and pan servo, BIG only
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
    // microSD card, SD only: SPI mode (DAT3 = CS, CMD = MOSI, DAT0 = MISO); sd_pwr_n high = card
    // power off (the Nexys A7's SD_RESET), sd_cd_n low = a card in the slot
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
    // DDR2, WMEM only: the MIG's user interface (DDR_MODEL = 0), see ddr_bridge.sv.
    // ui_clk also clocks the simulation model, so a testbench drives it either way
    input  logic         ui_clk,
    input  logic         ui_rst,
    input  logic         ddr_calib_done,
    output logic [26:0]  app_addr,
    output logic [2:0]   app_cmd,
    output logic         app_en,
    input  logic         app_rdy,
    output logic [127:0] app_wdf_data,
    output logic [15:0]  app_wdf_mask,
    output logic         app_wdf_wren,
    output logic         app_wdf_end,
    input  logic         app_wdf_rdy,
    input  logic [127:0] app_rd_data,
    input  logic         app_rd_data_valid
);
    logic        cyc, stb, we, ack;
    logic        irq_ext;
    // the debugger's system reset: everything but the debug module (inside the core, on rst_n)
    logic        ndmreset, sys_rst_n;
    assign sys_rst_n = rst_n && !ndmreset;
    logic [31:0] adr, dat_w, dat_r;
    logic [3:0]  sel;

    localparam bit CACHED = ICACHE_SETS > 0 || DCACHE_SETS > 0;
    localparam bit DDR    = WMEM || CACHED || GFX || LLM;
    localparam bit SMP    = HARTS > 1;
    initial if (SMP && (HARTS != 2 || !CACHED || DC_WB))
        $fatal(1, "soc_top: HARTS = 2 needs the caches and DC_WB = 0");
    initial if (SECURE && (SMP || !CACHED))
        $fatal(1, "soc_top: SECURE needs one hart and the caches (its programs run from DDR2)");

    // ---- the debugger's way in, SECURE: closed until the secure boot unit's dbg_en. The JTAG
    // inputs are forced idle and the debug module (and its JTAG side) held in reset, so it can't
    // halt the core or reach memory; jtag_tdo reads 0
    logic sb_dbg_en, dbg_open, j_tck, j_tms, j_tdi, j_tdo, dbg_rst_n;
    assign dbg_open  = !SECURE || sb_dbg_en;
    assign j_tck     = jtag_tck && dbg_open;
    assign j_tms     = jtag_tms && dbg_open;
    assign j_tdi     = jtag_tdi && dbg_open;
    assign jtag_tdo  = j_tdo && dbg_open;
    assign dbg_rst_n = rst_n && dbg_open;
    // the CPU's cache port (rv32i_core m_*), to ddr_arb: hart 0's, or rv32i_coh's for both
    logic         cm_valid, cm_ready, cm_we, cm_rvalid;
    logic [27:0]  cm_addr;
    logic [127:0] cm_wdata;
    logic [15:0]  cm_wbe;
    logic [4:0]   cache_ev;
    // each hart's own ports: MMIO (to wb_arb), cache (to rv32i_coh), lock and snoop, timer
    logic [HARTS-1:0]         h_cyc, h_stb, h_we, h_ack, h_stall;
    logic [HARTS-1:0][31:0]   h_adr, h_dat_w;
    logic [HARTS-1:0][3:0]    h_sel;
    logic [HARTS-1:0]         h_mvalid, h_mready, h_mwe, h_mrvalid, h_lkreq, h_lkgnt, h_snpv;
    logic [HARTS-1:0][27:0]   h_maddr, h_snpl;
    logic [HARTS-1:0][127:0]  h_mwdata;
    logic [HARTS-1:0][15:0]   h_mwbe;
    logic [HARTS-1:0]         h_tirq, h_sirq;
    logic [63:0]              mtime;

    rv32i_core #(
        .IMEM_HEXFILE (FW_HEX),
        .DMEM_HEXFILE (FW_HEX),
        .IMEM_WORDS   (MEM_WORDS),
        .DMEM_WORDS   (MEM_WORDS),
        .IMEM_SYNC    (1),
        .DMEM_SYNC    (1),
        .IO_BASE      (32'h1000_0000),
        .IO_MASK      (32'hF000_0000),
        // the core's timer (0x1F00_0000, CLINT layout) counts microseconds
        .TIMER_DIV    (CLK_HZ / 1_000_000),
        .DEBUG        (DEBUG),
        .ICACHE_SETS  (ICACHE_SETS),
        .DCACHE_SETS  (DCACHE_SETS),
        .DC_WB        (DC_WB),
        .MMU          (MMU),
        .A_EXT        (A_EXT),
        .F_EXT        (F_EXT),
        .V_EXT        (V_EXT),
        .VLANES       (VLANES),
        .CACHE_BASE   (32'h8000_0000),
        .CACHE_MASK   (32'hF800_0000),
        .CACHE_ABITS  (27),
        .TIMER_EN     (!SMP),        // HARTS = 2: the shared rv32i_clint instead
        .HART_ID      (0),
        .HARTS        (HARTS),
        .ISSUE        (ISSUE),
        .OOO          (OOO),
        // the out-of-order CPU's loads may go early from the accelerator's buffers and the image
        // ROM, which read like memory, even on a path it throws away (guide 57; accel_top
        // SPEC_RD); the big build's slot 5 also holds video_sys's registers, so there it stops
        // at the weight buffer
        .IOMEM_LO     (32'h1200_0000),
        .IOMEM_HI     (BIG ? 32'h1500_0000 : 32'h1700_0000)
    ) u_cpu (
        .clk        (clk),
        .rst_n      (sys_rst_n),
        .dbg_rst_n  (dbg_rst_n),
        .jtag_tck   (j_tck),
        .jtag_tms   (j_tms),
        .jtag_tdi   (j_tdi),
        .jtag_tdo   (j_tdo),
        .ndmreset_o (ndmreset),
        .irq_ext_i  (irq_ext),       // console UART | MAVLink UART (soc_fabric)
        .wb_cyc_o   (h_cyc[0]),
        .wb_stb_o   (h_stb[0]),
        .wb_we_o    (h_we[0]),
        .wb_adr_o   (h_adr[0]),
        .wb_dat_o   (h_dat_w[0]),
        .wb_sel_o   (h_sel[0]),
        .wb_ack_i   (h_ack[0]),
        .wb_dat_i   (dat_r),
        .wb_stall_i (h_stall[0]),
        .m_valid    (h_mvalid[0]),
        .m_ready    (h_mready[0]),
        .m_we       (h_mwe[0]),
        .m_addr     (h_maddr[0]),
        .m_wdata    (h_mwdata[0]),
        .m_wbe      (h_mwbe[0]),
        .m_rvalid   (h_mrvalid[0]),
        .m_rdata    (ddr_r_data),
        .cache_ev   (cache_ev),
        .irq_timer_i (h_tirq[0]),
        .irq_soft_i  (h_sirq[0]),
        .mtime_i     (mtime),
        .lk_req_o    (h_lkreq[0]),
        .lk_gnt_i    (h_lkgnt[0]),
        .snp_valid_i (h_snpv[0]),
        .snp_line_i  (h_snpl[0])
    );

    // ---- one hart: straight through, as it always was
    logic         clint_ack;
    logic [31:0]  clint_dat, fab_dat;
    if (!SMP) begin : g_one
        assign cyc      = h_cyc[0];
        assign stb      = h_stb[0];
        assign we       = h_we[0];
        assign adr      = h_adr[0];
        assign dat_w    = h_dat_w[0];
        assign sel      = h_sel[0];
        assign h_ack    = ack;
        assign h_stall  = 1'b0;
        assign dat_r    = fab_dat;
        assign cm_valid = h_mvalid[0];
        assign cm_we    = h_mwe[0];
        assign cm_addr  = h_maddr[0];
        assign cm_wdata = h_mwdata[0];
        assign cm_wbe   = h_mwbe[0];
        assign h_mready = cm_ready;
        assign h_mrvalid = cm_rvalid;
        assign h_lkgnt  = 1'b0;
        assign h_snpv   = 1'b0;
        assign h_snpl   = '0;
        assign h_tirq   = 1'b0;
        assign h_sirq   = 1'b0;
        assign mtime    = '0;
        assign clint_ack = 1'b0;
        assign clint_dat = '0;
    end else begin : g_smp
        // ---- hart 1: the same core, its own on-chip memories, no debugger, no UART interrupt
        rv32i_core #(
            .IMEM_HEXFILE (FW_HEX),
            .DMEM_HEXFILE (FW_HEX),
            .IMEM_WORDS   (MEM_WORDS),
            .DMEM_WORDS   (MEM_WORDS),
            .IMEM_SYNC    (1),
            .DMEM_SYNC    (1),
            .IO_BASE      (32'h1000_0000),
            .IO_MASK      (32'hF000_0000),
            .TIMER_EN     (0),
            .DEBUG        (0),
            .ICACHE_SETS  (ICACHE_SETS),
            .DCACHE_SETS  (DCACHE_SETS),
            .DC_WB        (DC_WB),
            .MMU          (MMU),
            .A_EXT        (A_EXT),
            .F_EXT        (F_EXT),
            .V_EXT        (V_EXT),
            .VLANES       (VLANES),
            .CACHE_BASE   (32'h8000_0000),
            .CACHE_MASK   (32'hF800_0000),
            .CACHE_ABITS  (27),
            .HART_ID      (1),
            .HARTS        (HARTS)
        ) u_cpu1 (
            .clk        (clk),
            .rst_n      (sys_rst_n),
            .dbg_rst_n  (rst_n),
            .jtag_tck   (1'b0),
            .jtag_tms   (1'b0),
            .jtag_tdi   (1'b0),
            .jtag_tdo   (),
            .ndmreset_o (),
            .irq_ext_i  (1'b0),
            .wb_cyc_o   (h_cyc[1]),
            .wb_stb_o   (h_stb[1]),
            .wb_we_o    (h_we[1]),
            .wb_adr_o   (h_adr[1]),
            .wb_dat_o   (h_dat_w[1]),
            .wb_sel_o   (h_sel[1]),
            .wb_ack_i   (h_ack[1]),
            .wb_dat_i   (dat_r),
            .wb_stall_i (h_stall[1]),
            .m_valid    (h_mvalid[1]),
            .m_ready    (h_mready[1]),
            .m_we       (h_mwe[1]),
            .m_addr     (h_maddr[1]),
            .m_wdata    (h_mwdata[1]),
            .m_wbe      (h_mwbe[1]),
            .m_rvalid   (h_mrvalid[1]),
            .m_rdata    (ddr_r_data),
            .cache_ev   (),
            .irq_timer_i (h_tirq[1]),
            .irq_soft_i  (h_sirq[1]),
            .mtime_i     (mtime),
            .lk_req_o    (h_lkreq[1]),
            .lk_gnt_i    (h_lkgnt[1]),
            .snp_valid_i (h_snpv[1]),
            .snp_line_i  (h_snpl[1])
        );

        // ---- the peripherals, shared: one access at a time. The CLINT answers 0x1F00_xxxx,
        // the fabric everything else
        logic        s_cyc, s_stb, s_ack, is_clint;
        wb_arb #(.N(HARTS)) u_wb_arb (
            .clk (clk), .rst_n (sys_rst_n),
            .m_cyc (h_cyc), .m_stb (h_stb), .m_we (h_we), .m_adr (h_adr), .m_dat_w (h_dat_w),
            .m_sel (h_sel), .m_ack (h_ack), .m_stall (h_stall),
            .s_cyc (s_cyc), .s_stb (s_stb), .s_we (we), .s_adr (adr), .s_dat_w (dat_w),
            .s_sel (sel), .s_ack (s_ack)
        );
        assign is_clint = adr[31:16] == 16'h1F00;
        assign cyc      = s_cyc && !is_clint;
        assign stb      = s_stb && !is_clint;
        assign s_ack    = ack || clint_ack;
        assign dat_r    = clint_ack ? clint_dat : fab_dat;

        rv32i_clint #(.HARTS(HARTS), .DIV(CLK_HZ / 1_000_000)) u_clint (
            .clk (clk), .rst_n (sys_rst_n),
            .cyc (s_cyc && is_clint), .stb (s_stb && is_clint), .we (we), .adr (adr[15:0]),
            .dat_w (dat_w), .sel (sel), .ack (clint_ack), .dat_r (clint_dat),
            .mtime (mtime), .irq_timer (h_tirq), .irq_soft (h_sirq)
        );

        // ---- DDR2, shared and coherent
        rv32i_coh #(.HARTS(HARTS)) u_coh (
            .clk (clk), .rst_n (sys_rst_n),
            .c_valid (h_mvalid), .c_ready (h_mready), .c_we (h_mwe), .c_addr (h_maddr),
            .c_wdata (h_mwdata), .c_wbe (h_mwbe), .c_rvalid (h_mrvalid),
            .lk_req (h_lkreq), .lk_gnt (h_lkgnt), .snp_valid (h_snpv), .snp_line (h_snpl),
            .m_valid (cm_valid), .m_ready (cm_ready), .m_we (cm_we), .m_addr (cm_addr),
            .m_wdata (cm_wdata), .m_wbe (cm_wbe), .m_rvalid (cm_rvalid)
        );
    end

    soc_fabric #(
        .WEIGHT_INIT     (WEIGHT_INIT),
        .BIAS_INIT       (BIAS_INIT),
        .IMAGE_INIT      (IMAGE_INIT),
        .IMAGE_WORDS     (IMAGE_WORDS),
        .SND_COEF        (SND_COEF),
        .SND_DELAY       (SND_DELAY),
        .SND_BLOCK_LOG2  (SND_BLOCK_LOG2),
        .SND_RING        (SND_RING),
        .STEP_UPD_HZ     (STEP_UPD_HZ),
        .STEP_CLK_HZ     (STEP_CLK_HZ),
        .SERVO_PERIOD_US (SERVO_PERIOD_US),
        .MAV_BAUD        (MAV_BAUD),
        .LEP_RESYNC      (LEP_RESYNC),
        .SAR_TIME_DIV    (SAR_TIME_DIV),
        .BIG             (BIG),
        .KWS             (KWS),
        .KWS_HANN        (KWS_HANN),
        .KWS_TW          (KWS_TW),
        .KWS_MEL         (KWS_MEL),
        .GFX             (GFX),
        .SD              (SD),
        .NIC             (NIC),
        .LLM             (LLM),
        .LEARN           (LEARN),
        .GPS             (GPS),
        .WG              (WG),
        .SECURE          (SECURE),
        .SB_KEYHASH      (SB_KEYHASH),
        .SB_MIN_SVN      (SB_MIN_SVN),
        .SB_DBG_OK       (SB_DBG_OK),
        .COLS            (COLS),
        .WMEM            (WMEM),
        .SPEC_RD         (OOO),
        .CLK_HZ          (CLK_HZ),
        .DEBOUNCE_CYCLES (DEBOUNCE_CYCLES),
        .REFRESH_CYCLES  (REFRESH_CYCLES),
        .UART_DIV        (UART_DIV)
    ) u_fabric (
        .clk (clk), .rst_n (sys_rst_n),
        .cyc (cyc), .stb (stb), .we (we), .adr (adr), .dat_w (dat_w), .sel (sel),
        .ack (ack), .dat_r (fab_dat),
        .leds (leds), .sw (sw), .btn (btn), .seg_n (seg_n), .an_n (an_n),
        .uart_rxd (uart_rxd), .uart_txd (uart_txd), .irq_ext (irq_ext),
        .eth_clk, .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd,
        .phy_rst_n, .mdc, .mdio_o, .mdio_oe, .mdio_i,
        .cam_pclk, .cam_href, .cam_vsync, .cam_d, .cam_xclk, .cam_rst_n, .cam_pwdn, .cam_sioc,
        .cam_siod_oe, .cam_siod_i, .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs, .vga_sof,
        .pdm_clk, .pdm_dat, .servo, .stp_step, .stp_dir, .stp_en_n, .stp_home,
        .lep_sck, .lep_cs_n, .lep_miso, .mav_rxd, .mav_txd, .drop_safe, .drop_pwm, .strobe, .siren,
        .sd_sck, .sd_cs_n, .sd_mosi, .sd_miso (sd_miso_i), .sd_pwr_n, .sd_cd_n (sd_cd_n_i),
        .scratch_we (scratch_we), .console_we (console_we), .scratch (scratch),
        .console_data (console_data), .accel_busy (accel_busy),
        .ddr_link_rst_n, .ddr_calib, .ddr_c_valid (acc_c_valid), .ddr_c_ready (acc_c_ready),
        .ddr_c_we (acc_c_we), .ddr_c_addr (acc_c_addr),
        .ddr_c_wdata (acc_c_wdata), .ddr_c_wbe (acc_c_wbe), .ddr_r_valid (acc_r_valid),
        .ddr_r_data, .cache_ev, .sb_dbg_en
    );

    // ---- microSD: the pins, or (simulation) the card model on them -----------------------------
    logic sd_miso_i, sd_cd_n_i;
    if (SD && SD_MODEL) begin : g_sd_model
`ifndef SYNTHESIS
        sd_card #(.CLK_HZ (CLK_HZ), .IMAGE (SD_IMAGE), .SDHC (SD_SDHC)) u_card (
            .clk (clk), .pwr_n (sd_pwr_n), .sck (sd_sck), .cs_n (sd_cs_n), .mosi (sd_mosi),
            .miso (sd_miso_i), .cd_n (sd_cd_n_i)
        );
`else
        $error("soc_top: SD_MODEL = 1 is simulation only; the board top sets 0");
`endif
    end else begin : g_sd_pins
        assign sd_miso_i = sd_miso;
        assign sd_cd_n_i = sd_cd_n;
    end

    // ---- DDR2 ------------------------------------------------------------------------------
    logic         ddr_link_rst_n, ddr_calib, ddr_c_valid, ddr_c_ready, ddr_c_we, ddr_r_valid;
    logic [22:0]  ddr_c_addr;
    logic [127:0] ddr_c_wdata, ddr_r_data;
    logic [15:0]  ddr_c_wbe;
    // the accelerator's side of ddr_arb (its weight cache, WMEM, the graphics unit, GFX, or the
    // matrix engine, LLM)
    logic         acc_c_valid, acc_c_ready, acc_c_we, acc_r_valid;
    logic [22:0]  acc_c_addr;
    logic [127:0] acc_c_wdata;
    logic [15:0]  acc_c_wbe;
    // the user interface as the bridge sees it: the MIG's pins, or the model's
    logic         m_ui_rst, m_calib, m_app_rdy, m_app_wdf_rdy, m_app_rd_data_valid;
    logic [127:0] m_app_rd_data;
    if (DDR) begin : g_ddr
        if (CACHED) begin : g_arb
            // the CPU's caches share the bridge: up to 32 weight reads (or the graphics unit's 16
            // scanout reads) + 1 CPU read in flight
            ddr_arb #(.AW(23), .DEPTH(64)) u_arb (
                .clk (clk), .rst_n (ddr_link_rst_n), .b_rst_n (sys_rst_n),
                .a_valid (acc_c_valid), .a_ready (acc_c_ready), .a_we (acc_c_we),
                .a_addr (acc_c_addr), .a_wdata (acc_c_wdata), .a_wbe (acc_c_wbe),
                .a_rvalid (acc_r_valid),
                .b_valid (cm_valid), .b_ready (cm_ready), .b_we (cm_we),
                .b_addr (cm_addr[22:0]), .b_wdata (cm_wdata), .b_wbe (cm_wbe),
                .b_rvalid (cm_rvalid),
                .c_valid (ddr_c_valid), .c_ready (ddr_c_ready), .c_we (ddr_c_we),
                .c_addr (ddr_c_addr), .c_wdata (ddr_c_wdata), .c_wbe (ddr_c_wbe),
                .r_valid (ddr_r_valid)
            );
        end else begin : g_no_arb
            assign ddr_c_valid = acc_c_valid;
            assign ddr_c_we    = acc_c_we;
            assign ddr_c_addr  = acc_c_addr;
            assign ddr_c_wdata = acc_c_wdata;
            assign ddr_c_wbe   = acc_c_wbe;
            assign acc_c_ready = ddr_c_ready;
            assign acc_r_valid = ddr_r_valid;
            assign cm_ready    = 1'b0;
            assign cm_rvalid   = 1'b0;
        end
        ddr_bridge #(.RSP_DEPTH(CACHED ? 64 : 32)) u_bridge (
            .clk (clk), .rst_n (rst_n),
            .c_valid (ddr_c_valid), .c_ready (ddr_c_ready), .c_we (ddr_c_we), .c_addr (ddr_c_addr),
            .c_wdata (ddr_c_wdata), .c_wbe (ddr_c_wbe), .r_valid (ddr_r_valid), .r_data (ddr_r_data),
            .calib (ddr_calib), .link_rst_n (ddr_link_rst_n),
            .ui_clk (ui_clk), .ui_rst (m_ui_rst), .init_calib_complete (m_calib),
            .app_addr, .app_cmd, .app_en, .app_rdy (m_app_rdy),
            .app_wdf_data, .app_wdf_mask, .app_wdf_wren, .app_wdf_end, .app_wdf_rdy (m_app_wdf_rdy),
            .app_rd_data (m_app_rd_data), .app_rd_data_valid (m_app_rd_data_valid)
        );
        if (DDR_MODEL) begin : g_model
`ifndef SYNTHESIS
            // power-on reset of the model's own (the MIG doesn't see the SoC's reset either)
            logic [3:0] por = '0;
            always_ff @(posedge ui_clk) if (!(&por)) por <= por + 4'd1;
            mig_ui_model #(.INIT (WMEM ? WEIGHT_INIT : LLM ? LLM_INIT : ""), .INIT2 (DDR_IMAGE),
                           .INIT2_WORD (DDR_IMAGE_BYTE / 16), .MEM_AW (DDR_SIM_AW != 0 ? DDR_SIM_AW : CACHED ? 18 : 16)) u_mig (
                .ui_clk (ui_clk), .sys_rst_n (&por),
                .ui_clk_sync_rst (m_ui_rst), .init_calib_complete (m_calib),
                .app_addr, .app_cmd, .app_en, .app_rdy (m_app_rdy),
                .app_wdf_data, .app_wdf_mask, .app_wdf_wren, .app_wdf_end, .app_wdf_rdy (m_app_wdf_rdy),
                .app_rd_data (m_app_rd_data), .app_rd_data_valid (m_app_rd_data_valid),
                .n_reads (), .n_writes (), .n_row_miss (), .n_refresh ()
            );
`else
            $error("soc_top: DDR_MODEL = 1 is simulation only; the board top sets 0");
`endif
        end else begin : g_mig
            assign m_ui_rst            = ui_rst;
            assign m_calib             = ddr_calib_done;
            assign m_app_rdy           = app_rdy;
            assign m_app_wdf_rdy       = app_wdf_rdy;
            assign m_app_rd_data       = app_rd_data;
            assign m_app_rd_data_valid = app_rd_data_valid;
        end
    end else begin : g_no_ddr
        assign {ddr_link_rst_n, ddr_calib, ddr_c_ready, ddr_r_valid} = 4'b0000;
        assign {acc_c_ready, acc_r_valid, cm_ready, cm_rvalid} = 4'b0000;
        assign {ddr_c_valid, ddr_c_we, ddr_c_addr, ddr_c_wdata, ddr_c_wbe} = '0;
        assign ddr_r_data = '0;
        assign {app_addr, app_cmd, app_en, app_wdf_data, app_wdf_mask, app_wdf_wren, app_wdf_end} = '0;
        assign {m_ui_rst, m_calib, m_app_rdy, m_app_wdf_rdy, m_app_rd_data_valid} = '0;
        assign m_app_rd_data = '0;
    end
endmodule

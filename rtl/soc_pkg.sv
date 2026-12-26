// SoC-wide constants: the second-level address map inside the core's IO window
// (spec 5.2). adr[31:28] is already 0x1 when a request reaches the bus.
package soc_pkg;
    localparam int N_SLAVES = 11;
    // slave index = adr[27:24]. 0x1F00_0000-0x1F00_FFFF never gets here: it is the core's own
    // timer (rv32i_core TIMER_BASE, docs/learn/24-interrupts.md)
    localparam int S_GPIO  = 0;
    localparam int S_CSR   = 1;
    localparam int S_ACT0  = 2;
    localparam int S_ACT1  = 3;
    localparam int S_WBUF  = 4;
    localparam int S_ROM   = 5;
    localparam int S_BIAS  = 6;
    localparam int S_UART  = 7;
    localparam int S_SND   = 8;    // detector build: the sound tracker (snd_track.sv); keyword-spotting
                                   // build (KWS): kws_io; graphics build (GFX): the 3D graphics unit
                                   // (gfx/rtl/gfx_unit.sv); Ethernet build (NIC, BIG = 0): the CPU's
                                   // Ethernet controller (nic/rtl/nic.sv, 64 KB, guide 45); language-model
                                   // build (LLM): the matrix-vector engine (llm/rtl/mve.sv, 64 KB,
                                   // guide 46); learning build (LEARN): the on-device learning
                                   // engine (learn/rtl/odl.sv, 64 KB, guide 50); elsewhere the default slave
    localparam int S_SAR   = 9;    // detector build (sar_io.sv): thermal camera, MAVLink, payload;
                                   // microSD build (SD, BIG = 0): the card controller (sd/rtl/sd_spi.sv,
                                   // 4 KB window, guide 44); elsewhere the default slave
    localparam int S_SB    = 10;   // secure boot build (SECURE): the secure boot unit (sboot/rtl/sbu.sv,
                                   // 4 KB window, guide 49); elsewhere the default slave
    // log2 of each slave's window; anything above it inside the 16 MB slot is unmapped
    localparam int WIN_BITS [N_SLAVES] = '{12, 12, 13, 13, 13, 17, 8, 8, 8, 8, 12};
    // the detector build (BIG): 64 KB act buffers, 512 KB weights (8x16), 2 KB bias, video/Ethernet,
    // the sound tracker in slot 8 and the search-and-rescue payload I/O in slot 9
    localparam int WIN_BITS_BIG [N_SLAVES] = '{12, 12, 16, 16, 19, 20, 11, 8, 8, 12, 12};
    // the keyword-spotting build (small, KWS): slot 8 is kws_io's 4 KB (registers + feature RAM);
    // the graphics build (small, GFX): slot 8 is gfx_unit's 4 KB of registers
    localparam int WIN_BITS_KWS = 12;
    localparam int WIN_BITS_NIC = 16;     // the Ethernet build (small, NIC): slot 8 is nic's 64 KB
    localparam int WIN_BITS_LLM = 16;     // the language-model build (small, LLM): slot 8 is mve's 64 KB
    localparam int WIN_BITS_LEARN = 16;   // the learning build (small, LEARN): slot 8 is odl's 64 KB
    localparam int WIN_BITS_SD  = 12;     // the microSD build (small, SD): slot 9 is sd_spi's 4 KB
    localparam logic [31:0] DEFAULT_RDATA = 32'hDEAD_BEEF;
endpackage

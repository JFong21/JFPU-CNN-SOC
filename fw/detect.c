// Person detector: a frame in over the UART or Ethernet, an 8x10 box grid back (fw/det_params.h,
// ml/det_netdef.py). All the network's work is the accelerator's; this copies and reports.
//
// UART (host/detect_cam.py):
//   'P'                                    'p' "DET1"
//   'F' + 57600 pixels + sum8              'R' + 400 grid bytes + cycles (u32 LE), or 'E' code
//   'M' + reg                              'm' + PHY management register reg (u16 LE)
//   'Z'                                    'z', ends a simulation run
// Pixels are int8 (pixel >> 1), planar: all R, all G, all B. sum8 is their sum mod 256. Errors:
// 1 bad checksum, 2 timeout (100 ms without a byte), 3 receive overrun (bytes lost because the
// frame arrived while an Ethernet frame was being inferred), 4 unknown command.
//
// Ethernet: board at 192.168.7.2, UDP port 5005. Video packets are handled by rtl/video_eth.sv.
// When a frame completes, the same 'R' reply goes back to the sender. ARP is answered here.
//
// Board: 7-seg digits 7-4 frames so far, digit 0 cells that saw a person. LEDs 9-0 light for
// grid columns that saw a person, 12 UART, 13 Ethernet link activity, 15 golden self-test
// passed at power-up (14 it didn't). SW15: simulation batch mode.
#define MODEL_PARAMS_H "det_params.h"
#include "soc.h"
#include "accel.h"

#define FRAME_RAM  0x15000000u
#define ETH_REGS   0x15080000u
#define ETH_STATUS REG(ETH_REGS + 0x00)
#define ETH_TX_LEN REG(ETH_REGS + 0x0C)
#define ETH_PHY    REG(ETH_REGS + 0x10)
#define RX_RAM     ((volatile uint8_t *)0x150A0000u)
#define TX_RAM     ((volatile uint8_t *)0x150C0000u)
#define ST_FRAME   1u
#define ST_RX      2u
#define ST_TX_BUSY 4u
#define UART_TIMEOUT 10000000u

#define PHY_ADDR 1
static const uint8_t my_ip[4]  = {192, 168, 7, 2};
static const uint8_t my_mac[6] = {0x02, 0x4A, 0x46, 0x50, 0x55, 0x01};

static uint32_t frames, run_cycles;
static uint32_t phy_ctl = 0x10;         // PHY out of reset, MDC low
// .data is loaded with the bitstream and a reset doesn't reload it (crt0 only clears .bss)
static volatile uint32_t cold_boot = 1, selftest_ok = 1;
static uint8_t peer[12];                // the video sender: MAC, IP, UDP port
static int have_peer;

// In this build a bus read of a memory returns what the previous read addressed (act_buf.sv)
static inline uint32_t rd32(const volatile uint32_t *p) { (void)*p; return *p; }
static inline uint8_t  rd8(const volatile uint8_t *p)   { (void)*p; return *p; }

static uint32_t cksum(uint32_t base, uint32_t bytes) {
    volatile uint32_t *p = (volatile uint32_t *)base;
    uint32_t h = 0;
    for (uint32_t i = 0; i < ((bytes + 3) >> 2); i++) h = ((h << 5) | (h >> 27)) ^ rd32(p + i);
    return h;
}

static void zero_tail(uint32_t base, uint32_t bytes) {
    volatile uint8_t *p = (volatile uint8_t *)base;
    for (uint32_t i = bytes; i & 3; i++) p[i] = 0;
}

// The frame from the frame RAM (Ethernet, the golden frame) or already in ACT_BUF0 (UART).
// ACT_BUF0 holds the grid afterwards; ck, if not null, gets each layer's checksum
static int infer_frame(int from_frame_ram, uint32_t *ck) {
    int err = 0;
    uint32_t t0 = CYCLES;
    volatile uint32_t *s = (volatile uint32_t *)FRAME_RAM, *d = (volatile uint32_t *)ACT_BUF0;
    if (from_frame_ram)
        for (uint32_t i = 0; i < FRAME_BYTES / 4; i++) d[i] = rd32(s + i);
    for (int l = 0; l < N_LAYERS; l++) {
        if (run_layer(&layers[l])) err = 1;
        if (ck) {
            uint32_t buf = (l & 1) ? ACT_BUF0 : ACT_BUF1;
            zero_tail(buf, layer_bytes[l]);
            ck[l] = cksum(buf, layer_bytes[l]);
        }
    }
    run_cycles = CYCLES - t0;
    return err;
}

// LEDs and 7-seg from the grid: objectness logit >= 0 means probability >= 0.5
static void show(uint32_t extra_leds) {
    volatile uint8_t *obj = (volatile uint8_t *)ACT_BUF0;     // channel 0 comes first
    uint32_t cols = 0, cells = 0, i = 0;
    for (int y = 0; y < GRID_H; y++)
        for (int x = 0; x < GRID_W; x++, i++)
            if (!(rd8(obj + i) & 0x80)) { cols |= 1u << x; cells++; }
    LEDS = (LEDS & 0xC000u) | cols | extra_leds;
    SEG7_BLANK = 0x0E;
    SEG7 = (frames & 0xFFFF) << 16 | (cells & 0xF);
}

// ---- UART --------------------------------------------------------------------------------
static int getc_to(uint32_t *c) {
    uint32_t t0 = CYCLES;
    while (!(UART_STATUS & UART_RX_VALID))
        if (CYCLES - t0 > UART_TIMEOUT) return -1;
    *c = UART_DATA & 0xFF;
    return 0;
}

static void uart_err(uint8_t code) { uart_putc('E'); uart_putc(code); }

// Bytes are only lost while we're busy elsewhere (an Ethernet frame's inference), and then the
// frame comes up short and times out: that's an overrun, not a slow host.
static void uart_timeout(void) {
    uint32_t over = UART_STATUS & UART_RX_OVERRUN;
    UART_STATUS = UART_RX_OVERRUN;
    uart_err(over ? 3 : 2);
}

// ---- PHY management, bit-banged IEEE 802.3 clause 22 --------------------------------------
static void mdc_bit(uint32_t out, int drive) {
    uint32_t v = phy_ctl | (out ? 2u : 0u) | (drive ? 4u : 0u);
    ETH_PHY = v;
    for (volatile int i = 0; i < 20; i++) ;
    ETH_PHY = v | 1u;
    for (volatile int i = 0; i < 20; i++) ;
    ETH_PHY = v;
}

static uint32_t phy_read(uint32_t reg) {
    for (int i = 0; i < 32; i++) mdc_bit(1, 1);            // preamble
    uint32_t cmd = 0x6000u | (PHY_ADDR << 7) | (reg << 2); // start 01, read 10, addr, reg, turnaround
    for (int i = 15; i >= 2; i--) mdc_bit((cmd >> i) & 1, 1);
    mdc_bit(1, 0);                                         // turnaround: the PHY takes the line
    mdc_bit(1, 0);
    uint32_t v = 0;
    for (int i = 0; i < 16; i++) {
        v = (v << 1) | ((ETH_PHY >> 3) & 1);
        mdc_bit(1, 0);
    }
    return v;
}

static void uart_poll(void) {
    uint32_t st = UART_STATUS;
    if (!(st & UART_RX_VALID)) {
        if (st & UART_RX_OVERRUN) UART_STATUS = UART_RX_OVERRUN;   // idle: whatever was lost is over
        return;
    }
    uint32_t cmd = UART_DATA & 0xFF, c;
    if (cmd == 'P') {
        uart_putc('p'); uart_putc('D'); uart_putc('E'); uart_putc('T'); uart_putc('1');
    } else if (cmd == 'Z') {
        uart_putc('z');
        while (!(UART_STATUS & UART_TX_IDLE)) ;
        SCRATCH = SIM_PASS;
    } else if (cmd == 'M') {
        if (getc_to(&c)) { uart_timeout(); return; }
        uint32_t v = phy_read(c & 31);
        uart_putc('m'); uart_putc((uint8_t)v); uart_putc((uint8_t)(v >> 8));
    } else if (cmd == 'F') {
        // straight into ACT_BUF0: video packets may be writing the frame RAM meanwhile
        volatile uint8_t *d = (volatile uint8_t *)ACT_BUF0;
        uint32_t sum = 0;
        for (uint32_t i = 0; i < FRAME_BYTES; i++) {
            if (getc_to(&c)) { uart_timeout(); return; }
            sum += c;
            d[i] = (uint8_t)c;
        }
        if (getc_to(&c)) { uart_timeout(); return; }
        if (UART_STATUS & UART_RX_OVERRUN) { UART_STATUS = UART_RX_OVERRUN; uart_err(3); return; }
        if ((sum & 0xFF) != c) { uart_err(1); return; }
        infer_frame(0, 0);
        frames++;
        uart_putc('R');
        volatile uint8_t *g = (volatile uint8_t *)ACT_BUF0;
        for (uint32_t i = 0; i < GRID_BYTES; i++) uart_putc(rd8(g + i));
        uart_put32(run_cycles);
        show(0x1000u);
    } else {
        uart_err(4);
    }
}

// ---- Ethernet ----------------------------------------------------------------------------
static void tx_copy(uint32_t at, const volatile uint8_t *src, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) TX_RAM[at + i] = rd8(src + i);
}

static void put16(uint32_t at, uint32_t v) { TX_RAM[at] = (uint8_t)(v >> 8); TX_RAM[at + 1] = (uint8_t)v; }

static void tx_start(uint32_t len) {
    while (ETH_STATUS & ST_TX_BUSY) ;
    ETH_TX_LEN = len;
}

// The front of the RX RAM holds the last packet's headers, so right after a frame completes
// they name its sender. Any packet that isn't video replaces them, so take them now, before
// inference, and only if they're still a video packet's; otherwise reply to the last sender.
// shortcut: a packet arriving in the microseconds between the frame's last packet and this copy
// can still win; latch the sender in video_eth.sv if that ever shows up on a real network
static void take_peer(void) {
    volatile uint8_t *r = RX_RAM;
    uint8_t p[12];
    for (int i = 0; i < 6; i++) p[i] = rd8(r + 6 + i);
    for (int i = 0; i < 4; i++) p[6 + i] = rd8(r + 26 + i);
    p[10] = rd8(r + 34); p[11] = rd8(r + 35);
    if (rd8(r + 12) != 0x08 || rd8(r + 13) != 0 || rd8(r + 23) != 17 || rd8(r + 36) != 0x13 ||
        rd8(r + 37) != 0x8D || rd8(r + 42) != 'V' || rd8(r + 43) != 'F') return;
    for (int i = 0; i < 12; i++) peer[i] = p[i];
    have_peer = 1;
}

static void reply_frame(void) {
    uint32_t payload = 1 + GRID_BYTES + 4, udp = 8 + payload, ip = 20 + udp;
    if (!have_peer) return;
    while (ETH_STATUS & ST_TX_BUSY) ;
    tx_copy(0, peer, 6);                        // to the sender's MAC
    tx_copy(6, my_mac, 6);
    put16(12, 0x0800);
    static const uint8_t iph[12] = {0x45, 0, 0, 0, 0, 0, 0x40, 0, 64, 17, 0, 0};
    tx_copy(14, iph, 12);
    put16(16, ip);
    tx_copy(26, my_ip, 4);
    tx_copy(30, peer + 6, 4);                   // to the sender's IP
    // IP header checksum, over the header as written
    uint32_t sum = 0;
    for (int i = 14; i < 34; i += 2) sum += ((uint32_t)rd8(TX_RAM + i) << 8) | rd8(TX_RAM + i + 1);
    sum = (sum & 0xFFFF) + (sum >> 16);
    sum = (sum & 0xFFFF) + (sum >> 16);
    put16(24, ~sum & 0xFFFF);
    put16(34, 5005);
    tx_copy(36, peer + 10, 2);                  // to the sender's port
    put16(38, udp);
    put16(40, 0);                               // UDP checksum optional in IPv4
    TX_RAM[42] = 'R';
    tx_copy(43, (volatile uint8_t *)ACT_BUF0, GRID_BYTES);
    for (int i = 0; i < 4; i++) TX_RAM[43 + GRID_BYTES + i] = (uint8_t)(run_cycles >> (8 * i));
    tx_start(14 + ip);
}

static void reply_arp(void) {
    volatile uint8_t *r = RX_RAM;
    if (rd8(r + 12) != 0x08 || rd8(r + 13) != 0x06 || rd8(r + 20) != 0 || rd8(r + 21) != 1) return;
    for (int i = 0; i < 4; i++) if (rd8(r + 38 + i) != my_ip[i]) return;
    while (ETH_STATUS & ST_TX_BUSY) ;
    tx_copy(0, r + 6, 6);
    tx_copy(6, my_mac, 6);
    tx_copy(12, r + 12, 8);                     // ARP type, hardware/protocol, sizes
    put16(20, 2);                               // reply
    tx_copy(22, my_mac, 6);
    tx_copy(28, my_ip, 4);
    tx_copy(32, r + 22, 10);                    // the asker's MAC and IP
    tx_start(42);
}

static void eth_poll(void) {
    uint32_t st = ETH_STATUS;
    if (st & ST_RX) {
        reply_arp();
        ETH_STATUS = ST_RX;
    }
    if (st & ST_FRAME) {
        ETH_STATUS = ST_FRAME;
        take_peer();
        infer_frame(1, 0);
        frames++;
        reply_frame();
        show(0x2000u);
    }
}

// ---- golden self-test ---------------------------------------------------------------------
// The frame RAM powers up holding the golden frame; each layer has to match the integer model.
static int golden_test(int verbose) {
    uint32_t ck[N_LAYERS];
    int ok = !infer_frame(1, ck);
    for (int l = 0; l < N_LAYERS; l++) {
        if (ck[l] != golden_ck[l]) ok = 0;
        if (verbose) {
            puts_("layer "); putdec(l); putc_(' '); puthex(ck[l]);
            puts_(ck[l] == golden_ck[l] ? " ok\n" : " BAD\n");
        }
    }
    return ok;
}

void main(void) {
    int sim = (SWITCHES >> 15) & 1;
    // after a reset (CPU_RESETN) the frame RAM holds the last video frame, not the golden one,
    // so the power-up result stands
    int ok = selftest_ok;
    if (cold_boot || sim) ok = selftest_ok = golden_test(sim);
    cold_boot = 0;
    if (sim) {
        puts_("cycles "); putdec(run_cycles); putc_('\n');
        SCRATCH = ok ? SIM_PASS : SIM_FAIL;
        for (;;) ;
    }
    LEDS = ok ? 0x8000u : 0x4000u;
    SEG7_BLANK = 0x0E;
    SEG7 = 0;
    ETH_PHY = 0;                                // hold the PHY in reset a moment, then release
    for (volatile int i = 0; i < 100000; i++) ;
    ETH_PHY = phy_ctl;
    for (;;) {
        uart_poll();
        eth_poll();
    }
}

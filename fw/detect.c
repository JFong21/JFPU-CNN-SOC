// Person detector: a frame in over the UART or Ethernet, an 8x10 box grid back (fw/det_params.h,
// ml/det_netdef.py). All the network's work is the accelerator's; this copies and reports.
//
// UART (host/detect_cam.py):
//   'P'                                    'p' "DET1"
//   'F' + 57600 pixels + sum8              'R' + 400 grid bytes + cycles (u32 LE), or 'E' code
//   'M' + reg                              'm' + PHY management register reg (u16 LE)
//   'Z'                                    'z', ends a simulation run
//   'W' + word (u16) + n (u16) + n*16 bytes + sum8     'w': weights into DDR2 (the WMEM=1 build)
//   'T'                                    't' + ok (1 byte) + cycles (u32 LE): golden self-test again
//   'S' + on                               's' + on: zero skipping (MODE_ZSKIP, guide 30) on (1,
//                                          the default) or off (0); the grid is the same either way
// Pixels are int8 (pixel >> 1), planar: all R, all G, all B. sum8 is their sum mod 256. Errors:
// 1 bad checksum, 2 timeout (100 ms without a byte), 3 receive overrun (bytes lost because the
// frame arrived while an Ethernet frame was being inferred), 4 unknown command, 5 no DDR2 (the
// block RAM build, or it never calibrated: 'F' too then, since the weights are out of reach), a
// word range past the weight space, or a DDR2 write dropped.
//
// Weights in DDR2 (accel_top WMEM = 1, guide 22): DDR2 powers up empty, so on the board the
// power-up self-test fails (LED14) until host/load_weights.py has sent mem/det/weights.hex with
// 'W' and asked for 'T'. In simulation the DDR2 model starts out holding the weights.
//
// Ethernet: board at 192.168.7.2, UDP port 5005. Video packets are handled by rtl/video_eth.sv.
// When a frame completes, the same 'R' reply goes back to the sender. ARP is answered here.
//
// Board: 7-seg digits 7-4 frames so far, digit 0 cells that saw a person. LEDs 9-0 light for
// grid columns that saw a person, 12 UART, 13 Ethernet link activity, 15 golden self-test
// passed at power-up (14 it didn't). SW15: simulation batch mode.
//
// Smart camera (fw/smartcam.h): every frame's boxes are decoded here (fw/boxes.h) and drawn on
// the VGA monitor over the frame RAM. SW1 up runs from the OV7670 camera instead of a PC; then
// frames get no reply. BTNL/BTNR pick an alarm zone; LED10 camera running, LED11 alarm.
//
// People counting (fw/counter.h, fw/people.h): every frame's boxes are tracked, and a track that
// crosses the counting line (BTNU presets, or the 'CL' command) is counted in or out. Crossings
// and a periodic status go out as JSON over UDP to the report host (192.168.7.1:5006 unless a
// 'CH' command moved it); commands arrive on UDP port 5006. SW2 up: 7-seg shows in / out.
//
// Sound tracking (fw/soundcam.h, fw/tracker.h): SW3 up drives the pan servo. A loud sound (mic
// array, rtl/snd_track.sv) swings the camera to it; in camera mode the person found there is
// kept in the middle of the picture.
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
#define ETH_SRC    ((volatile uint8_t *)(ETH_REGS + 0x18))   // sender MAC (6), port (2), IP (4)
#define ST_FRAME   1u
#define ST_RX      2u
#define ST_TX_BUSY 4u
#define UART_TIMEOUT 10000000u

#define PHY_ADDR 1
static const uint8_t my_ip[4]  = {192, 168, 7, 2};
static const uint8_t my_mac[6] = {0x02, 0x4A, 0x46, 0x50, 0x55, 0x01};

static uint32_t frames, run_cycles, wstall;

static uint32_t phy_ctl = 0x10;         // PHY out of reset, MDC low
// .data is loaded with the bitstream and a reset doesn't reload it (crt0 only clears .bss)
static volatile uint32_t cold_boot = 1, selftest_ok = 1;

// Reads of the accelerator's and the video block's memories: plain reads. They used to be read
// twice (a bus read returned what the previous one addressed); the core now waits for the
// memory's second-cycle ack instead (Wishbone wait states)
static inline uint32_t rd32(const volatile uint32_t *p) { return *p; }
static inline uint8_t  rd8(const volatile uint8_t *p)   { return *p; }

#include "smartcam.h"

// ---- weights in DDR2 ------------------------------------------------------------------------
#define WEIGHT_WORDS 16384u             // 16-byte words in the weight space (W_BASE range)
#define DDR_TIMEOUT  50000000u          // 0.5 s: calibration takes ~0.1 ms

static int ddr_start(void) {
    if (!(ACC_DDR_STAT & DDR_PRESENT)) return 0;
    uint32_t t0 = CYCLES;
    while (!(ACC_DDR_STAT & DDR_CALIB))
        if (CYCLES - t0 > DDR_TIMEOUT) return 0;
    return 1;
}

// the accelerator can run: its weights are in block RAM, or DDR2 is calibrated right now (it
// may calibrate after ddr_start gave up, or drop out if the MIG resets). Without this a layer
// would wait for weights forever
static int weights_ok(void) {
    uint32_t st = ACC_DDR_STAT;
    return !(st & DDR_PRESENT) || (st & DDR_CALIB);
}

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
    if (from_frame_ram) {
        for (uint32_t i = 0; i < FRAME_BYTES / 4; i++) d[i] = rd32(s + i);
        if (cam_on) CAM_ARM = 1;            // the next frame is captured while this one runs
    }
    wstall = 0;
    if (!weights_ok()) { run_cycles = 0; return 1; }
    for (int l = 0; l < N_LAYERS; l++) {
        if (run_layer(&layers[l])) err = 1;
        wstall += ACC_WSTALL;               // DDR2 build: cycles the layer waited for weights
        if (ck) {
            uint32_t buf = (l & 1) ? ACT_BUF0 : ACT_BUF1;
            zero_tail(buf, layer_bytes[l]);
            ck[l] = cksum(buf, layer_bytes[l]);
        }
    }
    run_cycles = CYCLES - t0;
    return err;
}

static uint32_t bcd4(uint32_t v) {
    if (v > 9999) v = 9999;
    uint32_t r = 0;
    for (int i = 0; i < 4; i++) { r |= (v % 10u) << (4 * i); v /= 10u; }
    return r;
}

// LEDs and 7-seg from the grid: objectness logit >= 0 means probability >= 0.5
static void show(uint32_t extra_leds) {
    volatile uint8_t *obj = (volatile uint8_t *)ACT_BUF0;     // channel 0 comes first
    uint32_t cols = 0, cells = 0, i = 0;
    for (int y = 0; y < GRID_H; y++)
        for (int x = 0; x < GRID_W; x++, i++)
            if (!(rd8(obj + i) & 0x80)) { cols |= 1u << x; cells++; }
    LEDS = (LEDS & 0xC000u) | cols | extra_leds | smartcam_leds();
    if ((SWITCHES >> 2) & 1) {                  // people in / out, decimal, 9999 at most
        SEG7_BLANK = 0;
        SEG7 = bcd4(cnt.n_in) << 16 | bcd4(cnt.n_out);
    } else if (!tracker_show()) {
        SEG7_BLANK = 0x0E;
        SEG7 = (frames & 0xFFFF) << 16 | (cells & 0xF);
    }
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

static int golden_test(int verbose);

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
    } else if (cmd == 'S') {
        if (getc_to(&c)) { uart_timeout(); return; }
        accel_mode_or = (c & 1) ? MODE_ZSKIP : 0;
        uart_putc('s'); uart_putc((uint8_t)(c & 1));
    } else if (cmd == 'M') {
        if (getc_to(&c)) { uart_timeout(); return; }
        uint32_t v = phy_read(c & 31);
        uart_putc('m'); uart_putc((uint8_t)v); uart_putc((uint8_t)(v >> 8));
    } else if (cmd == 'W') {
        uint32_t hdr = 0;
        for (int i = 0; i < 4; i++) {
            if (getc_to(&c)) { uart_timeout(); return; }
            hdr |= c << (8 * i);
        }
        uint32_t word = hdr & 0xFFFF, n = hdr >> 16;
        // refused before any data: the host waits for this answer before it sends the words
        if (!(ACC_DDR_STAT & DDR_PRESENT) || !weights_ok() || word + n > WEIGHT_WORDS) { uart_err(5); return; }
        uart_putc('+');
        // straight into the weight window as the bytes come: four bytes make a 32-bit write,
        // four of those a 16-byte DDR2 word (wcache gathers them)
        volatile uint32_t *d = (volatile uint32_t *)WBUF + 4 * word;
        uint32_t sum = 0, v = 0;
        for (uint32_t i = 0; i < 16 * n; i++) {
            if (getc_to(&c)) { uart_timeout(); return; }
            sum += c;
            v |= c << (8 * (i & 3));
            if ((i & 3) == 3) { d[i >> 2] = v; v = 0; }
        }
        if (getc_to(&c)) { uart_timeout(); return; }
        if (UART_STATUS & UART_RX_OVERRUN) { UART_STATUS = UART_RX_OVERRUN; uart_err(3); return; }
        while (!(ACC_DDR_STAT & DDR_WR_IDLE)) ;
        if (ACC_DDR_STAT & DDR_OVF) { ACC_DDR_STAT = DDR_OVF; uart_err(5); return; }
        if ((sum & 0xFF) != c) { uart_err(1); return; }
        uart_putc('w');
    } else if (cmd == 'T') {
        int ok = golden_test(0);
        selftest_ok = ok;
        LEDS = (LEDS & ~0xC000u) | (ok ? 0x8000u : 0x4000u);
        uart_putc('t'); uart_putc((uint8_t)ok);
        uart_put32(run_cycles);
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
        if (!weights_ok()) { uart_err(5); return; }
        infer_frame(0, 0);
        frames++;
        frame_src = "uart";
        overlay();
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

#include "people.h"

// The sender's addresses come from the packet that completed the frame (ETH_SRC), not the RX RAM:
// any other frame from the PC (mDNS, IPv6, NetBIOS, an ARP refresh) can be sitting there.
static void reply_frame(void) {
    uint8_t mac[6], ip[4];
    for (int i = 0; i < 6; i++) mac[i] = rd8(ETH_SRC + i);
    for (int i = 0; i < 4; i++) ip[i] = rd8(ETH_SRC + 8 + i);
    uint32_t port = (uint32_t)rd8(ETH_SRC + 6) << 8 | rd8(ETH_SRC + 7);
    while (ETH_STATUS & ST_TX_BUSY) ;
    TX_RAM[42] = 'R';
    tx_copy(43, (volatile uint8_t *)ACT_BUF0, GRID_BYTES);
    for (int i = 0; i < 4; i++) TX_RAM[43 + GRID_BYTES + i] = (uint8_t)(run_cycles >> (8 * i));
    udp_send(mac, ip, 5005, port, 1 + GRID_BYTES + 4);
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
        people_rx();
        ETH_STATUS = ST_RX;
    }
    if (st & ST_FRAME) {
        ETH_STATUS = ST_FRAME;
        if (!cam_on) people_saw_frame_from(ETH_SRC);   // before the copy: the next frame's packets may land
        if (infer_frame(1, 0) && !weights_ok()) return;   // DDR2 down: nothing was inferred
        frames++;
        frame_src = cam_on ? "cam" : "eth";
        overlay();
        if (!cam_on) reply_frame();             // a camera frame has no sender
        show(cam_on ? 0 : 0x2000u);
    }
}

// ---- golden self-test ---------------------------------------------------------------------
// The frame RAM powers up holding the golden frame; each layer has to match the integer model.
static int golden_test(int verbose) {
    uint32_t ck[N_LAYERS];
    for (int l = 0; l < N_LAYERS; l++) ck[l] = 0;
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
    ddr_start();                        // DDR2 build: give the MIG time to calibrate first
    int ok = selftest_ok;
    if (cold_boot || sim) ok = selftest_ok = golden_test(sim);
    cold_boot = 0;
    if (sim) {
        puts_("cycles "); putdec(run_cycles); putc_('\n');
        if (ACC_DDR_STAT & DDR_PRESENT) {
            // the frame's weight stalls, and every DDR2 word the cache fetched so far
            puts_("wstall "); putdec(wstall);
            puts_(" wfill "); putdec(ACC_WFILL); putc_('\n');
        }
        SCRATCH = ok ? SIM_PASS : SIM_FAIL;
        for (;;) ;
    }
    LEDS = ok ? 0x8000u : 0x4000u;
    SEG7_BLANK = 0x0E;
    SEG7 = 0;
    ETH_PHY = 0;                                // hold the PHY in reset a moment, then release
    for (volatile int i = 0; i < 100000; i++) ;
    ETH_PHY = phy_ctl;
    people_start();
    vga_start();
    for (;;) {
        uart_poll();
        eth_poll();
        smartcam_poll();
        people_poll();
        tracker_poll();
    }
}

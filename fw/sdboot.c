// Boot loader for the xv6 board build (guide 67, board/nexys_a7_xv6_top.sv): starts a program
// that runs from DDR2 (fw/link_ddr.ld's header at 0x8010_0000, as fw/ddrboot.c), but takes it
// from the microSD card, so the board boots xv6 on its own after power-up.
//
//   1. The card: power it up in SPI mode (the SD spec's start-up, as xv6's kernel/sd.c), read the
//      partition table, find the first partition of type 0x7F (the kernel's, os/xv6/mksdimg.py),
//      read its first sector (the image header: magic, length, entry, checksum), then the rest
//      of the image, straight into DDR2 through the data cache. If the checksum is good, start it.
//   2. No card, no kernel partition, or a bad image: if DDR2 still holds a good image (the CPU
//      reset button keeps DDR2), start that.
//   3. Otherwise wait for one over the UART, exactly as ddrboot (host/load_ddr.py).
//
// It prints what it does on the UART (the board's console, which xv6 then uses) and on the
// simulation console. LEDs: 0x1 card start-up, 0x2 reading the card (LED15..8 count 64 KiB),
// 0x4 starting, 0x8 waiting on the UART, 0x10 the card failed, 0x20 waiting for DDR2 to calibrate.
// A read error is retried (five tries a sector, the card restarted after a timeout), like the
// kernel's driver.
//
// Two harts: hart 1 parks until its msip bit, as in ddrboot.
#include "soc.h"

#define DDR_IMG   0x80100000u
#define IMG_MAX   (3u << 20)
#define IMG_MAGIC 0x5550464Au
#define PART_KERNEL 0x7F           // MBR type "reserved for experiments / own use"

// ---- the card controller (sd/rtl/sd_pkg.sv) --------------------------------------------------
#define SD_BASE    0x19000000u
#define SDR(off)   (*(volatile uint32_t *)(SD_BASE + (off)))
#define SD_ID_R    0x000
#define SD_CTRL    0x004
#define SD_CLKDIV  0x008
#define SD_ARG     0x00C
#define SD_CMD     0x010
#define SD_STATUS  0x014
#define SD_RESP0   0x018
#define SD_RESP1   0x01C
#define SD_TIMEOUT 0x024
#define SD_TOKEN   0x028
#define SD_BUF     0x800
#define SD_ID      0x53445031u     // "SDP1"
#define CTRL_PWR   (1u << 0)
#define CMD_INIT   (1u << 10)
#define ST_DONE    (1u << 1)
#define ST_ERR     (1u << 2)
#define ST_RTO     (1u << 8)
#define ST_BTO     (1u << 14)
#define ST_NOCARD  (1u << 16)
#define ST_CD      (1u << 24)
#define RT_R1 0u
#define RT_R3 3u
#define DT_NONE 0u
#define DT_READ 1u

// ---- output: the UART and the simulation console ---------------------------------------------
static void out_c(char c) {
    if (c == '\n') uart_putc('\r');
    uart_putc((uint8_t)c);
    putc_(c);
}
static void out_s(const char *s) { while (*s) out_c(*s++); }
static void out_hex(uint32_t v) { for (int i = 28; i >= 0; i -= 4) out_c("0123456789abcdef"[(v >> i) & 0xF]); }
static void out_dec(uint32_t v) {
    char b[12];
    int n = 0;
    do { b[n++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (n) out_c(b[--n]);
}

static uint32_t checksum(const volatile uint32_t *w, uint32_t n) {
    uint32_t s = 0;
    for (uint32_t i = 0; i < n; i++) s = ((s << 1) | (s >> 31)) + w[i];
    return s;
}

static int image_ok(void) {
    const volatile uint32_t *h = (const volatile uint32_t *)DDR_IMG;
    uint32_t len = h[1];
    if (h[0] != IMG_MAGIC || len < 32 || len > IMG_MAX || (len & 15)) return 0;
    return checksum(h + 4, (len - 16) / 4) == h[3];
}

// ---- the card ---------------------------------------------------------------------------------
static int hc;                     // block addresses (SDHC/SDXC), else byte addresses

static uint32_t sdcmd(uint32_t idx, uint32_t arg, uint32_t rt, uint32_t dt) {
    uint32_t st;
    SDR(SD_ARG) = arg;
    SDR(SD_CMD) = idx | (rt << 6) | (dt << 8);
    while (!((st = SDR(SD_STATUS)) & ST_DONE)) ;
    SDR(SD_STATUS) = ST_DONE;
    return st;
}
static uint32_t r1(void) { return SDR(SD_RESP0) & 0xff; }
static int cmd_ok(uint32_t idx, uint32_t arg, uint32_t rt, uint32_t dt, uint32_t r) {
    uint32_t st = sdcmd(idx, arg, rt, dt);
    return !(st & ST_ERR) && r1() == r;
}

// the SD spec's SPI start-up, step for step kernel/sd.c's sdstart() (see the comments there)
static int sdstart(void) {
    int i, v2;
    // Power off for a while first (>= 4 ms at 50 MHz), always: after the CPU reset button the
    // controller's PWR bit reads 0, but the card was powered until the reset a moment ago and may
    // have been in the middle of a command. The spec (6.4.1.2) wants the supply under 0.5 V for
    // 1 ms; how fast the board's supply falls is unmeasured, as in kernel/sd.c.
    SDR(SD_CTRL) = 0;
    for (i = 0; i < 200000; i++) (void)SDR(SD_ID_R);
    SDR(SD_CLKDIV) = 124;                   // CLKDIV's reset value: 400 kHz at 100 MHz, 200 at 50
    SDR(SD_CTRL) = CTRL_PWR;
    if (!(SDR(SD_STATUS) & ST_CD)) return -1;
    for (i = 0; i < 180; i++) {             // >= 36 ms: the supply's ramp + 1 ms, then the clocks
        SDR(SD_CMD) = CMD_INIT;
        while (!(SDR(SD_STATUS) & ST_DONE)) ;
        SDR(SD_STATUS) = ST_DONE;
    }
    // CMD0. Nothing ever answering (every try a response timeout) is an empty slot: the board
    // top ignores the card-detect pin by default (SD_CD_PIN), so that is how an empty slot shows.
    int quiet = 1;
    for (i = 0; ; i++) {
        uint32_t st = sdcmd(0, 0, RT_R1, DT_NONE);
        if (!(st & ST_ERR) && r1() == 0x01) break;
        if (!(st & ST_RTO)) quiet = 0;
        if (i == 9) return quiet ? -1 : -2;
    }
    if (sdcmd(8, 0x1AA, RT_R3, DT_NONE) & ST_ERR) return -3;
    v2 = (r1() & 0x04) == 0;
    if (v2 && (SDR(SD_RESP1) & 0xfff) != 0x1AA) return -3;
    for (i = 0; ; i++) {
        sdcmd(55, 0, RT_R1, DT_NONE);
        if (cmd_ok(41, v2 ? (1u << 30) : 0, RT_R1, DT_NONE, 0x00)) break;
        if (i == 4000) return -4;
    }
    if (!cmd_ok(58, 0, RT_R3, DT_NONE, 0x00)) return -5;
    hc = v2 && ((SDR(SD_RESP1) >> 30) & 1);
    if (!cmd_ok(59, 1, RT_R1, DT_NONE, 0x00)) return -6;       // CRCs on
    if (!hc && !cmd_ok(16, 512, RT_R1, DT_NONE, 0x00)) return -7;
    SDR(SD_CLKDIV) = 1;                     // clk / 4: 25 MHz at 100, 12.5 at 50 (the spec's limit is 25)
    return 0;
}

// one sector into memory, word by word (dst is word aligned); 0 = good
static int sdread(uint32_t sec, volatile uint32_t *dst) {
    for (int try = 0; try < 5; try++) {
        uint32_t st = sdcmd(17, hc ? sec : sec * 512, RT_R1, DT_READ);
        if (!(st & ST_ERR) && r1() == 0) {
            for (int i = 0; i < 128; i++) dst[i] = SDR(SD_BUF + 4 * i);
            return 0;
        }
        out_s("sdboot: sector "); out_dec(sec); out_s(" read failed, status 0x"); out_hex(st);
        out_s(", retrying\n");
        if ((st & (ST_RTO | ST_BTO | ST_NOCARD)) && sdstart() < 0) return -1;
    }
    return -1;
}

static uint32_t sec0[128];

// the kernel off the card into DDR2; 0 = a good image is there now
static int load_from_card(void) {
    if (SDR(SD_ID_R) != SD_ID) { out_s("sdboot: no card controller in this build\n"); return -1; }
    SDR(SD_TIMEOUT) = 2 * (SDR(SD_TIMEOUT) & 0xffffff);       // as kernel/sd.c
    LEDS = 0x1;
    int e = sdstart();
    if (e < 0) {
        out_s(e == -1 ? "sdboot: no card in the slot (or it does not answer)\n" : "sdboot: the card did not start (step ");
        if (e != -1) { out_dec((uint32_t)-e); out_s(")\n"); }
        SDR(SD_CTRL) = 0;
        return -1;
    }
    out_s(hc ? "sdboot: SDHC card\n" : "sdboot: SDSC card\n");
    if (sdread(0, sec0)) return -1;
    const uint8_t *m = (const uint8_t *)sec0;
    uint32_t base = 0, nsec = 0;
    if (m[510] == 0x55 && m[511] == 0xAA)
        for (int i = 0; i < 4; i++) {
            const uint8_t *p = m + 446 + 16 * i;
            if (p[4] == PART_KERNEL) {
                base = p[8] | p[9] << 8 | p[10] << 16 | (uint32_t)p[11] << 24;
                nsec = p[12] | p[13] << 8 | p[14] << 16 | (uint32_t)p[15] << 24;
                break;
            }
        }
    if (!nsec) { out_s("sdboot: no kernel partition (type 0x7F) on the card\n"); return -1; }
    volatile uint32_t *d = (volatile uint32_t *)DDR_IMG;
    LEDS = 0x2;
    if (sdread(base, d)) return -1;
    uint32_t len = d[1];
    if (d[0] != IMG_MAGIC || len < 32 || len > IMG_MAX || (len & 15) || (len + 511) / 512 > nsec) {
        out_s("sdboot: no image in the kernel partition\n");
        return -1;
    }
    out_s("sdboot: loading "); out_dec(len); out_s(" bytes from sector "); out_dec(base); out_s("\n");
    for (uint32_t s = 1; s < (len + 511) / 512; s++) {
        if (sdread(base + s, d + 128 * s)) return -1;
        LEDS = 0x2 | ((s >> 7) << 8);
    }
    if (!image_ok()) { out_s("sdboot: bad checksum\n"); return -1; }
    return 0;
}

static uint8_t uart_getc(void) {
    while (!(UART_STATUS & UART_RX_VALID)) ;
    return (uint8_t)UART_DATA;
}

static void load_over_uart(void) {
    volatile uint8_t *p = (volatile uint8_t *)DDR_IMG;
    for (;;) {
        while (uart_getc() != 'L') ;
        uint32_t len = 0;
        for (int i = 0; i < 4; i++) len |= (uint32_t)uart_getc() << (8 * i);
        if (len > IMG_MAX) { uart_putc('E'); continue; }
        for (uint32_t i = 0; i < len; i++) p[i] = uart_getc();
        if (image_ok()) { uart_putc('K'); return; }
        uart_putc('E');
    }
}

#define CLINT_MSIP1 (*(volatile uint32_t *)0x1F000004u)

static void start(void) {
    const volatile uint32_t *h = (const volatile uint32_t *)DDR_IMG;
    uint32_t entry = h[2];
    __asm__ volatile ("fence.i" ::: "memory");
    ((void (*)(void))entry)();
    for (;;) ;
}

void main(void) {
    uint32_t hart;
    __asm__ volatile ("csrr %0, mhartid" : "=r"(hart));
    if (hart) {
        while (!(CLINT_MSIP1 & 1)) ;
        CLINT_MSIP1 = 0;
        start();
    }
    UART_IRQ_EN = 0;                         // xv6 turns on what it wants
    out_s("\nsdboot: JFPU xv6 board boot loader\n");
    // DDR2 first: until the MIG has calibrated, the bridge holds every request and the first
    // access to DDR2 never finishes, so say so before trying (the UART sends on by itself while
    // the CPU waits). A board stuck here shows this line last and LED 0x20.
    out_s("sdboot: waiting for DDR2 (stuck here = the DDR2 controller did not calibrate)\n");
    LEDS = 0x20;
    (void)*(const volatile uint32_t *)DDR_IMG;        // a cache miss: a read from DDR2
    out_s("sdboot: DDR2 ready\n");
    if (load_from_card() == 0) {
        out_s("sdboot: kernel from the card\n");
    } else if (image_ok()) {
        LEDS = 0x10;
        out_s("sdboot: kernel still in DDR2 from before the reset\n");
    } else {
        LEDS = 0x18;
        out_s("sdboot: no image in DDR2, waiting on the UART\n");
        load_over_uart();
    }
    const volatile uint32_t *h = (const volatile uint32_t *)DDR_IMG;
    out_s("sdboot: starting at 0x"); out_hex(h[2]); out_s("\n");
    LEDS = 0x4;
    start();
}

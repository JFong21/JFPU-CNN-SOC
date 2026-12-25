// Boot loader for programs that run from DDR2 (guide 37). It lives in the on-chip memory at 0
// (the core starts there), and the program it starts lives in DDR2 at 0x8010_0000
// (fw/link_ddr.ld), reached through the CPU's caches.
//
//   1. If DDR2 already holds a good image (the header's magic, a sane length, the checksum
//      over the rest), start it. That is the simulation (the DDR2 model starts out with the
//      image), and a board after a reset: DDR2 keeps its contents while the FPGA stays
//      configured.
//   2. Otherwise wait for one over the UART (host/load_ddr.py): 'L', the length (4 bytes, little
//      endian), then the image. It is stored through the data cache, then checked, and the
//      loader answers 'K' (good) or 'E' (bad checksum: send it again).
//   3. fence.i, then jump to the entry point. The image was written as data: with a write-back
//      data cache some of it is still only in the cache, and the instruction cache could hold
//      lines from before. fence.i writes the dirty lines back and empties the instruction cache,
//      so what gets fetched is the image just written.
// Progress goes to the simulation console (and LEDs: 0x1 checking, 0x2 loading, 0x4 starting).
//
// Two harts (HARTS = 2, guide 42): both start here, each in its own on-chip memory. Hart 1 does
// none of the above: it waits until its msip bit in the shared CLINT is set, clears it, and
// jumps to the same entry point. The program decides when: one written for two harts sets it
// once it is ready for hart 1 (xv6 after clearing .bss, fw/smptest.c after its setup); any
// other never does, and hart 1 stays here. On one hart mhartid is 0 and nothing changes.
#include "soc.h"

#define DDR_IMG   0x80100000u
#define IMG_MAX   (3u << 20)
#define IMG_MAGIC 0x5550464Au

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

static void hart1_park(void) {
    while (!(CLINT_MSIP1 & 1)) ;
    CLINT_MSIP1 = 0;
    const volatile uint32_t *h = (const volatile uint32_t *)DDR_IMG;
    uint32_t entry = h[2];
    __asm__ volatile ("fence.i" ::: "memory");
    ((void (*)(void))entry)();
    for (;;) ;
}

void main(void) {
    uint32_t hart;
    __asm__ volatile ("csrr %0, mhartid" : "=r"(hart));
    if (hart) hart1_park();
    LEDS = 0x1;
    puts_("ddrboot: ");
    if (!image_ok()) {
        puts_("no image in DDR2, waiting on the UART\n");
        LEDS = 0x2;
        load_over_uart();
    }
    const volatile uint32_t *h = (const volatile uint32_t *)DDR_IMG;
    uint32_t entry = h[2];
    puts_("image "); putdec(h[1]); puts_(" bytes, starting at 0x"); puthex(entry); putc_('\n');
    LEDS = 0x4;
    __asm__ volatile ("fence.i" ::: "memory");
    ((void (*)(void))entry)();
    for (;;) ;
}

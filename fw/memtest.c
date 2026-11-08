// M2: bus-side memory test of every accelerator buffer and the image ROM.
//   act buf 0/1   destructive: address-unique pattern, its inverse, byte and halfword lanes
//   weight buf    saved into act buf 0, tested the same way, restored, checksum compared
//   bias RAM      saved into act buf 1, likewise
//   image ROM     checksum equals the export's, and writes are dropped
// 7-seg shows "600d" + error count 0 on success, "bad" + count otherwise. In
// simulation (SW15) the result ends the run.
#include "soc.h"
#include "model_params.h"

static int errors;

static uint32_t next(uint32_t x) {                       // xorshift32
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return x;
}

static void fail(const char *what, uint32_t addr, uint32_t got, uint32_t want) {
    if (errors < 8) {
        puts_(what); puts_(" @"); puthex(addr);
        puts_(" got "); puthex(got); puts_(" want "); puthex(want); putc_('\n');
    }
    errors++;
}

static void test_words(const char *name, uint32_t base, uint32_t bytes, uint32_t seed) {
    volatile uint32_t *p = (volatile uint32_t *)base;
    uint32_t n = bytes >> 2, x;
    for (int pass = 0; pass < 2; pass++) {
        uint32_t inv = pass ? 0xFFFFFFFFu : 0;
        x = seed;
        for (uint32_t i = 0; i < n; i++) { x = next(x); p[i] = x ^ inv; }
        x = seed;
        for (uint32_t i = 0; i < n; i++) {
            x = next(x);
            uint32_t got = p[i];
            if (got != (x ^ inv)) fail(name, base + 4 * i, got, x ^ inv);
        }
    }
}

static void test_lanes(const char *name, uint32_t base, uint32_t bytes) {
    volatile uint32_t *w = (volatile uint32_t *)base;
    volatile uint8_t  *b = (volatile uint8_t *)base;
    volatile uint16_t *h = (volatile uint16_t *)base;
    uint32_t n = bytes >> 2;
    for (uint32_t i = 0; i < n; i++) w[i] = 0x11111111u;
    for (uint32_t i = 0; i < bytes; i++) b[i] = (uint8_t)(i ^ 0x5A);
    for (uint32_t i = 0; i < n; i++) {
        uint32_t a = 4 * i, want = 0;
        for (int k = 3; k >= 0; k--) want = (want << 8) | (uint8_t)((a + k) ^ 0x5A);
        uint32_t got = w[i];
        if (got != want) fail(name, base + a, got, want);
    }
    for (uint32_t i = 0; i < (bytes >> 1); i += 2) h[i] = (uint16_t)(0xC000u | i);   // even halves only
    for (uint32_t i = 0; i < n; i++) {
        uint32_t a = 4 * i;
        uint32_t want = (0xC000u | (2 * i)) |
                        ((uint32_t)(uint8_t)((a + 2) ^ 0x5A) << 16) |
                        ((uint32_t)(uint8_t)((a + 3) ^ 0x5A) << 24);
        uint32_t got = w[i];
        if (got != want) fail(name, base + a, got, want);
        uint32_t gb = b[a + 3];
        if (gb != (uint8_t)((a + 3) ^ 0x5A)) fail(name, base + a + 3, gb, (uint8_t)((a + 3) ^ 0x5A));
    }
}

static uint32_t cksum(uint32_t base, uint32_t bytes) {
    volatile uint32_t *p = (volatile uint32_t *)base;
    uint32_t h = 0;
    for (uint32_t i = 0; i < (bytes >> 2); i++) h = ((h << 5) | (h >> 27)) ^ p[i];
    return h;
}

static void copy(uint32_t dst, uint32_t src, uint32_t bytes) {
    volatile uint32_t *d = (volatile uint32_t *)dst, *s = (volatile uint32_t *)src;
    for (uint32_t i = 0; i < (bytes >> 2); i++) d[i] = s[i];
}

static void test_saved(const char *name, uint32_t base, uint32_t bytes, uint32_t save, uint32_t seed) {
    uint32_t before = cksum(base, bytes);
    copy(save, base, bytes);
    test_words(name, base, bytes, seed);
    test_lanes(name, base, bytes);
    copy(base, save, bytes);
    uint32_t after = cksum(base, bytes);
    if (after != before) fail(name, base, after, before);
}

void main(void) {
    int sim = (SWITCHES >> 15) & 1;
    SEG7_BLANK = 0;
    SEG7 = 0x88888888u;
    test_words("act0", ACT_BUF0, ACT_BYTES, 1);
    test_words("act1", ACT_BUF1, ACT_BYTES, 2);
    // the two buffers must not alias each other
    test_words("act0", ACT_BUF0, ACT_BYTES, 3);
    test_words("act1", ACT_BUF1, ACT_BYTES, 4);
    {
        uint32_t x = 3;
        volatile uint32_t *p = (volatile uint32_t *)ACT_BUF0;
        for (uint32_t i = 0; i < ACT_BYTES / 4; i++) {
            x = next(x);
            if (p[i] != (x ^ 0xFFFFFFFFu)) { fail("alias", ACT_BUF0 + 4 * i, p[i], x ^ 0xFFFFFFFFu); break; }
        }
    }
    test_lanes("act0", ACT_BUF0, ACT_BYTES);
    test_lanes("act1", ACT_BUF1, ACT_BYTES);
    test_saved("wbuf", WBUF, WBUF_BYTES, ACT_BUF0, 5);
    test_saved("bias", BIAS_RAM, BIAS_BYTES, ACT_BUF1, 6);

    uint32_t rom = cksum(IMG_ROM, N_IMAGES * IMG_BYTES);
    if (rom != GOLDEN_ROM_CKSUM) fail("rom", IMG_ROM, rom, GOLDEN_ROM_CKSUM);
    REG(IMG_ROM) = 0;
    if (cksum(IMG_ROM, N_IMAGES * IMG_BYTES) != GOLDEN_ROM_CKSUM) fail("rom write", IMG_ROM, 0, 0);
    if (REG(IMG_ROM + 0x1FFFC) != 0) fail("rom tail", IMG_ROM + 0x1FFFC, REG(IMG_ROM + 0x1FFFC), 0);

    SEG7 = (errors ? 0xBAD00000u : 0x600D0000u) | (errors & 0xFFFF);
    LEDS = errors ? 0x4000u : 0x8000u;
    puts_("memtest: "); putdec(errors); puts_(" errors\n");
    if (sim) SCRATCH = errors ? SIM_FAIL : SIM_PASS;
    for (;;) ;
}

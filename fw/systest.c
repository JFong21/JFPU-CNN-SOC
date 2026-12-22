// SoC system test: the real core drives every slave the way firmware does, and the
// accelerator is checked against a reference computed on the core itself.
//   lanes    sb/sh/sw then lb/lbu/lh/lhu/lw at every offset, on every RAM-like slave
//   default  an unmapped address reads 0xDEAD_BEEF (sign-extended through lb/lh) and
//            drops writes
//   rom      byte and halfword loads from the image ROM agree with word loads
//   accel    a rejected descriptor; SOFT_RST in the middle of a run; then random
//            requant and raw layers whose every output is compared with a C model
//   uart     bytes looped back by the testbench (+uart_loop) come back in order
// Each check prints "@cov <bin>" when it passes (dv/scripts/fw_cov.py turns those into
// functional coverage) and the run ends PASS only if all of them pass.
#include "soc.h"

static int errors;
static uint32_t rs = 0x1234567u;

static uint32_t rnd(void) {                                  // xorshift32
    rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5;
    return rs;
}

static void fail(const char *what, uint32_t a, uint32_t got, uint32_t want) {
    if (errors < 10) {
        puts_("FAIL "); puts_(what); puts_(" @"); puthex(a);
        puts_(" got "); puthex(got); puts_(" want "); puthex(want); putc_('\n');
    }
    errors++;
}

static void covbin(const char *b) { puts_("@cov "); puts_(b); putc_('\n'); }

#define V8(a)  (*(volatile uint8_t *)(a))
#define V16(a) (*(volatile uint16_t *)(a))
#define VS8(a)  (*(volatile int8_t *)(a))
#define VS16(a) (*(volatile int16_t *)(a))

// ---- byte and halfword lanes ------------------------------------------------------
static void lanes(uint32_t base, int words) {
    for (int w = 0; w < words; w++) {
        uint32_t a = base + 4 * w;
        uint32_t v = rnd();
        REG(a) = v;
        for (int i = 0; i < 4; i++) {
            uint8_t b = (uint8_t)(v >> (8 * i));
            if (V8(a + i) != b) fail("lbu", a + i, V8(a + i), b);
            if ((int32_t)VS8(a + i) != (int32_t)(int8_t)b) fail("lb", a + i, (uint32_t)(int32_t)VS8(a + i), (uint32_t)(int32_t)(int8_t)b);
        }
        for (int i = 0; i < 4; i += 2) {
            uint16_t h = (uint16_t)(v >> (8 * i));
            if (V16(a + i) != h) fail("lhu", a + i, V16(a + i), h);
            if ((int32_t)VS16(a + i) != (int32_t)(int16_t)h) fail("lh", a + i, (uint32_t)(int32_t)VS16(a + i), (uint32_t)(int32_t)(int16_t)h);
        }
        // byte stores, one lane at a time
        for (int i = 0; i < 4; i++) {
            uint8_t b = (uint8_t)rnd();
            V8(a + i) = b;
            v = (v & ~(0xFFu << (8 * i))) | ((uint32_t)b << (8 * i));
            if (REG(a) != v) fail("sb", a + i, REG(a), v);
        }
        for (int i = 0; i < 4; i += 2) {
            uint16_t h = (uint16_t)rnd();
            V16(a + i) = h;
            v = (v & ~(0xFFFFu << (8 * i))) | ((uint32_t)h << (8 * i));
            if (REG(a) != v) fail("sh", a + i, REG(a), v);
        }
    }
}

// ---- reference conv + requant, the integer model of ml/intmodel.py ------------------
#define MAXIN  512
#define MAXW   (24 * 72)
static int8_t  xin[MAXIN];
static int8_t  wk[MAXW];                 // [Cout][K], k = c*KH*KW + r*KW + s
static int32_t bs[24];

static int32_t acc_at(int H, int W, int C, int KH, int KW, int f, int y, int x) {
    int K = C * KH * KW;
    int32_t acc = bs[f];
    int k = 0;
    for (int c = 0; c < C; c++)
        for (int r = 0; r < KH; r++)
            for (int s = 0; s < KW; s++, k++)
                acc += (int32_t)xin[(c * H + y + r) * W + x + s] * (int32_t)wk[f * K + k];
    return acc;
}

static int8_t requant(int32_t acc, uint32_t M, uint32_t S, int relu) {
    int64_t p = (int64_t)acc * (int64_t)M;
    if (S) p = (p + ((int64_t)1 << (S - 1))) >> S;
    int64_t lo = relu ? 0 : -128;
    if (p > 127) p = 127;
    if (p < lo) p = lo;
    return (int8_t)p;
}

static int layer(int H, int W, int C, int KH, int KW, int Cout, int in_buf, int raw,
                 uint32_t M, uint32_t S, int relu) {
    int e0 = errors;
    int K = C * KH * KW, n_nt = (Cout + 7) >> 3;
    int Ho = H - KH + 1, Wo = W - KW + 1;
    uint32_t in = in_buf ? ACT_BUF1 : ACT_BUF0, out = in_buf ? ACT_BUF0 : ACT_BUF1;
    for (int i = 0; i < C * H * W; i++) { xin[i] = (int8_t)rnd(); V8(in + i) = (uint8_t)xin[i]; }
    for (int i = 0; i < Cout * K; i++) wk[i] = (int8_t)rnd();
    // weight word nt*K + k, byte lane f: kernel nt*8 + f (spec 6.1); byte stores
    for (int nt = 0; nt < n_nt; nt++)
        for (int k = 0; k < K; k++)
            for (int f = 0; f < 8; f++) {
                int ker = nt * 8 + f;
                V8(WBUF + 8 * (nt * K + k) + f) = ker < Cout ? (uint8_t)wk[ker * K + k] : 0;
            }
    for (int j = 0; j < n_nt * 8; j++) {
        bs[j] = j < Cout ? (int32_t)(rnd() & 0x3FFF) - 0x2000 : 0;
        REG(BIAS_RAM + 4 * j) = (uint32_t)bs[j];
    }
    ACC_SHAPE_IN = (uint32_t)H | (uint32_t)W << 8 | (uint32_t)C << 16;
    ACC_SHAPE_K  = (uint32_t)KH | (uint32_t)KW << 4 | (uint32_t)Cout << 8;
    ACC_MODE     = (uint32_t)in_buf | (uint32_t)(1 - in_buf) << 1 | (uint32_t)raw << 2;
    ACC_W_BASE   = 0;
    ACC_B_BASE   = 0;
    ACC_REQ_M    = M;
    ACC_REQ_CFG  = S | (uint32_t)relu << 8;
    ACC_CTRL     = CTRL_START;
    uint32_t st;
    while (!((st = ACC_STATUS) & STATUS_DONE)) ;
    if (st & STATUS_ERR) fail("layer ERR", ACC_BASE + 4, st, 2);
    if (raw) {
        for (int f = 0; f < Cout; f++) {
            uint32_t want = (uint32_t)acc_at(H, W, C, KH, KW, f, 0, 0);
            if (ACC_SCORE(f) != want) fail("score", ACC_BASE + 0x40 + 4 * f, ACC_SCORE(f), want);
        }
    } else {
        for (int f = 0; f < Cout; f++)
            for (int y = 0; y < Ho; y++)
                for (int x = 0; x < Wo; x++) {
                    int8_t want = requant(acc_at(H, W, C, KH, KW, f, y, x), M, S, relu);
                    uint32_t a = out + (uint32_t)((f * Ho + y) * Wo + x);
                    if (VS8(a) != want) fail("output", a, (uint32_t)VS8(a), (uint32_t)want);
                }
    }
    return errors == e0;
}

static int uart_loop(int n) {
    int e0 = errors;
    uint8_t sent[64];
    while (UART_STATUS & UART_RX_VALID) (void)UART_DATA;      // stale bytes
    for (int i = 0; i < n; i++) {
        sent[i] = (uint8_t)rnd();
        uart_putc(sent[i]);
    }
    for (int i = 0; i < n; i++) {
        uint32_t t = 0;
        while (!(UART_STATUS & UART_RX_VALID))
            if (++t > 200000) { fail("uart timeout", UART_BASE, (uint32_t)i, (uint32_t)n); return 0; }
        uint32_t b = UART_DATA;
        if (b != sent[i]) fail("uart loop", UART_BASE, b, sent[i]);
    }
    if (UART_STATUS & UART_RX_OVERRUN) fail("uart overrun", UART_BASE + 4, UART_STATUS, 0);
    return errors == e0;
}

void main(void) {
    // lanes on every RAM-like slave, and the GPIO registers
    int e = errors;
    lanes(ACT_BUF0 + 0x100, 4); lanes(ACT_BUF1 + 0x1FF0, 4); lanes(WBUF + 0x40, 4);
    lanes(WBUF + 0x1FF0, 4); lanes(BIAS_RAM + 0xF0, 4);
    lanes(GPIO_BASE + 0x00, 1); lanes(GPIO_BASE + 0x08, 1);      // LEDS, SEG7
    if (errors == e) { covbin("soc:fw:byte_lanes"); covbin("soc:fw:half_lanes"); }
    LEDS = 0;

    // default slave, through every load width
    e = errors;
    static const uint32_t holes[] = {0x18000000u, 0x1E000ABCu & ~3u, 0x11001000u, 0x17000100u, 0x16000100u};
    for (unsigned i = 0; i < sizeof holes / sizeof holes[0]; i++) {
        uint32_t a = holes[i];
        REG(a) = 0x12345678u;
        if (REG(a) != 0xDEADBEEFu) fail("default lw", a, REG(a), 0xDEADBEEFu);
        if (V8(a) != 0xEF) fail("default lbu", a, V8(a), 0xEF);
        if ((uint32_t)(int32_t)VS8(a + 1) != 0xFFFFFFBEu) fail("default lb", a, (uint32_t)(int32_t)VS8(a + 1), 0xFFFFFFBEu);
        if ((uint32_t)(int32_t)VS16(a + 2) != 0xFFFFDEADu) fail("default lh", a, (uint32_t)(int32_t)VS16(a + 2), 0xFFFFDEADu);
    }
    if (errors == e) covbin("soc:fw:default");

    // image ROM: narrow loads agree with word loads, writes are dropped
    e = errors;
    for (uint32_t a = IMG_ROM + 780; a < IMG_ROM + 800; a += 4) {
        uint32_t w = REG(a);
        for (int i = 0; i < 4; i++)
            if (V8(a + i) != (uint8_t)(w >> (8 * i))) fail("rom lbu", a + i, V8(a + i), (uint8_t)(w >> (8 * i)));
        if (V16(a + 2) != (uint16_t)(w >> 16)) fail("rom lhu", a + 2, V16(a + 2), w >> 16);
        V8(a) = (uint8_t)~w;
        if (REG(a) != w) fail("rom write", a, REG(a), w);
    }
    if (REG(IMG_ROM + 4 * 19600) != 0) fail("rom past end", IMG_ROM + 4 * 19600, REG(IMG_ROM + 4 * 19600), 0);
    if (errors == e) covbin("soc:fw:rom");

    // a rejected descriptor
    e = errors;
    ACC_SHAPE_IN = 28 | 28 << 8 | 1 << 16;
    ACC_SHAPE_K  = 0 | 3 << 4 | 8 << 8;                   // KH = 0
    ACC_MODE     = 2;
    ACC_CTRL     = CTRL_START;
    uint32_t st;
    while (!((st = ACC_STATUS) & STATUS_DONE)) ;
    if ((st & 7) != 6) fail("err status", ACC_BASE + 4, st, 6);
    if (ACC_CYCLES != 4) fail("err cycles", ACC_BASE + 8, ACC_CYCLES, 4);
    if (errors == e) covbin("soc:fw:err");

    // SOFT_RST in the middle of a long run. BUSY drops one cycle after the CTRL write,
    // so firmware reads STATUS once before it touches a buffer; from then on nothing
    // the engine had in flight may land on top of the bus writes
    e = errors;
    ACC_SHAPE_IN = 28 | 28 << 8 | 8 << 16;
    ACC_SHAPE_K  = 3 | 3 << 4 | 8 << 8;
    ACC_MODE     = 2;
    ACC_REQ_M    = 1;
    ACC_REQ_CFG  = 0;
    ACC_CTRL     = CTRL_START;
    for (int i = 0; i < 300; i++) (void)ACC_STATUS;
    ACC_CTRL = CTRL_SOFT_RST;
    (void)ACC_STATUS;
    for (uint32_t a = ACT_BUF1; a < ACT_BUF1 + 64; a += 4) REG(a) = 0xC0DEC0DEu;
    for (int i = 0; i < 20; i++) (void)ACC_STATUS;
    if ((ACC_STATUS & 7) != 0) fail("soft_rst status", ACC_BASE + 4, ACC_STATUS, 0);
    for (uint32_t a = ACT_BUF1; a < ACT_BUF1 + 64; a += 4)
        if (REG(a) != 0xC0DEC0DEu) fail("write after soft_rst", a, REG(a), 0xC0DEC0DEu);
    if (errors == e) covbin("soc:fw:soft_rst");

    // random layers against the C model
    int ok = 1;
    for (int t = 0; t < 6; t++) {
        int KH = 1 + (int)(rnd() % 3), KW = 1 + (int)(rnd() % 3);
        int H = KH + (int)(rnd() % 5), W = KW + (int)(rnd() % 10), C = 1 + (int)(rnd() % 3);
        int Cout = 1 + (int)(rnd() % 20);
        if (C * H * W > MAXIN || Cout * C * KH * KW > MAXW) continue;
        ok &= layer(H, W, C, KH, KW, Cout, t & 1, 0, 1 + (rnd() & 0xFFFF) % 0xFFFF, 10 + rnd() % 8, (int)(t >> 1) & 1);
    }
    if (ok) covbin("soc:fw:layer");
    ok = layer(3, 3, 4, 3, 3, 16, 1, 1, 0, 0, 0) & layer(2, 5, 3, 2, 5, 11, 0, 1, 0, 0, 0);
    if (ok) covbin("soc:fw:raw");

    // UART loopback through the testbench
    if (uart_loop(48)) covbin("soc:fw:uart_loop");

    puts_(errors ? "systest: FAIL\n" : "systest: all checks passed\n");
    SCRATCH = errors ? SIM_FAIL : SIM_PASS;
    for (;;) ;
}

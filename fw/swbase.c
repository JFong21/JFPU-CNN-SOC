// M7 baseline: the same network computed entirely in software on the RV32I core,
// for the speedup number. Same data placement as the accelerated path (image in
// act buf 0, weights and bias read from the accelerator's buffers over the bus),
// same integer arithmetic, so the scores must equal the integer model's exactly.
// Built for rv32i (no M extension) that's the point: every multiply is software.
// swbase_m is this file again, built for rv32im with -DLIBGCC_MUL, so '*' is the core's
// hardware mul (rv32i_mdu, 4 cycles) - fw/Makefile
#include "soc.h"
#include "model_params.h"
#include "golden_scores.h"

static const layer_desc_t L_CONV1 = CONV1_DESC;
static const layer_desc_t L_CONV2 = CONV2_DESC;
static const layer_desc_t L_FC    = FC_DESC;

// int8 x int8 without an M extension. libgcc's __mulsi3 walks all 32 bits of a
// sign-extended operand; this walks only |b|'s 7 bits, which is what a hand-tuned
// software conv would do. -DLIBGCC_MUL uses plain '*' instead.
static inline int32_t mul8(int32_t a, int32_t b) {
#ifdef LIBGCC_MUL
    return a * b;
#else
    uint32_t ub = b < 0 ? (uint32_t)-b : (uint32_t)b;
    int32_t r = 0;
    while (ub) {
        if (ub & 1) r += a;
        a <<= 1;
        ub >>= 1;
    }
    return b < 0 ? -r : r;
#endif
}

static int8_t requant(int32_t acc, uint32_t m, uint32_t s, int relu) {
    int64_t p = (int64_t)acc * (int64_t)m;
    if (s) p = (p + ((int64_t)1 << (s - 1))) >> s;
    int64_t lo = relu ? 0 : -128;
    if (p > 127) p = 127;
    if (p < lo) p = lo;
    return (int8_t)p;
}

// one layer, scalar, written the way you would for speed on RV32I: all address
// math by pointer increments (strides precomputed once per layer), so the only
// multiplies left in the hot loop are the MACs themselves. raw: results to out32
static void conv(const layer_desc_t *d, uint32_t src, uint32_t dst, int32_t *out32) {
    volatile int8_t *out = (volatile int8_t *)dst;
    volatile int32_t *bias = (volatile int32_t *)BIAS_RAM;
    int H = d->shape_in & 0xFF, W = (d->shape_in >> 8) & 0xFF, C = (d->shape_in >> 16) & 0x1FF;
    int KH = d->shape_k & 0xF, KW = (d->shape_k >> 4) & 0xF, CO = (d->shape_k >> 8) & 0xFF;
    int HO = d->h_out, WO = d->w_out;
    int K = C * KH * KW, HW = H * W;               // once per layer
    int raw = (d->mode >> 2) & 1, relu = (d->req_cfg >> 8) & 1, S = d->req_cfg & 0x1F;
    int row_skip = W - KW, ch_skip = HW - KH * W;  // pointer steps inside the window
    volatile uint8_t *wtile = (volatile uint8_t *)WBUF + 8 * d->w_base;
    for (int f = 0; f < CO; f++) {
        if (f && !(f & 7)) wtile += 8 * K;
        volatile int8_t *wlane = (volatile int8_t *)wtile + (f & 7);
        int32_t b = bias[d->b_base + f];
        volatile int8_t *rowp = (volatile int8_t *)src;
        for (int y = 0; y < HO; y++, rowp += W) {
            volatile int8_t *xp = rowp;
            for (int x = 0; x < WO; x++, xp++) {
                int32_t acc = b;
                volatile int8_t *a = xp, *w = wlane;
                for (int c = 0; c < C; c++, a += ch_skip)
                    for (int r = 0; r < KH; r++, a += row_skip)
                        for (int s = 0; s < KW; s++, a++, w += 8)
                            acc += mul8(*a, *w);
                if (raw) out32[f] = acc;
                else *out++ = requant(acc, d->req_m, S, relu);
            }
        }
    }
}

static void maxpool_2x2(uint32_t src, uint32_t dst, int h, int w, int c) {
    volatile int8_t *in = (volatile int8_t *)src, *out = (volatile int8_t *)dst;
    int ho = h >> 1, wo = w >> 1;
    for (int ch = 0; ch < c; ch++)
        for (int oy = 0; oy < ho; oy++)
            for (int ox = 0; ox < wo; ox++) {
                volatile int8_t *p = in + (ch * h + 2 * oy) * w + 2 * ox;
                int8_t m = p[0];
                if (p[1] > m) m = p[1];
                if (p[w] > m) m = p[w];
                if (p[w + 1] > m) m = p[w + 1];
                *out++ = m;
            }
}

void main(void) {
    int bad = 0;
    int n = (SWITCHES >> 8) & 0x7F;           // SW14..8: images to run (0 = 2)
    if (!n) n = 2;
    for (int i = 0; i < n; i++) {
        int32_t sc[16];
        volatile uint32_t *s = (volatile uint32_t *)(IMG_ROM + i * IMG_BYTES);
        volatile uint32_t *dd = (volatile uint32_t *)ACT_BUF0;
        uint32_t t0 = CYCLES;
        for (int k = 0; k < IMG_BYTES / 4; k++) dd[k] = s[k];
        uint32_t t1 = CYCLES;
        conv(&L_CONV1, ACT_BUF0, ACT_BUF1, 0);
        uint32_t t2 = CYCLES;
        maxpool_2x2(ACT_BUF1, ACT_BUF0, 26, 26, 8);
        uint32_t t3 = CYCLES;
        conv(&L_CONV2, ACT_BUF0, ACT_BUF1, 0);
        uint32_t t4 = CYCLES;
        maxpool_2x2(ACT_BUF1, ACT_BUF0, 11, 11, 16);
        uint32_t t5 = CYCLES;
        conv(&L_FC, ACT_BUF0, 0, sc);
        uint32_t t6 = CYCLES;
        int ok = 1;
        for (int k = 0; k < N_CLASSES; k++) if (sc[k] != golden_scores[i][k]) ok = 0;
        if (!ok) bad++;
        puts_("sw img "); putdec(i); puts_(ok ? " match" : " MISMATCH");
        puts_(" copy "); putdec(t1 - t0); puts_(" conv1 "); putdec(t2 - t1);
        puts_(" pool1 "); putdec(t3 - t2); puts_(" conv2 "); putdec(t4 - t3);
        puts_(" pool2 "); putdec(t5 - t4); puts_(" fc "); putdec(t6 - t5);
        puts_(" total "); putdec(t6 - t0); putc_('\n');
        SEG7 = t6 - t0;
    }
    if ((SWITCHES >> 15) & 1) SCRATCH = bad ? SIM_FAIL : SIM_PASS;
    for (;;) ;
}

// A program too big for the on-chip memory, run from DDR2 through the CPU's caches (guide 37).
//
// The MNIST network of fw/swbase.c, computed entirely in software (rv32im), over the 100 test
// images, checked against the integer model's scores. Everything is in DDR2: the code, the
// 78 KB of images, the 8 KB of weights and 4 KB of golden scores (fw/ddr_data.S pulls them in
// from mem/), the activation buffers and the stack, about 100 KB in all against 16-32 KB of
// on-chip memory. The arithmetic and the weight layout are swbase.c's (the weights are the
// accelerator's weight-buffer image, 8 output channels per 64-bit word), so the scores must
// match exactly.
//
// Per image it prints the cycles and what the caches did (the GPIO cache counters, 0x40-0x50):
// instruction fetches and misses, data accesses, misses and dirty lines written back.
// SW14..8 pick how many images (0 = 3); SW15 ends a simulation run with pass/fail.
#include "soc.h"
#include "model_params.h"
#include "golden_scores.h"

#define IC_REF   REG(GPIO_BASE + 0x40)
#define IC_MISS  REG(GPIO_BASE + 0x44)
#define DC_REF   REG(GPIO_BASE + 0x48)
#define DC_MISS  REG(GPIO_BASE + 0x4C)
#define DC_WB    REG(GPIO_BASE + 0x50)

extern const uint8_t ddr_weights[WBUF_BYTES];   // fw/ddr_data.S
extern const int32_t ddr_bias[64];
extern const uint8_t ddr_images[N_IMAGES * IMG_BYTES];

static const layer_desc_t L_CONV1 = CONV1_DESC;
static const layer_desc_t L_CONV2 = CONV2_DESC;
static const layer_desc_t L_FC    = FC_DESC;

static int8_t act0[26 * 26 * 8], act1[26 * 26 * 8];

static int8_t requant(int32_t acc, uint32_t m, uint32_t s, int relu) {
    int64_t p = (int64_t)acc * (int64_t)m;
    if (s) p = (p + ((int64_t)1 << (s - 1))) >> s;
    int64_t lo = relu ? 0 : -128;
    if (p > 127) p = 127;
    if (p < lo) p = lo;
    return (int8_t)p;
}

// swbase.c's conv, reading ordinary memory instead of the accelerator's buffers
static void conv(const layer_desc_t *d, const int8_t *src, int8_t *out, int32_t *out32) {
    int H = d->shape_in & 0xFF, W = (d->shape_in >> 8) & 0xFF, C = (d->shape_in >> 16) & 0x1FF;
    int KH = d->shape_k & 0xF, KW = (d->shape_k >> 4) & 0xF, CO = (d->shape_k >> 8) & 0xFF;
    int HO = d->h_out, WO = d->w_out;
    int K = C * KH * KW, HW = H * W;
    int raw = (d->mode >> 2) & 1, relu = (d->req_cfg >> 8) & 1, S = d->req_cfg & 0x1F;
    int row_skip = W - KW, ch_skip = HW - KH * W;
    const int8_t *wtile = (const int8_t *)ddr_weights + 8 * d->w_base;
    for (int f = 0; f < CO; f++) {
        if (f && !(f & 7)) wtile += 8 * K;
        const int8_t *wlane = wtile + (f & 7);
        int32_t b = ddr_bias[d->b_base + f];
        const int8_t *rowp = src;
        for (int y = 0; y < HO; y++, rowp += W) {
            const int8_t *xp = rowp;
            for (int x = 0; x < WO; x++, xp++) {
                int32_t acc = b;
                const int8_t *a = xp, *w = wlane;
                for (int c = 0; c < C; c++, a += ch_skip)
                    for (int r = 0; r < KH; r++, a += row_skip)
                        for (int s = 0; s < KW; s++, a++, w += 8)
                            acc += *a * *w;
                if (raw) out32[f] = acc;
                else *out++ = requant(acc, d->req_m, S, relu);
            }
        }
    }
}

static void maxpool_2x2(const int8_t *in, int8_t *out, int h, int w, int c) {
    int ho = h >> 1, wo = w >> 1;
    for (int ch = 0; ch < c; ch++)
        for (int oy = 0; oy < ho; oy++)
            for (int ox = 0; ox < wo; ox++) {
                const int8_t *p = in + (ch * h + 2 * oy) * w + 2 * ox;
                int8_t m = p[0];
                if (p[1] > m) m = p[1];
                if (p[w] > m) m = p[w];
                if (p[w + 1] > m) m = p[w + 1];
                *out++ = m;
            }
}

static void stat(const char *k, uint32_t v) { putc_(' '); puts_(k); putc_(' '); putdec(v); }

void main(void) {
    int bad = 0, right = 0;
    int n = (SWITCHES >> 8) & 0x7F;
    if (!n) n = 3;
    if (n > N_IMAGES) n = N_IMAGES;
    puts_("ddrmnist: running from DDR2 at 0x"); puthex((uint32_t)&main); putc_('\n');
    for (int i = 0; i < n; i++) {
        int32_t sc[16];
        IC_REF = 0;                                  // any write clears all five counters
        uint32_t t0 = CYCLES;
        // the image is int8 in the network's input scaling, as the ROM holds it
        const int8_t *img = (const int8_t *)ddr_images + i * IMG_BYTES;
        conv(&L_CONV1, img, act1, 0);
        maxpool_2x2(act1, act0, 26, 26, 8);
        conv(&L_CONV2, act0, act1, 0);
        maxpool_2x2(act1, act0, 11, 11, 16);
        conv(&L_FC, act0, 0, sc);
        uint32_t t1 = CYCLES;
        uint32_t ir = IC_REF, im = IC_MISS, dr = DC_REF, dm = DC_MISS, dw = DC_WB;
        int ok = 1, best = 0;
        for (int k = 0; k < N_CLASSES; k++) {
            if (sc[k] != golden_scores[i][k]) ok = 0;
            if (sc[k] > sc[best]) best = k;
        }
        if (!ok) bad++;
        int gbest = 0;
        for (int k = 1; k < N_CLASSES; k++) if (golden_scores[i][k] > golden_scores[i][gbest]) gbest = k;
        if (best == gbest) right++;   // agrees with the model's top class
        puts_("img "); putdec(i); puts_(ok ? " match" : " MISMATCH"); stat("class", best);
        stat("cycles", t1 - t0);
        stat("ifetch", ir); stat("imiss", im); stat("daccess", dr); stat("dmiss", dm); stat("dwb", dw);
        putc_('\n');
        SEG7 = t1 - t0;
    }
    puts_("ddrmnist: "); putdec(n - bad); putc_('/'); putdec(n); puts_(" match the integer model, ");
    putdec(right); puts_(" pick its class\n");
    if ((SWITCHES >> 15) & 1) SCRATCH = bad ? SIM_FAIL : SIM_PASS;
    for (;;) ;
}

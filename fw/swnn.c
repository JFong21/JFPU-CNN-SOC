// The MNIST network in software again, this time with the core's packed int8 multiply-
// accumulate instructions (Xjfnn: nn.mac, nn.acc, nn.rq, fw/nn.h, guide 38). The scores must
// equal the integer model's exactly, the same check swbase.c makes.
// swnn_soft is this file built with -DNN_SOFT: the same program with each instruction
// written as plain C on rv32im, so the difference between the two is the instructions alone.
//
// What changes from swbase.c, and why:
//   - nn.mac multiplies four bytes of one register by four of another, so both operands have
//     to come four to a word along the sum. Weights are packed once at start-up from the
//     accelerator's weight buffer (its layout interleaves eight filters byte by byte) into
//     on-chip memory: conv1 one word per kernel row (three taps and a zero), conv2 and fc
//     four channels per word. Activations go channel-last (HWC) for the same reason: pool1
//     and pool2 write their outputs that way, so conv2 and fc read four channels per load.
//     conv1 has one channel, so it slides along the image row instead: each window is four
//     image bytes picked out of two aligned words, and the zero tap drops the fourth.
//   - each conv is fused with the pool behind it. The four accumulators hold a 2x2 block of
//     one filter's outputs; nn.rq requantizes each, and the pool's max of the four goes
//     straight to the pooled HWC buffer. So no conv output is ever stored, and conv2's last
//     row and column, which the floor pool drops (11x11 -> 5x5), are never computed. The
//     scores don't change: nothing ever read those outputs.
//   - nn.rq's second operand is the next bias, so the accumulator is ready for the next
//     block as it is read out.
// Image placement is the same idea as swbase.c (copied from the image ROM per image, counted
// in "copy"), just into on-chip memory instead of act buf 0.
#include "soc.h"
#include "model_params.h"
#include "golden_scores.h"
#include "nn.h"

static const layer_desc_t L_CONV1 = CONV1_DESC;
static const layer_desc_t L_CONV2 = CONV2_DESC;
static const layer_desc_t L_FC    = FC_DESC;

// the shapes this file is written for; main() checks them against the descriptors
#define C1_W   28      // conv1: 28x28x1 -> 26x26x8, 3x3; pool -> 13x13x8
#define C1_CO  8
#define P1_W   13
#define C2_C   8       // conv2: 13x13x8 -> 11x11x16, 3x3; pool -> 5x5x16
#define C2_CO  16
#define P2_W   5
#define FC_C   16      // fc: 5x5x16 -> 10, as a 5x5 conv
#define FC_CO  10
#define FC_WORDS (P2_W * P2_W * FC_C / 4)

// packed weights (load_weights), biases and requant words
static uint32_t w1[C1_CO][3];               // [f][r]: taps s = 0, 1, 2 and a zero
static uint32_t w2[C2_CO][9][2];            // [f][r*3+s]: channels 0-3, 4-7
static uint32_t w3[FC_CO][FC_WORDS];        // [f][(r*5+s)*4 + c/4]: channels c..c+3
static int32_t  b1[C1_CO + 1], b2[C2_CO + 1], b3[FC_CO];
static uint32_t cfg1, cfg2;

// activations. img has a spare word: the last block's windows read four bytes past the end
// (multiplied by the zero tap)
static uint32_t img_w[IMG_BYTES / 4 + 1];
static uint32_t a1_w[P1_W * P1_W * C2_C / 4];   // pool1 out, HWC
static uint32_t a2_w[FC_WORDS];                 // pool2 out, HWC
#define img ((uint8_t *)img_w)
#define a1  ((int8_t *)a1_w)
#define a2  ((int8_t *)a2_w)

// one weight out of the accelerator's buffer: eight filters per tile, k-major, filter-minor
static int8_t wget(const layer_desc_t *d, int f, int k, int K) {
    return *(volatile int8_t *)(WBUF + 8 * (d->w_base + (uint32_t)(f >> 3) * K + k) + (f & 7));
}

static uint32_t pack4(int8_t a, int8_t b, int8_t c, int8_t d) {
    return (uint8_t)a | (uint32_t)(uint8_t)b << 8 | (uint32_t)(uint8_t)c << 16 | (uint32_t)(uint8_t)d << 24;
}

static uint32_t req_word(const layer_desc_t *d) {
    return NN_CFG(d->req_m, d->req_cfg & 0x1F, (d->req_cfg >> 8) & 1);
}

static void load_weights(void) {
    volatile int32_t *bias = (volatile int32_t *)BIAS_RAM;
    for (int f = 0; f < C1_CO; f++) {
        for (int r = 0; r < 3; r++)
            w1[f][r] = pack4(wget(&L_CONV1, f, r * 3, 9), wget(&L_CONV1, f, r * 3 + 1, 9),
                             wget(&L_CONV1, f, r * 3 + 2, 9), 0);
        b1[f] = bias[L_CONV1.b_base + f];
    }
    b1[C1_CO] = b1[0];
    for (int f = 0; f < C2_CO; f++) {
        for (int t = 0; t < 9; t++)                 // k = c*9 + t
            for (int h = 0; h < 2; h++)
                w2[f][t][h] = pack4(wget(&L_CONV2, f, (4 * h) * 9 + t, 72), wget(&L_CONV2, f, (4 * h + 1) * 9 + t, 72),
                                    wget(&L_CONV2, f, (4 * h + 2) * 9 + t, 72), wget(&L_CONV2, f, (4 * h + 3) * 9 + t, 72));
        b2[f] = bias[L_CONV2.b_base + f];
    }
    b2[C2_CO] = b2[0];
    for (int f = 0; f < FC_CO; f++) {
        for (int t = 0; t < 25; t++)                // k = c*25 + t
            for (int q = 0; q < 4; q++)
                w3[f][t * 4 + q] = pack4(wget(&L_FC, f, (4 * q) * 25 + t, 400), wget(&L_FC, f, (4 * q + 1) * 25 + t, 400),
                                         wget(&L_FC, f, (4 * q + 2) * 25 + t, 400), wget(&L_FC, f, (4 * q + 3) * 25 + t, 400));
        b3[f] = bias[L_FC.b_base + f];
    }
    cfg1 = req_word(&L_CONV1);
    cfg2 = req_word(&L_CONV2);
}

// the values are in registers from here on: a scheduling fence for loads (see C2_TAP)
#define LOADED(a, b, c, d) __asm__ volatile("" : "+r"(a), "+r"(b), "+r"(c), "+r"(d))
#define LOADED2(a, b)      __asm__ volatile("" : "+r"(a), "+r"(b))
#define LOADED1(a)         __asm__ volatile("" : "+r"(a))

static inline int32_t max4(int32_t a, int32_t b, int32_t c, int32_t d) {
    if (b > a) a = b;
    if (d > c) c = d;
    return c > a ? c : a;
}

// conv1 + pool1. acc0..3 = outputs (y, x), (y, x+1), (y+1, x), (y+1, x+1) of filter f
static void conv1_pool1(void) {
    (void)NN_ACC(0, b1[0]);
    (void)NN_ACC(1, b1[0]);
    (void)NN_ACC(2, b1[0]);
    (void)NN_ACC(3, b1[0]);
    int8_t *out = a1;
    const uint8_t *row = img;
    for (int by = 0; by < P1_W; by++, row += 2 * C1_W) {
        for (int x = 0; x < 2 * P1_W; x += 2) {
            // windows: A[r] starts at image column x of row y+r, B[r] at x+1
            const uint32_t *p = (const uint32_t *)(row + (x & ~3));
            uint32_t A[4], B[4];
            for (int r = 0; r < 4; r++) {
                uint32_t w0 = p[r * (C1_W / 4)], wn = p[r * (C1_W / 4) + 1];
                if (x & 2) {
                    A[r] = (w0 >> 16) | (wn << 16);
                    B[r] = (w0 >> 24) | (wn << 8);
                } else {
                    A[r] = w0;
                    B[r] = (w0 >> 8) | (wn << 24);
                }
            }
            for (int f = 0; f < C1_CO; f++) {
                uint32_t k0 = w1[f][0], k1 = w1[f][1], k2 = w1[f][2];
                LOADED2(k0, k1); LOADED1(k2);
                NN_MAC(0, A[0], k0); NN_MAC(1, B[0], k0); NN_MAC(2, A[1], k0); NN_MAC(3, B[1], k0);
                NN_MAC(0, A[1], k1); NN_MAC(1, B[1], k1); NN_MAC(2, A[2], k1); NN_MAC(3, B[2], k1);
                NN_MAC(0, A[2], k2); NN_MAC(1, B[2], k2); NN_MAC(2, A[3], k2); NN_MAC(3, B[3], k2);
                int32_t nb = b1[f + 1];             // the next filter's (b1[8] = b1[0])
                int32_t q0 = NN_RQ(0, cfg1, nb), q1 = NN_RQ(1, cfg1, nb);
                int32_t q2 = NN_RQ(2, cfg1, nb), q3 = NN_RQ(3, cfg1, nb);
                *out++ = (int8_t)max4(q0, q1, q2, q3);
            }
        }
    }
}

// conv2 + pool2, input a1 (HWC: one 13x13 pixel = 2 words). acc0..3 as in conv1.
// All ten loads of a tap go first: a load's value used by the very next instruction costs
// two bubbles on this core (block-RAM data memory), so the macs come after the last load.
// gcc would sink each load down to its use (it doesn't know about the bubbles); the empty asm
// (LOADED) makes it finish them first
#define C2_TAP(t, r, s) do { \
        const uint32_t *q = px + ((r) * P1_W + (s)) * 2; \
        uint32_t ka = wf[t][0], kb = wf[t][1]; \
        uint32_t x0 = q[0], x1 = q[1], x2 = q[2], x3 = q[3]; \
        uint32_t x4 = q[2 * P1_W], x5 = q[2 * P1_W + 1], x6 = q[2 * P1_W + 2], x7 = q[2 * P1_W + 3]; \
        LOADED(ka, kb, x0, x1); LOADED(x2, x3, x4, x5); LOADED2(x6, x7); \
        NN_MAC(0, x0, ka); NN_MAC(0, x1, kb); NN_MAC(1, x2, ka); NN_MAC(1, x3, kb); \
        NN_MAC(2, x4, ka); NN_MAC(2, x5, kb); NN_MAC(3, x6, ka); NN_MAC(3, x7, kb); \
    } while (0)

static void conv2_pool2(void) {
    (void)NN_ACC(0, b2[0]);
    (void)NN_ACC(1, b2[0]);
    (void)NN_ACC(2, b2[0]);
    (void)NN_ACC(3, b2[0]);
    for (int f = 0; f < C2_CO; f++) {
        const uint32_t (*wf)[2] = w2[f];
        int8_t *out = a2 + f;
        for (int by = 0; by < P2_W; by++) {
            const uint32_t *px = a1_w + by * 2 * P1_W * 2;
            for (int bx = 0; bx < P2_W; bx++, px += 4, out += C2_CO) {
                C2_TAP(0, 0, 0); C2_TAP(1, 0, 1); C2_TAP(2, 0, 2);
                C2_TAP(3, 1, 0); C2_TAP(4, 1, 1); C2_TAP(5, 1, 2);
                C2_TAP(6, 2, 0); C2_TAP(7, 2, 1); C2_TAP(8, 2, 2);
                // the next block's bias: this filter's, or the next one's after the last block
                int32_t nb = (by == P2_W - 1 && bx == P2_W - 1) ? b2[f + 1] : b2[f];
                int32_t q0 = NN_RQ(0, cfg2, nb), q1 = NN_RQ(1, cfg2, nb);
                int32_t q2 = NN_RQ(2, cfg2, nb), q3 = NN_RQ(3, cfg2, nb);
                *out = (int8_t)max4(q0, q1, q2, q3);
            }
        }
    }
}

// fc: four classes at a time, one shared activation load per four nn.mac
static void fc(int32_t *sc) {
    int f = 0;
    for (; f + 4 <= FC_CO; f += 4) {
        (void)NN_ACC(0, b3[f]);
        (void)NN_ACC(1, b3[f + 1]);
        (void)NN_ACC(2, b3[f + 2]);
        (void)NN_ACC(3, b3[f + 3]);
        const uint32_t *k0 = w3[f], *k1 = w3[f + 1], *k2 = w3[f + 2], *k3 = w3[f + 3];
        for (int i = 0; i < FC_WORDS; i++) {
            uint32_t x = a2_w[i], y0 = k0[i], y1 = k1[i], y2 = k2[i], y3 = k3[i];
            LOADED(x, y0, y1, y2); LOADED1(y3);
            NN_MAC(0, x, y0); NN_MAC(1, x, y1); NN_MAC(2, x, y2); NN_MAC(3, x, y3);
        }
        sc[f]     = NN_ACC(0, 0);
        sc[f + 1] = NN_ACC(1, 0);
        sc[f + 2] = NN_ACC(2, 0);
        sc[f + 3] = NN_ACC(3, 0);
    }
    for (; f + 2 <= FC_CO; f += 2) {
        (void)NN_ACC(0, b3[f]);
        (void)NN_ACC(1, b3[f + 1]);
        const uint32_t *k0 = w3[f], *k1 = w3[f + 1];
        for (int i = 0; i < FC_WORDS; i++) {
            uint32_t x = a2_w[i], y0 = k0[i], y1 = k1[i];
            LOADED2(x, y0); LOADED1(y1);
            NN_MAC(0, x, y0); NN_MAC(1, x, y1);
        }
        sc[f]     = NN_ACC(0, 0);
        sc[f + 1] = NN_ACC(1, 0);
    }
}

static int shapes_ok(void) {
    return L_CONV1.shape_in == (0x010000u | C1_W << 8 | C1_W) && L_CONV1.shape_k == (C1_CO << 8 | 0x33u) &&
           L_CONV2.shape_in == ((uint32_t)C2_C << 16 | 13u << 8 | 13u) && L_CONV2.shape_k == (C2_CO << 8 | 0x33u) &&
           L_FC.shape_in == ((uint32_t)FC_C << 16 | P2_W << 8 | P2_W) && L_FC.shape_k == (FC_CO << 8 | 0x55u) &&
           (L_FC.mode & 4) && !(L_CONV1.mode & 4) && !(L_CONV2.mode & 4);
}

void main(void) {
    int bad = 0;
    int n = (SWITCHES >> 8) & 0x7F;           // SW14..8: images to run (0 = 2)
    if (!n) n = 2;
    if (!shapes_ok()) {
        puts_("nn: model shapes changed, fw/swnn.c needs updating\n");
        bad = 1;
        n = 0;
    }
    uint32_t tw = CYCLES;
    load_weights();
    tw = CYCLES - tw;
    puts_("nn weights packed in "); putdec(tw); puts_(" cycles (once)\n");
    for (int i = 0; i < n; i++) {
        int32_t sc[N_CLASSES];
        volatile uint32_t *s = (volatile uint32_t *)(IMG_ROM + i * IMG_BYTES);
        uint32_t t0 = CYCLES;
        for (int k = 0; k < IMG_BYTES / 4; k++) img_w[k] = s[k];
        uint32_t t1 = CYCLES;
        conv1_pool1();
        uint32_t t2 = CYCLES;
        conv2_pool2();
        uint32_t t3 = CYCLES;
        fc(sc);
        uint32_t t4 = CYCLES;
        int ok = 1;
        for (int k = 0; k < N_CLASSES; k++) if (sc[k] != golden_scores[i][k]) ok = 0;
        if (!ok) bad++;
        puts_("nn img "); putdec(i); puts_(ok ? " match" : " MISMATCH");
        puts_(" copy "); putdec(t1 - t0); puts_(" conv1+pool1 "); putdec(t2 - t1);
        puts_(" conv2+pool2 "); putdec(t3 - t2); puts_(" fc "); putdec(t4 - t3);
        puts_(" total "); putdec(t4 - t0); putc_('\n');
        SEG7 = t4 - t0;
    }
    if ((SWITCHES >> 15) & 1) SCRATCH = bad ? SIM_FAIL : SIM_PASS;
    for (;;) ;
}

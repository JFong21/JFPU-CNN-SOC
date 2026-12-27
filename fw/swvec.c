// The MNIST network in software with the core's vector unit (RISC-V V 1.0, Zve32x profile:
// VLEN 128, four 32-bit lanes; core docs/vector.md, guide 54). Written with the standard RVV C
// intrinsics (<riscv_vector.h>), so it builds with stock gcc or clang. The scores must equal
// the integer model's exactly, the same check swbase.c and swnn.c make.
//
// The vector registers are small (32 x 128 bits = 512 bytes in all), so the layout is picked
// to keep every accumulator in registers and to load each weight once per block:
//   - conv1 + pool1, conv2 + pool2: one 2x2 block of outputs (one pooled pixel) at a time,
//     vectorised across the filters: a vector holds the 8 (conv1) or 16 (conv2) filters'
//     accumulators of one output, four vectors the block. Each tap loads one vector of 16-bit
//     weights (one per filter, packed at start-up) and does vwmacc.vx with the four input
//     bytes the block needs, which come in as plain scalar loads: those run on the scalar
//     pipeline while the vector unit is still working on the previous multiplies.
//   - the pool's max is taken on the raw accumulators, before the requant: the requant is a
//     multiply by a positive number, a rounding shift and a clamp, none of which can change
//     which of four values is largest, so max(requant(a)) = requant(max(a)). One requant per
//     pooled pixel instead of four. No conv output is stored, and conv2's last row and column
//     (the floor pool drops them) are never computed, like swnn.c.
//   - the requant (p = acc * m, rounded >> s, clamped to int8) is vsmul.vx with m << (31 - s)
//     and vxrm = round-to-nearest-up: vsmul computes (a * b + 2^30) >> 31, which is
//     (acc * m + 2^(s-1)) >> s exactly while 16 <= s <= 31 (main() checks). The clamp is two
//     narrowing clips (vnclip: int32 -> int16 -> int8, saturating) and a vmax for ReLU.
//   - fc: one dot product per class: 64 int8 activations times 64 int8 weights at a time
//     (vwmul.vv, 16-bit products), summed into a 32-bit total with vwredsum (in assembly,
//     see dot_i8).
// Activations are HWC int8 as in swnn.c (pool1 writes 8 channels of a pixel with one vse8).
#include <riscv_vector.h>
#include "soc.h"
#include "model_params.h"
#include "golden_scores.h"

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
#define FC_K   (P2_W * P2_W * FC_C)

// packed weights (load_weights): one vector of all filters' weights per tap
static int16_t w1v[9][C1_CO];               // [r*3+s][f]
static int16_t w2v[9 * C2_C][C2_CO];        // [(r*3+s)*8 + c][f]
static int8_t  w3b[FC_CO][FC_K];            // [f][(y*5+x)*16 + c], a2's order
static int32_t b1[C1_CO], b2[C2_CO], b3[FC_CO];
static int32_t m1, m2;                      // m << (31 - s): vsmul's multiplier
static int relu1, relu2;

static uint32_t img_w[IMG_BYTES / 4];
static int8_t a1[P1_W * P1_W * C2_C];       // pool1 out, HWC
static int8_t a2[FC_K];                     // pool2 out, HWC
#define img ((const int8_t *)img_w)

// one weight out of the accelerator's buffer: eight filters per tile, k-major, filter-minor
static int8_t wget(const layer_desc_t *d, int f, int k, int K) {
    return *(volatile int8_t *)(WBUF + 8 * (d->w_base + (uint32_t)(f >> 3) * K + k) + (f & 7));
}

static int req_ok(const layer_desc_t *d) {
    uint32_t s = d->req_cfg & 0x1F;
    return s >= 16 && d->req_m < 0x10000u;
}

static int32_t req_mult(const layer_desc_t *d) {
    return (int32_t)(d->req_m << (31 - (d->req_cfg & 0x1F)));
}

static void load_weights(void) {
    volatile int32_t *bias = (volatile int32_t *)BIAS_RAM;
    for (int f = 0; f < C1_CO; f++) {
        for (int t = 0; t < 9; t++) w1v[t][f] = wget(&L_CONV1, f, t, 9);
        b1[f] = bias[L_CONV1.b_base + f];
    }
    for (int f = 0; f < C2_CO; f++) {
        for (int c = 0; c < C2_C; c++)
            for (int t = 0; t < 9; t++) w2v[t * C2_C + c][f] = wget(&L_CONV2, f, c * 9 + t, 72);
        b2[f] = bias[L_CONV2.b_base + f];
    }
    for (int f = 0; f < FC_CO; f++) {
        for (int c = 0; c < FC_C; c++)
            for (int t = 0; t < 25; t++) w3b[f][t * FC_C + c] = wget(&L_FC, f, c * 25 + t, FC_K);
        b3[f] = bias[L_FC.b_base + f];
    }
    m1 = req_mult(&L_CONV1); relu1 = (L_CONV1.req_cfg >> 8) & 1;
    m2 = req_mult(&L_CONV2); relu2 = (L_CONV2.req_cfg >> 8) & 1;
}

// conv1 + pool1: pooled pixel (py, px) from the 4x4 image window at (2py, 2px). a<dy><dx>
// holds output (2py+dy, 2px+dx) for all 8 filters
static void conv1_pool1(void) {
    const size_t vl = C1_CO;
    vint32m2_t bias = __riscv_vle32_v_i32m2(b1, vl);
    int8_t *out = a1;
    for (int py = 0; py < P1_W; py++) {
        for (int px = 0; px < P1_W; px++, out += C1_CO) {
            const int8_t *p = img + 2 * py * C1_W + 2 * px;
            vint32m2_t a00 = bias, a01 = bias, a10 = bias, a11 = bias;
#pragma GCC unroll 3
            for (int r = 0; r < 3; r++) {
#pragma GCC unroll 3
                for (int s = 0; s < 3; s++) {
                    const int8_t *q = p + r * C1_W + s;
                    int16_t x00 = q[0], x01 = q[1], x10 = q[C1_W], x11 = q[C1_W + 1];
                    vint16m1_t w = __riscv_vle16_v_i16m1(w1v[r * 3 + s], vl);
                    a00 = __riscv_vwmacc_vx_i32m2(a00, x00, w, vl);
                    a01 = __riscv_vwmacc_vx_i32m2(a01, x01, w, vl);
                    a10 = __riscv_vwmacc_vx_i32m2(a10, x10, w, vl);
                    a11 = __riscv_vwmacc_vx_i32m2(a11, x11, w, vl);
                }
            }
            vint32m2_t mx = __riscv_vmax_vv_i32m2(__riscv_vmax_vv_i32m2(a00, a01, vl),
                                                  __riscv_vmax_vv_i32m2(a10, a11, vl), vl);
            mx = __riscv_vsmul_vx_i32m2(mx, m1, vl);
            vint8mf2_t q8 = __riscv_vnclip_wx_i8mf2(__riscv_vnclip_wx_i16m1(mx, 0, vl), 0, vl);
            if (relu1) q8 = __riscv_vmax_vx_i8mf2(q8, 0, vl);
            __riscv_vse8_v_i8mf2(out, q8, vl);
        }
    }
}

// conv2 + pool2, input a1 (HWC, 8 channels a pixel); 16 filters a vector
static void conv2_pool2(void) {
    const size_t vl = C2_CO;
    vint32m4_t bias = __riscv_vle32_v_i32m4(b2, vl);
    int8_t *out = a2;
    for (int py = 0; py < P2_W; py++) {
        for (int px = 0; px < P2_W; px++, out += C2_CO) {
            const int8_t *p = a1 + (2 * py * P1_W + 2 * px) * C2_C;
            vint32m4_t a00 = bias, a01 = bias, a10 = bias, a11 = bias;
            for (int r = 0; r < 3; r++) {
                for (int s = 0; s < 3; s++) {
                    const int8_t *q = p + (r * P1_W + s) * C2_C;
                    const int16_t (*wt)[C2_CO] = w2v + (r * 3 + s) * C2_C;
                    for (int c = 0; c < C2_C; c++) {
                        int16_t x00 = q[c], x01 = q[C2_C + c];
                        int16_t x10 = q[P1_W * C2_C + c], x11 = q[(P1_W + 1) * C2_C + c];
                        vint16m2_t w = __riscv_vle16_v_i16m2(wt[c], vl);
                        a00 = __riscv_vwmacc_vx_i32m4(a00, x00, w, vl);
                        a01 = __riscv_vwmacc_vx_i32m4(a01, x01, w, vl);
                        a10 = __riscv_vwmacc_vx_i32m4(a10, x10, w, vl);
                        a11 = __riscv_vwmacc_vx_i32m4(a11, x11, w, vl);
                    }
                }
            }
            vint32m4_t mx = __riscv_vmax_vv_i32m4(__riscv_vmax_vv_i32m4(a00, a01, vl),
                                                  __riscv_vmax_vv_i32m4(a10, a11, vl), vl);
            mx = __riscv_vsmul_vx_i32m4(mx, m2, vl);
            vint8m1_t q8 = __riscv_vnclip_wx_i8m1(__riscv_vnclip_wx_i16m2(mx, 0, vl), 0, vl);
            if (relu2) q8 = __riscv_vmax_vx_i8m1(q8, 0, vl);
            __riscv_vse8_v_i8m1(out, q8, vl);
        }
    }
}

// fc: per class, sum(a2[k] * w[k]) + bias, 64 at a time; the scores stay raw (OUT_RAW).
// In assembly: gcc 13.2 rejects every reduction intrinsic (vredsum, vwredsum) when built for
// zve32x ("invalid argument to built-in function"; clang 18 takes the same C). The vsetvli are
// in the asm too, since gcc doesn't track the vector state across an asm statement
static int32_t dot_i8(const int8_t *x, const int8_t *w, int n, int32_t sum) {
    while (n > 0) {
        size_t vl;
        __asm__ volatile(
            "vsetvli    %[vl], %[n], e8, m4, ta, ma\n"
            "vle8.v     v8, (%[x])\n"
            "vle8.v     v12, (%[w])\n"
            "vwmul.vv   v16, v8, v12\n"          // 16-bit products (e16, m8)
            "vsetivli   zero, 1, e32, m1, ta, ma\n"
            "vmv.s.x    v24, %[s]\n"
            "vsetvli    zero, %[vl], e16, m8, ta, ma\n"
            "vwredsum.vs v24, v16, v24\n"        // 32-bit sum of the products, plus v24[0]
            "vsetivli   zero, 1, e32, m1, ta, ma\n"
            "vmv.x.s    %[s], v24\n"
            : [vl] "=&r"(vl), [s] "+r"(sum)
            : [n] "r"(n), [x] "r"(x), [w] "r"(w)
            : "memory", "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15", "v16", "v17",
              "v18", "v19", "v20", "v21", "v22", "v23", "v24");
        x += vl; w += vl; n -= (int)vl;
    }
    return sum;
}

static void fc(int32_t *sc) {
    for (int f = 0; f < FC_CO; f++) sc[f] = dot_i8(a2, w3b[f], FC_K, b3[f]);
}

static int shapes_ok(void) {
    return L_CONV1.shape_in == (0x010000u | C1_W << 8 | C1_W) && L_CONV1.shape_k == (C1_CO << 8 | 0x33u) &&
           L_CONV2.shape_in == ((uint32_t)C2_C << 16 | 13u << 8 | 13u) && L_CONV2.shape_k == (C2_CO << 8 | 0x33u) &&
           L_FC.shape_in == ((uint32_t)FC_C << 16 | P2_W << 8 | P2_W) && L_FC.shape_k == (FC_CO << 8 | 0x55u) &&
           (L_FC.mode & 4) && !(L_CONV1.mode & 4) && !(L_CONV2.mode & 4) &&
           req_ok(&L_CONV1) && req_ok(&L_CONV2) && __riscv_vsetvlmax_e32m1() == 4;
}

void main(void) {
    int bad = 0;
    int n = (SWITCHES >> 8) & 0x7F;           // SW14..8: images to run (0 = 2)
    if (!n) n = 2;
    if (!shapes_ok()) {
        puts_("vec: model shapes changed or VLEN isn't 128, fw/swvec.c needs updating\n");
        bad = 1;
        n = 0;
    }
    uint32_t tw = CYCLES;
    load_weights();
    tw = CYCLES - tw;
    puts_("vec weights packed in "); putdec(tw); puts_(" cycles (once)\n");
    for (int i = 0; i < n; i++) {
        int32_t sc[N_CLASSES];
        const int32_t *s = (const int32_t *)(IMG_ROM + i * IMG_BYTES);
        uint32_t t0 = CYCLES;
        for (int k = 0; k < IMG_BYTES / 4;) {
            size_t vl = __riscv_vsetvl_e32m8(IMG_BYTES / 4 - k);
            __riscv_vse32_v_i32m8((int32_t *)img_w + k, __riscv_vle32_v_i32m8(s + k, vl), vl);
            k += vl;
        }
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
        puts_("vec img "); putdec(i); puts_(ok ? " match" : " MISMATCH");
        puts_(" copy "); putdec(t1 - t0); puts_(" conv1+pool1 "); putdec(t2 - t1);
        puts_(" conv2+pool2 "); putdec(t3 - t2); puts_(" fc "); putdec(t4 - t3);
        puts_(" total "); putdec(t4 - t0); putc_('\n');
        SEG7 = t4 - t0;
    }
    if ((SWITCHES >> 15) & 1) SCRATCH = bad ? SIM_FAIL : SIM_PASS;
    for (;;) ;
}

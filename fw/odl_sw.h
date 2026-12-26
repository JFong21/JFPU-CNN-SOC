// The on-device learning step done by the CPU alone (guide 50): the same arithmetic as the
// engine (learn/rtl/odl.sv) and learn/model/odl_ref.py, bit for bit, for the speed comparison
// and as a second check of the engine. Plain C with no MMIO, so learn/dv/odl_host.c compiles it
// on the PC too.
//
// The layer: 10 classes x 400 int8 features; master weights int16 (W = w8 << 7 at the start),
// biases int32 (B = b << 7). One step: forward, softmax (base 2, Q15), g = p - onehot(y),
// W -= (gs * x + 64) >> 7 with gs = g * LRM >> LRS, B -= g * BLRM >> BLRS.
#pragma once
#include <stdint.h>

#define OSW_IN  400
#define OSW_OUT 10

typedef struct {
    uint32_t km, ks, lrm, lrs, blrm, blrs;
} osw_rates_t;

typedef struct {
    int16_t w[OSW_OUT][OSW_IN];
    int32_t b[OSW_OUT];
} osw_layer_t;

// 2^(-f/256) in Q15 (odl_ref.EXP2)
static const uint16_t osw_exp2[256] = {
    32768, 32679, 32591, 32503, 32415, 32327, 32240, 32153, 32066, 31979, 31893, 31806, 31720, 31635, 31549, 31464,
    31379, 31294, 31209, 31125, 31041, 30957, 30873, 30790, 30706, 30623, 30541, 30458, 30376, 30293, 30212, 30130,
    30048, 29967, 29886, 29805, 29725, 29644, 29564, 29484, 29405, 29325, 29246, 29167, 29088, 29009, 28931, 28852,
    28774, 28697, 28619, 28542, 28464, 28388, 28311, 28234, 28158, 28082, 28006, 27930, 27855, 27779, 27704, 27629,
    27554, 27480, 27406, 27332, 27258, 27184, 27110, 27037, 26964, 26891, 26818, 26746, 26674, 26601, 26530, 26458,
    26386, 26315, 26244, 26173, 26102, 26031, 25961, 25891, 25821, 25751, 25681, 25612, 25543, 25474, 25405, 25336,
    25268, 25199, 25131, 25063, 24995, 24928, 24860, 24793, 24726, 24659, 24593, 24526, 24460, 24394, 24328, 24262,
    24196, 24131, 24066, 24001, 23936, 23871, 23806, 23742, 23678, 23614, 23550, 23486, 23423, 23359, 23296, 23233,
    23170, 23108, 23045, 22983, 22921, 22859, 22797, 22735, 22674, 22613, 22552, 22491, 22430, 22369, 22309, 22248,
    22188, 22128, 22068, 22009, 21949, 21890, 21831, 21772, 21713, 21654, 21595, 21537, 21479, 21421, 21363, 21305,
    21247, 21190, 21133, 21076, 21019, 20962, 20905, 20849, 20792, 20736, 20680, 20624, 20568, 20513, 20457, 20402,
    20347, 20292, 20237, 20182, 20127, 20073, 20019, 19965, 19911, 19857, 19803, 19750, 19696, 19643, 19590, 19537,
    19484, 19431, 19379, 19326, 19274, 19222, 19170, 19118, 19066, 19015, 18963, 18912, 18861, 18810, 18759, 18708,
    18658, 18607, 18557, 18507, 18457, 18407, 18357, 18308, 18258, 18209, 18160, 18110, 18061, 18013, 17964, 17915,
    17867, 17819, 17770, 17722, 17674, 17627, 17579, 17531, 17484, 17437, 17390, 17343, 17296, 17249, 17202, 17156,
    17109, 17063, 17017, 16971, 16925, 16879, 16834, 16788, 16743, 16697, 16652, 16607, 16562, 16518, 16473, 16428,
};

// (v + 2^(s-1)) >> s, arithmetic (s = 0: v)
static inline int64_t osw_rsh(int64_t v, uint32_t s) {
    return s ? (v + ((int64_t)1 << (s - 1))) >> s : v;
}

static inline int64_t osw_sat(int64_t v, int bits) {
    int64_t hi = ((int64_t)1 << (bits - 1)) - 1, lo = -hi - 1;
    return v > hi ? hi : v < lo ? lo : v;
}

// acc[k] = B[k] + sum x[i] * W[k][i]: the sum fits int32 (|x| <= 128, |W| <= 32768, 400 terms)
static void osw_forward(const osw_layer_t *L, const int8_t *x, int64_t acc[OSW_OUT]) {
    for (int k = 0; k < OSW_OUT; k++) {
        const int16_t *w = L->w[k];
        int32_t s = 0;
        for (int i = 0; i < OSW_IN; i += 4)
            s += x[i] * w[i] + x[i + 1] * w[i + 1] + x[i + 2] * w[i + 2] + x[i + 3] * w[i + 3];
        acc[k] = (int64_t)L->b[k] + s;
    }
}

// probabilities, Q15; returns the prediction (the first largest acc)
static int osw_softmax(const int64_t acc[OSW_OUT], const osw_rates_t *r, uint32_t p[OSW_OUT]) {
    int best = 0;
    for (int k = 1; k < OSW_OUT; k++) if (acc[k] > acc[best]) best = k;
    uint32_t e[OSW_OUT], sum = 0;
    for (int k = 0; k < OSW_OUT; k++) {
        int64_t d = acc[best] - acc[k];
        if (d > 0xFFFFFF) d = 0xFFFFFF;
        uint64_t u = ((uint64_t)d * r->km) >> r->ks;
        e[k] = u >= 4096 ? 0 : (uint32_t)osw_exp2[u & 255] >> (u >> 8);
        sum += e[k];
    }
    uint32_t rcp = (uint32_t)(((uint64_t)1 << 34) / sum);
    for (int k = 0; k < OSW_OUT; k++)
        p[k] = (uint32_t)(((uint64_t)e[k] * rcp + (1u << 18)) >> 19);
    return best;
}

// one training step on (x, y); returns the prediction before the update
static int osw_train_step(osw_layer_t *L, const int8_t *x, int y, const osw_rates_t *r) {
    int64_t acc[OSW_OUT];
    uint32_t p[OSW_OUT];
    osw_forward(L, x, acc);
    int pred = osw_softmax(acc, r, p);
    for (int k = 0; k < OSW_OUT; k++) {
        int32_t g = (int32_t)p[k] - (k == y ? 32768 : 0);
        int32_t gs = (int32_t)osw_sat(osw_rsh((int64_t)g * r->lrm, r->lrs), 18);
        int16_t *w = L->w[k];
        for (int i = 0; i < OSW_IN; i++) {
            int32_t v = w[i] - ((gs * x[i] + 64) >> 7);
            w[i] = (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
        }
        L->b[k] = (int32_t)osw_sat((int64_t)L->b[k] - osw_rsh((int64_t)g * r->blrm, r->blrs), 32);
    }
    return pred;
}

// Xjfnn: the core's packed int8 multiply-accumulate instructions (rv32i_nnu, core
// docs/nn_extension.md, guide 38). Four 32-bit accumulators live in the unit, numbered 0-3;
// the number has to be a constant.
//
//   NN_MAC(a, x, w)      acc[a] += x.b0*w.b0 + x.b1*w.b1 + x.b2*w.b2 + x.b3*w.b3  (int8 x int8)
//   NN_ACC(a, v)         returns acc[a], and sets acc[a] = v
//   NN_RQ(a, cfg, v)     returns requant(acc[a], cfg) as an int8, and sets acc[a] = v
//   NN_CFG(m, s, relu)   the cfg word: m[15:0], s[20:16], relu[24], as the accelerator's
//                        REQ_M and REQ_CFG ({REQ_CFG, REQ_M[15:0]})
//
// The asm statements are volatile, so gcc keeps them in program order with each other: the
// accumulators are state it can't see.
//
// -DNN_SOFT builds the same calls as plain C on rv32im (a static array for the accumulators,
// '*' for the products), so a program can be timed with and without the instructions and
// nothing else changed.
#pragma once
#include <stdint.h>

#define NN_CFG(m, s, relu) (((uint32_t)(m) & 0xFFFFu) | ((uint32_t)(s) << 16) | ((uint32_t)(relu) << 24))

// the accelerator's requant (ml/intmodel.py), the same as swbase.c's
static inline int32_t nn_requant_(int32_t acc, uint32_t cfg) {
    uint32_t m = cfg & 0xFFFFu, s = (cfg >> 16) & 0x1F;
    int64_t p = (int64_t)acc * (int64_t)m;
    if (s) p = (p + ((int64_t)1 << (s - 1))) >> s;
    int64_t lo = (cfg >> 24) & 1 ? 0 : -128;
    if (p > 127) p = 127;
    if (p < lo) p = lo;
    return (int32_t)p;
}

#ifndef NN_SOFT

#define NN_STR_(x) #x
#define NN_STR(x)  NN_STR_(x)
#define NN_MAC(a, x, w) \
    __asm__ volatile(".insn r 0x0b, 0, " NN_STR(a) ", x0, %0, %1" :: "r"(x), "r"(w))
#define NN_ACC(a, v) ({ int32_t nn_r_; \
    __asm__ volatile(".insn r 0x0b, 1, " NN_STR(a) ", %0, %1, x0" : "=r"(nn_r_) : "r"(v)); nn_r_; })
#ifndef NN_RQ_SOFT
#define NN_RQ(a, cfg, v) ({ int32_t nn_r_; \
    __asm__ volatile(".insn r 0x0b, 2, " NN_STR(a) ", %0, %1, %2" : "=r"(nn_r_) : "r"(cfg), "r"(v)); nn_r_; })
#else
// -DNN_RQ_SOFT: nn.mac and nn.acc, but the requant in C (what nn.rq is worth, guide 38)
#define NN_RQ(a, cfg, v) nn_requant_(NN_ACC(a, v), (cfg))
#endif

#else

static int32_t nn_acc_[4];

static inline int32_t nn_dot4_(uint32_t x, uint32_t w) {
    return (int32_t)(int8_t)x * (int8_t)w + (int32_t)(int8_t)(x >> 8) * (int8_t)(w >> 8) +
           (int32_t)(int8_t)(x >> 16) * (int8_t)(w >> 16) + (int32_t)(int8_t)(x >> 24) * (int8_t)(w >> 24);
}

#define NN_MAC(a, x, w)  (nn_acc_[a] += nn_dot4_((x), (w)))
#define NN_ACC(a, v)     ({ int32_t nn_r_ = nn_acc_[a]; nn_acc_[a] = (v); nn_r_; })
#define NN_RQ(a, cfg, v) ({ int32_t nn_r_ = nn_requant_(nn_acc_[a], (cfg)); nn_acc_[a] = (v); nn_r_; })

#endif

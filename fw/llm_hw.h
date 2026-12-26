// The matrix engine's driver and the two backends of the language model (guide 46): HW, every
// product on the engine (llm/rtl/mve.sv, slot 8) straight out of DDR2, and SW, the same products
// on the core's neural-network instructions with the weights through the data cache. Shared by
// fw/llm.c (the simulation demo) and fw/llmchat.c (the board chat program, guide 47).
#pragma once
#include <stdint.h>
#include "soc.h"
#include "nn.h"
#include "llm_model.h"

#define MVE_BASE   0x18000000u
#define MVE_CTRL   REG(MVE_BASE + 0x00)
#define MVE_OP     REG(MVE_BASE + 0x04)
#define MVE_BASE_R REG(MVE_BASE + 0x08)
#define MVE_STRIDE REG(MVE_BASE + 0x0C)
#define MVE_ROWS   REG(MVE_BASE + 0x10)
#define MVE_COLS   REG(MVE_BASE + 0x14)
#define MVE_XOFF   REG(MVE_BASE + 0x18)
#define MVE_YOFF   REG(MVE_BASE + 0x1C)
#define MVE_AM     REG(MVE_BASE + 0x30)
#define MVE_SCFG   REG(MVE_BASE + 0x34)
#define MVE_MOFF   REG(MVE_BASE + 0x38)
#define MVE_MAXABS REG(MVE_BASE + 0x3C)
#define MVE_M(i)   REG(MVE_BASE + 0x8000 + 2 * (i))
#define MVE_TOTAL  REG(MVE_BASE + 0x28)
#define MVE_BEATS  REG(MVE_BASE + 0x2C)
#define MVE_X(o)   REG(MVE_BASE + 0x2000 + (o))
#define MVE_Y(r)   REG(MVE_BASE + 0x4000 + 4 * (r))
#define MVE_BUSY   0x1u
#define MVE_ERR    0x4u
#define DDR        0x80000000u          // DDR2 through the CPU's caches

// ---- the matrix engine ------------------------------------------------------------------------
static int mve_err;
static void hw_put_x(int off, const int8_t *v, int n) {
    for (int i = 0; i < n; i += 4)
        MVE_X(off + i) = (uint32_t)(uint8_t)v[i] | (uint32_t)(uint8_t)v[i + 1] << 8 |
                         (uint32_t)(uint8_t)v[i + 2] << 16 | (uint32_t)(uint8_t)v[i + 3] << 24;
}
static void hw_go(uint32_t op, uint32_t base, uint32_t stride, int rows, int cols, int xoff, const llm_rq *rq) {
    if (rq) {
        MVE_AM = (uint32_t)rq->am;
        MVE_SCFG = (uint32_t)rq->k | 0x100u | (rq->relu ? 0x200u : 0);
        MVE_MOFF = (uint32_t)rq->moff;
    } else MVE_SCFG = 1;
    MVE_OP = op;
    MVE_BASE_R = base;
    MVE_STRIDE = stride;
    MVE_ROWS = (uint32_t)rows;
    MVE_COLS = (uint32_t)cols;
    MVE_XOFF = (uint32_t)xoff;
    MVE_YOFF = 0;
    MVE_CTRL = 1;
    uint32_t st;
    while ((st = MVE_CTRL) & MVE_BUSY) ;
    if (st & MVE_ERR) mve_err++;
}
static int32_t hw_mv(uint32_t base, uint32_t stride, int rows, int cols, int xoff, int32_t *y, const llm_rq *rq) {
    hw_go(0, base, stride, rows, cols, xoff, rq);
    for (int r = 0; r < rows; r++) y[r] = (int32_t)MVE_Y(r);
    return (int32_t)MVE_MAXABS;
}
static void hw_st(uint32_t base, uint32_t stride, int n, int xoff) {
    hw_go(1, base, stride, n, 16, xoff, 0);
}
static void hw_init(void) {             // every row multiplier into the engine's M buffer
    for (int i = 0; i < LLM_NMULT; i += 2)
        MVE_M(i) = (uint32_t)(uint16_t)LLM_MALL[i] | (uint32_t)(uint16_t)LLM_MALL[i + 1] << 16;
}

// ---- the same on the core: nn.mac, 4 int8 products an instruction, weights via the cache ------
static uint32_t sw_x[LLM_F / 4];
static void sw_put_x(int off, const int8_t *v, int n) {
    uint8_t *x = (uint8_t *)sw_x;
    for (int i = 0; i < n; i++) x[off + i] = (uint8_t)v[i];
}
static int32_t sw_mv(uint32_t base, uint32_t stride, int rows, int cols, int xoff, int32_t *y, const llm_rq *rq) {
    const uint32_t *x = sw_x + xoff / 4;
    uint32_t mx = 0;
    for (int r = 0; r < rows; r++) {
        const volatile uint32_t *w = (const volatile uint32_t *)(DDR + base + (uint32_t)r * stride);
        for (int c = 0; c < cols / 4; c += 4) {
            uint32_t w0 = w[c], w1 = w[c + 1], w2 = w[c + 2], w3 = w[c + 3];
            NN_MAC(0, x[c], w0);
            NN_MAC(1, x[c + 1], w1);
            NN_MAC(2, x[c + 2], w2);
            NN_MAC(3, x[c + 3], w3);
        }
        int32_t v = NN_ACC(0, 0) + NN_ACC(1, 0) + NN_ACC(2, 0) + NN_ACC(3, 0);
        y[r] = llm_post(v, rq, r, &mx);
    }
    return (int32_t)mx;
}
static void sw_st(uint32_t base, uint32_t stride, int n, int xoff) {
    const uint8_t *x = (const uint8_t *)sw_x;
    for (int i = 0; i < n; i++) *(volatile uint8_t *)(DDR + base + (uint32_t)i * stride) = x[xoff + i];
}

static const llm_backend HW = {hw_put_x, hw_mv, hw_st, (const uint8_t *)DDR, LLM_KV};
static const llm_backend SW = {sw_put_x, sw_mv, sw_st, (const uint8_t *)DDR, LLM_KV + LLM_KV_BYTES};

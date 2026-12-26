// SHA-256 for the secure boot ROM (guide 49): the secure boot unit's engine (sboot/rtl/sbu.sv),
// or software (SB_SW, the same calls) for the boot-time comparison and for the PC build of the
// verifier (SB_HOST, sboot/dv/test_hss_c.py).
//
//   sb_init(&c)  sb_update(&c, p, n)  sb_final(&c, out)   one message at a time
//   sb_chain(I, q, i, tmp, start, stop)                    an LMS Winternitz chain, in place
//
// No constant tables: every constant is an immediate in the code (the software round constants are
// stored into .bss by code before use), so the boot ROM reads nothing that a previous program could
// have left in the writable data memory (fw/link_sboot.ld checks).
// A message's bytes are read as aligned 32-bit words and shifted into place, whatever the
// alignment, so streaming the image costs a load, two shifts and a store per word. Those loads
// may read up to 3 bytes past the end of the message (never past the end of an aligned word).
#pragma once
#include <stdint.h>

typedef struct {
    uint32_t buf[16];     // a partial block, memory order
    uint32_t n;           // bytes in buf
    uint32_t total;       // message bytes so far (messages here are far below 512 MB)
    int      first;       // the next block is the message's first
#ifdef SB_SW
    uint32_t h[8];
#endif
} sb_ctx;

static inline uint32_t sb_bswap(uint32_t x) {
    return (x >> 24) | ((x >> 8) & 0xFF00u) | ((x << 8) & 0xFF0000u) | (x << 24);
}

#ifdef SB_SW
// ---- software SHA-256 (FIPS 180-4 6.2.2) ------------------------------------
#define SB_ROR(x, n) (((x) >> (n)) | ((x) << (32 - (n))))
#define SB_S0(x) (SB_ROR(x, 2) ^ SB_ROR(x, 13) ^ SB_ROR(x, 22))
#define SB_S1(x) (SB_ROR(x, 6) ^ SB_ROR(x, 11) ^ SB_ROR(x, 25))
#define SB_G0(x) (SB_ROR(x, 7) ^ SB_ROR(x, 18) ^ ((x) >> 3))
#define SB_G1(x) (SB_ROR(x, 17) ^ SB_ROR(x, 19) ^ ((x) >> 10))
#define SB_W(t) (w[(t) & 15] += SB_G1(w[((t) - 2) & 15]) + w[((t) - 7) & 15] + SB_G0(w[((t) - 15) & 15]))
#define SB_RND(a, b, c, d, e, f, g, h, k, wt) do { \
        uint32_t t1_ = h + SB_S1(e) + ((e & f) ^ (~e & g)) + (k) + (wt); \
        uint32_t t2_ = SB_S0(a) + ((a & b) ^ (a & c) ^ (b & c)); \
        d += t1_; h = t1_ + t2_; } while (0)
#define SB_R8(i, k0, k1, k2, k3, k4, k5, k6, k7, W) \
        SB_RND(a, b, c, d, e, f, g, h, k0, W((i) + 0)); SB_RND(h, a, b, c, d, e, f, g, k1, W((i) + 1)); \
        SB_RND(g, h, a, b, c, d, e, f, k2, W((i) + 2)); SB_RND(f, g, h, a, b, c, d, e, k3, W((i) + 3)); \
        SB_RND(e, f, g, h, a, b, c, d, k4, W((i) + 4)); SB_RND(d, e, f, g, h, a, b, c, k5, W((i) + 5)); \
        SB_RND(c, d, e, f, g, h, a, b, k6, W((i) + 6)); SB_RND(b, c, d, e, f, g, h, a, k7, W((i) + 7))
#define SB_WI(t) (w[t])

// The round constants are written into .bss by code (immediates) before the first block of every
// boot: crt0 cleared .bss, so nothing a previous program left in the data memory is read.
static uint32_t sb_k[64];
static int      sb_k_ready;
static void sb_setup(void) {
    if (sb_k_ready) return;
    uint32_t *k = sb_k;
#define SB_K8(i, a, b, c, d, e, f, g, h) \
        k[i] = a; k[i + 1] = b; k[i + 2] = c; k[i + 3] = d; k[i + 4] = e; k[i + 5] = f; k[i + 6] = g; k[i + 7] = h
    SB_K8(0,  0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5);
    SB_K8(8,  0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174);
    SB_K8(16, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da);
    SB_K8(24, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967);
    SB_K8(32, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85);
    SB_K8(40, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070);
    SB_K8(48, 0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3);
    SB_K8(56, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2);
#undef SB_K8
    sb_k_ready = 1;
}

// w: the block as 16 big-endian words (overwritten). Eight rounds unrolled per loop pass
__attribute__((noinline)) static void sb_compress(uint32_t *hs, uint32_t *w) {
    uint32_t a = hs[0], b = hs[1], c = hs[2], d = hs[3], e = hs[4], f = hs[5], g = hs[6], h = hs[7];
    const uint32_t *k = sb_k;
    for (int i = 0; i < 16; i += 8) {
        SB_R8(i, k[i], k[i + 1], k[i + 2], k[i + 3], k[i + 4], k[i + 5], k[i + 6], k[i + 7], SB_WI);
    }
    for (int i = 16; i < 64; i += 8) {
        SB_R8(i, k[i], k[i + 1], k[i + 2], k[i + 3], k[i + 4], k[i + 5], k[i + 6], k[i + 7], SB_W);
    }
    hs[0] += a; hs[1] += b; hs[2] += c; hs[3] += d; hs[4] += e; hs[5] += f; hs[6] += g; hs[7] += h;
}

static void sb_iv(uint32_t *h) {
    h[0] = 0x6a09e667; h[1] = 0xbb67ae85; h[2] = 0x3c6ef372; h[3] = 0xa54ff53a;
    h[4] = 0x510e527f; h[5] = 0x9b05688c; h[6] = 0x1f83d9ab; h[7] = 0x5be0cd19;
}

// one block, given as 16 words in memory order (little-endian loads of the message bytes)
static void sb_block(sb_ctx *c, const uint32_t *le) {
    uint32_t w[16];
    for (int i = 0; i < 16; i++) w[i] = sb_bswap(le[i]);
    if (c->first) { sb_iv(c->h); c->first = 0; }
    sb_compress(c->h, w);
}

static void sb_digest(sb_ctx *c, uint8_t *out) {
    for (int i = 0; i < 8; i++) {
        uint32_t v = c->h[i];
        out[4 * i] = (uint8_t)(v >> 24); out[4 * i + 1] = (uint8_t)(v >> 16);
        out[4 * i + 2] = (uint8_t)(v >> 8); out[4 * i + 3] = (uint8_t)v;
    }
}

#else
// ---- the secure boot unit's engine ------------------------------------------------------------
#include "soc.h"
#define SB_BASE      0x1A000000u
#define SB_ID        REG(SB_BASE + 0x000)
#define SB_CTRL      REG(SB_BASE + 0x004)
#define SB_STATUS    REG(SB_BASE + 0x008)
#define SB_CHAIN_N   REG(SB_BASE + 0x00C)
#define SB_M_LE(i)   REG(SB_BASE + 0x080 + 4 * (i))
#define SB_H_LE(i)   REG(SB_BASE + 0x0E0 + 4 * (i))
#define SB_INIT  0x1u
#define SB_START 0x2u
#define SB_CHAIN 0x4u
#define SB_BUSY  0x1u
#define SB_MBUSY 0x2u

static void sb_block(sb_ctx *c, const uint32_t *le) {
    while (SB_STATUS & SB_MBUSY) ;
    for (int i = 0; i < 16; i++) SB_M_LE(i) = le[i];
    SB_CTRL = SB_START | (c->first ? SB_INIT : 0);
    c->first = 0;
}

static void sb_digest(sb_ctx *c, uint8_t *out) {
    (void)c;
    while (SB_STATUS & SB_BUSY) ;
    for (int i = 0; i < 8; i++) {
        uint32_t v = SB_H_LE(i);
        out[4 * i] = (uint8_t)v; out[4 * i + 1] = (uint8_t)(v >> 8);
        out[4 * i + 2] = (uint8_t)(v >> 16); out[4 * i + 3] = (uint8_t)(v >> 24);
    }
}
#endif

// ---- streaming, common to both -----------------------------------------------------------------
static void sb_init(sb_ctx *c) {
#ifdef SB_SW
    sb_setup();
#endif
    c->n = 0;
    c->total = 0;
    c->first = 1;
}

static inline void sb_putbyte(sb_ctx *c, uint8_t b) {
    uint32_t k = c->n++;
    uint32_t sh = 8 * (k & 3);
    c->buf[k >> 2] = (c->buf[k >> 2] & ~(0xFFu << sh)) | ((uint32_t)b << sh);
    if (c->n == 64) { sb_block(c, c->buf); c->n = 0; }
}

static void sb_update(sb_ctx *c, const uint8_t *p, uint32_t len) {
    c->total += len;
    while (len && c->n) { sb_putbyte(c, *p++); len--; }
    if (len >= 64) {
        // whole blocks straight from the message: aligned loads, shifted together
        uint32_t off = (uint32_t)(uintptr_t)p & 3;
        const uint32_t *ap = (const uint32_t *)(uintptr_t)((uintptr_t)p - off);
        uint32_t w[16];
        if (off == 0) {
            for (; len >= 64; len -= 64, ap += 16, p += 64) sb_block(c, ap);
        } else {
            uint32_t sr = 8 * off, sl = 32 - sr, cur = ap[0];
            for (; len >= 64; len -= 64, p += 64) {
                for (int i = 0; i < 16; i++) {
                    uint32_t nx = ap[i + 1];
                    w[i] = (cur >> sr) | (nx << sl);
                    cur = nx;
                }
                ap += 16;
                sb_block(c, w);
            }
        }
    }
    while (len) { sb_putbyte(c, *p++); len--; }
}

static void sb_final(sb_ctx *c, uint8_t *out) {
    uint32_t bits = c->total << 3, hi = c->total >> 29;
    sb_putbyte(c, 0x80);
    while (c->n != 56) sb_putbyte(c, 0);
    sb_putbyte(c, 0); sb_putbyte(c, 0); sb_putbyte(c, 0); sb_putbyte(c, (uint8_t)hi);
    sb_putbyte(c, (uint8_t)(bits >> 24)); sb_putbyte(c, (uint8_t)(bits >> 16));
    sb_putbyte(c, (uint8_t)(bits >> 8)); sb_putbyte(c, (uint8_t)bits);
    sb_digest(c, out);
}

// tmp = H(I || u32str(q) || u16str(i) || u8str(j) || tmp) for j = start .. stop-1 (n = 32)
static void sb_chain(const uint8_t *I, uint32_t q, uint32_t i, uint8_t *tmp, uint32_t start, uint32_t stop) {
    if (start >= stop) return;
#ifdef SB_SW
    sb_setup();
#endif
    // the 55-byte message as big-endian words: I, q, then i, j and tmp a byte off the word grid
    uint32_t t[8];
    for (int k = 0; k < 8; k++)
        t[k] = ((uint32_t)tmp[4 * k] << 24) | ((uint32_t)tmp[4 * k + 1] << 16) |
               ((uint32_t)tmp[4 * k + 2] << 8) | tmp[4 * k + 3];
    uint32_t iw[4];
    for (int k = 0; k < 4; k++)
        iw[k] = ((uint32_t)I[4 * k] << 24) | ((uint32_t)I[4 * k + 1] << 16) |
                ((uint32_t)I[4 * k + 2] << 8) | I[4 * k + 3];
#ifdef SB_SW
    for (uint32_t j = start; j < stop; j++) {
        uint32_t w[16], h[8];
        w[0] = iw[0]; w[1] = iw[1]; w[2] = iw[2]; w[3] = iw[3]; w[4] = q;
        w[5] = (i << 16) | (j << 8) | (t[0] >> 24);
        for (int k = 0; k < 7; k++) w[6 + k] = (t[k] << 8) | (t[k + 1] >> 24);
        w[13] = (t[7] << 8) | 0x80;
        w[14] = 0;
        w[15] = 55 * 8;
        sb_iv(h);
        sb_compress(h, w);
        for (int k = 0; k < 8; k++) t[k] = h[k];
    }
#else
    while (SB_STATUS & (SB_MBUSY | SB_BUSY)) ;
    REG(SB_BASE + 0x040) = iw[0]; REG(SB_BASE + 0x044) = iw[1];
    REG(SB_BASE + 0x048) = iw[2]; REG(SB_BASE + 0x04C) = iw[3];
    REG(SB_BASE + 0x050) = q;
    REG(SB_BASE + 0x054) = (i << 16) | (start << 8) | (t[0] >> 24);
    for (int k = 0; k < 7; k++) REG(SB_BASE + 0x058 + 4 * k) = (t[k] << 8) | (t[k + 1] >> 24);
    REG(SB_BASE + 0x074) = t[7] << 8;
    SB_CHAIN_N = stop - start;
    SB_CTRL = SB_CHAIN;
    while (SB_STATUS & SB_BUSY) ;
    for (int k = 0; k < 8; k++) t[k] = REG(SB_BASE + 0x0C0 + 4 * k);
#endif
    for (int k = 0; k < 8; k++) {
        tmp[4 * k] = (uint8_t)(t[k] >> 24); tmp[4 * k + 1] = (uint8_t)(t[k] >> 16);
        tmp[4 * k + 2] = (uint8_t)(t[k] >> 8); tmp[4 * k + 3] = (uint8_t)t[k];
    }
}

// The handshake's software crypto for fw/wg.c (WireGuard build, guide 62): BLAKE2s (RFC 7693)
// with WireGuard's HASH, MAC, HMAC and KDF on top, and ChaCha20-Poly1305 (RFC 8439) for the few
// short fields a handshake seals (a static key, a timestamp, an empty message). The transport
// data's crypto is in hardware (wg/rtl); X25519 is in hardware too (wg_hw.h).
//
// Plain C with no dependencies, so wg/dv/test_fw_crypto.py builds it on the PC and checks it
// against wg/model/wgref.py and the RFC vectors. Not constant-time in every detail (the compares
// are), and nothing here wipes secrets: see docs/learn/62-wireguard-vpn.md.
#ifndef WG_CRYPTO_H
#define WG_CRYPTO_H
#include <stdint.h>
#include <stddef.h>

static inline uint32_t wg_ld32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline void wg_st32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static inline void wg_st64(uint8_t *p, uint64_t v) { wg_st32(p, (uint32_t)v); wg_st32(p + 4, (uint32_t)(v >> 32)); }
static void wg_cpy(void *d, const void *s, size_t n) {
    uint8_t *a = d; const uint8_t *b = s;
    while (n--) *a++ = *b++;
}
static void wg_zero(void *d, size_t n) {
    volatile uint8_t *a = d;
    while (n--) *a++ = 0;
}
// 0 if equal; the time doesn't depend on where they differ
static int wg_neq(const uint8_t *a, const uint8_t *b, size_t n) {
    uint8_t d = 0;
    while (n--) d |= *a++ ^ *b++;
    return d != 0;
}

// ---------------------------------------------------------------- BLAKE2s
typedef struct {
    uint32_t h[8];
    uint32_t t;                 // bytes so far (messages here are far below 2^32)
    uint8_t  buf[64];
    uint32_t n;                 // bytes in buf
    uint32_t outlen;
} b2s_t;

static const uint32_t B2S_IV[8] = {
    0x6A09E667u, 0xBB67AE85u, 0x3C6EF372u, 0xA54FF53Au,
    0x510E527Fu, 0x9B05688Cu, 0x1F83D9ABu, 0x5BE0CD19u};
static const uint8_t B2S_SIGMA[10][16] = {
    {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15},
    {14, 10, 4, 8, 9, 15, 13, 6, 1, 12, 0, 2, 11, 7, 5, 3},
    {11, 8, 12, 0, 5, 2, 15, 13, 10, 14, 3, 6, 7, 1, 9, 4},
    {7, 9, 3, 1, 13, 12, 11, 14, 2, 6, 5, 10, 4, 0, 15, 8},
    {9, 0, 5, 7, 2, 4, 10, 15, 14, 1, 11, 12, 6, 8, 3, 13},
    {2, 12, 6, 10, 0, 11, 8, 3, 4, 13, 7, 5, 15, 14, 1, 9},
    {12, 5, 1, 15, 14, 13, 4, 10, 0, 7, 6, 3, 9, 2, 8, 11},
    {13, 11, 7, 14, 12, 1, 3, 9, 5, 0, 15, 4, 8, 6, 2, 10},
    {6, 15, 14, 9, 11, 3, 0, 8, 12, 2, 13, 7, 1, 4, 10, 5},
    {10, 2, 8, 4, 7, 6, 1, 5, 15, 11, 9, 14, 3, 12, 13, 0}};

static inline uint32_t wg_rotr(uint32_t v, int c) { return (v >> c) | (v << (32 - c)); }

static void b2s_compress(b2s_t *s, int last) {
    uint32_t m[16], v[16];
    for (int i = 0; i < 16; i++) m[i] = wg_ld32(s->buf + 4 * i);
    for (int i = 0; i < 8; i++) { v[i] = s->h[i]; v[i + 8] = B2S_IV[i]; }
    v[12] ^= s->t;
    if (last) v[14] = ~v[14];
    for (int r = 0; r < 10; r++) {
        const uint8_t *g = B2S_SIGMA[r];
        for (int i = 0; i < 8; i++) {
            static const uint8_t A[8] = {0, 1, 2, 3, 0, 1, 2, 3}, B[8] = {4, 5, 6, 7, 5, 6, 7, 4},
                                 C[8] = {8, 9, 10, 11, 10, 11, 8, 9}, D[8] = {12, 13, 14, 15, 15, 12, 13, 14};
            uint32_t *a = &v[A[i]], *b = &v[B[i]], *c = &v[C[i]], *d = &v[D[i]];
            *a += *b + m[g[2 * i]];     *d = wg_rotr(*d ^ *a, 16);
            *c += *d;                   *b = wg_rotr(*b ^ *c, 12);
            *a += *b + m[g[2 * i + 1]]; *d = wg_rotr(*d ^ *a, 8);
            *c += *d;                   *b = wg_rotr(*b ^ *c, 7);
        }
    }
    for (int i = 0; i < 8; i++) s->h[i] ^= v[i] ^ v[i + 8];
}

static void b2s_init(b2s_t *s, uint32_t outlen, const uint8_t *key, uint32_t keylen) {
    for (int i = 0; i < 8; i++) s->h[i] = B2S_IV[i];
    s->h[0] ^= 0x01010000u ^ (keylen << 8) ^ outlen;
    s->t = 0; s->n = 0; s->outlen = outlen;
    if (keylen) {
        wg_zero(s->buf, 64);
        wg_cpy(s->buf, key, keylen);
        s->n = 64;
    }
}

static void b2s_update(b2s_t *s, const uint8_t *p, size_t len) {
    while (len) {
        if (s->n == 64) {                // a full block that isn't the last: compress it
            s->t += 64;
            b2s_compress(s, 0);
            s->n = 0;
        }
        uint32_t k = 64 - s->n;
        if (k > len) k = (uint32_t)len;
        wg_cpy(s->buf + s->n, p, k);
        s->n += k; p += k; len -= k;
    }
}

static void b2s_final(b2s_t *s, uint8_t *out) {
    s->t += s->n;
    for (uint32_t i = s->n; i < 64; i++) s->buf[i] = 0;
    b2s_compress(s, 1);
    uint8_t full[32];
    for (int i = 0; i < 8; i++) wg_st32(full + 4 * i, s->h[i]);
    wg_cpy(out, full, s->outlen);
}

// HASH(a || b), 32 bytes
static void wg_hash2(uint8_t out[32], const uint8_t *a, size_t alen, const uint8_t *b, size_t blen) {
    b2s_t s;
    b2s_init(&s, 32, 0, 0);
    b2s_update(&s, a, alen);
    b2s_update(&s, b, blen);
    b2s_final(&s, out);
}
// MAC(key, data): keyed BLAKE2s, 16 bytes (mac1, mac2)
static void wg_mac(uint8_t out[16], const uint8_t key[32], const uint8_t *p, size_t len) {
    b2s_t s;
    b2s_init(&s, 16, key, 32);
    b2s_update(&s, p, len);
    b2s_final(&s, out);
}
// HMAC-BLAKE2s(key (32 bytes), a || b)
static void wg_hmac(uint8_t out[32], const uint8_t key[32], const uint8_t *a, size_t alen,
                    const uint8_t *b, size_t blen) {
    uint8_t pad[64], inner[32];
    b2s_t s;
    for (int i = 0; i < 64; i++) pad[i] = (uint8_t)((i < 32 ? key[i] : 0) ^ 0x36);
    b2s_init(&s, 32, 0, 0);
    b2s_update(&s, pad, 64);
    b2s_update(&s, a, alen);
    b2s_update(&s, b, blen);
    b2s_final(&s, inner);
    for (int i = 0; i < 64; i++) pad[i] ^= 0x36 ^ 0x5C;
    b2s_init(&s, 32, 0, 0);
    b2s_update(&s, pad, 64);
    b2s_update(&s, inner, 32);
    b2s_final(&s, out);
    wg_zero(pad, 64); wg_zero(inner, 32);
}
// KDF_n(key, input) -> o1, o2, o3 (n = how many of them are non-null)
static void wg_kdf(uint8_t *o1, uint8_t *o2, uint8_t *o3, const uint8_t key[32],
                   const uint8_t *in, size_t inlen) {
    uint8_t t0[32], t[33];
    wg_hmac(t0, key, in, inlen, 0, 0);
    t[0] = 1;
    wg_hmac(t, t0, t, 1, 0, 0);               // τ1 = HMAC(τ0, 0x1)
    wg_cpy(o1, t, 32);
    if (o2) {
        t[32] = 2;
        wg_hmac(t, t0, t, 33, 0, 0);          // τ2 = HMAC(τ0, τ1 || 0x2)
        wg_cpy(o2, t, 32);
    }
    if (o3) {
        t[32] = 3;
        wg_hmac(t, t0, t, 33, 0, 0);
        wg_cpy(o3, t, 32);
    }
    wg_zero(t0, 32); wg_zero(t, 33);
}

// ---------------------------------------------------------------- ChaCha20 (RFC 8439 2.3)
static void wg_chacha_block(uint8_t out[64], const uint8_t key[32], uint32_t ctr, const uint8_t nonce[12]) {
    uint32_t in[16], x[16];
    in[0] = 0x61707865u; in[1] = 0x3320646Eu; in[2] = 0x79622D32u; in[3] = 0x6B206574u;
    for (int i = 0; i < 8; i++) in[4 + i] = wg_ld32(key + 4 * i);
    in[12] = ctr;
    for (int i = 0; i < 3; i++) in[13 + i] = wg_ld32(nonce + 4 * i);
    for (int i = 0; i < 16; i++) x[i] = in[i];
#define QR(a, b, c, d) \
    x[a] += x[b]; x[d] = wg_rotr(x[d] ^ x[a], 16); x[c] += x[d]; x[b] = wg_rotr(x[b] ^ x[c], 20); \
    x[a] += x[b]; x[d] = wg_rotr(x[d] ^ x[a], 24); x[c] += x[d]; x[b] = wg_rotr(x[b] ^ x[c], 25);
    for (int r = 0; r < 10; r++) {
        QR(0, 4, 8, 12) QR(1, 5, 9, 13) QR(2, 6, 10, 14) QR(3, 7, 11, 15)
        QR(0, 5, 10, 15) QR(1, 6, 11, 12) QR(2, 7, 8, 13) QR(3, 4, 9, 14)
    }
#undef QR
    for (int i = 0; i < 16; i++) wg_st32(out + 4 * i, x[i] + in[i]);
}

// ---------------------------------------------------------------- Poly1305 (RFC 8439 2.5)
typedef struct {
    uint32_t r[5], h[5], pad[4];
    uint8_t  buf[16];
    uint32_t n;
} poly_t;

static void poly_init(poly_t *p, const uint8_t key[32]) {
    uint32_t t0 = wg_ld32(key), t1 = wg_ld32(key + 4), t2 = wg_ld32(key + 8), t3 = wg_ld32(key + 12);
    p->r[0] = t0 & 0x3FFFFFFu;
    p->r[1] = ((t0 >> 26) | (t1 << 6)) & 0x3FFFF03u;
    p->r[2] = ((t1 >> 20) | (t2 << 12)) & 0x3FFC0FFu;
    p->r[3] = ((t2 >> 14) | (t3 << 18)) & 0x3F03FFFu;
    p->r[4] = (t3 >> 8) & 0x00FFFFFu;
    for (int i = 0; i < 5; i++) p->h[i] = 0;
    for (int i = 0; i < 4; i++) p->pad[i] = wg_ld32(key + 16 + 4 * i);
    p->n = 0;
}

static void poly_block(poly_t *p, const uint8_t m[16], uint32_t hibit) {
    uint32_t r0 = p->r[0], r1 = p->r[1], r2 = p->r[2], r3 = p->r[3], r4 = p->r[4];
    uint32_t s1 = r1 * 5, s2 = r2 * 5, s3 = r3 * 5, s4 = r4 * 5;
    uint32_t h0 = p->h[0] + (wg_ld32(m) & 0x3FFFFFFu);
    uint32_t h1 = p->h[1] + ((wg_ld32(m + 3) >> 2) & 0x3FFFFFFu);
    uint32_t h2 = p->h[2] + ((wg_ld32(m + 6) >> 4) & 0x3FFFFFFu);
    uint32_t h3 = p->h[3] + ((wg_ld32(m + 9) >> 6) & 0x3FFFFFFu);
    uint32_t h4 = p->h[4] + ((wg_ld32(m + 12) >> 8) | hibit);
    uint64_t d0 = (uint64_t)h0 * r0 + (uint64_t)h1 * s4 + (uint64_t)h2 * s3 + (uint64_t)h3 * s2 + (uint64_t)h4 * s1;
    uint64_t d1 = (uint64_t)h0 * r1 + (uint64_t)h1 * r0 + (uint64_t)h2 * s4 + (uint64_t)h3 * s3 + (uint64_t)h4 * s2;
    uint64_t d2 = (uint64_t)h0 * r2 + (uint64_t)h1 * r1 + (uint64_t)h2 * r0 + (uint64_t)h3 * s4 + (uint64_t)h4 * s3;
    uint64_t d3 = (uint64_t)h0 * r3 + (uint64_t)h1 * r2 + (uint64_t)h2 * r1 + (uint64_t)h3 * r0 + (uint64_t)h4 * s4;
    uint64_t d4 = (uint64_t)h0 * r4 + (uint64_t)h1 * r3 + (uint64_t)h2 * r2 + (uint64_t)h3 * r1 + (uint64_t)h4 * r0;
    uint32_t c;
    c = (uint32_t)(d0 >> 26); h0 = (uint32_t)d0 & 0x3FFFFFFu; d1 += c;
    c = (uint32_t)(d1 >> 26); h1 = (uint32_t)d1 & 0x3FFFFFFu; d2 += c;
    c = (uint32_t)(d2 >> 26); h2 = (uint32_t)d2 & 0x3FFFFFFu; d3 += c;
    c = (uint32_t)(d3 >> 26); h3 = (uint32_t)d3 & 0x3FFFFFFu; d4 += c;
    c = (uint32_t)(d4 >> 26); h4 = (uint32_t)d4 & 0x3FFFFFFu;
    h0 += c * 5; c = h0 >> 26; h0 &= 0x3FFFFFFu; h1 += c;
    p->h[0] = h0; p->h[1] = h1; p->h[2] = h2; p->h[3] = h3; p->h[4] = h4;
}

static void poly_update(poly_t *p, const uint8_t *m, size_t len) {
    while (len) {
        uint32_t k = 16 - p->n;
        if (k > len) k = (uint32_t)len;
        wg_cpy(p->buf + p->n, m, k);
        p->n += k; m += k; len -= k;
        if (p->n == 16) { poly_block(p, p->buf, 1u << 24); p->n = 0; }
    }
}
// the AEAD's zero padding up to a multiple of 16
static void poly_pad16(poly_t *p) {
    if (p->n) {
        for (uint32_t i = p->n; i < 16; i++) p->buf[i] = 0;
        poly_block(p, p->buf, 1u << 24);
        p->n = 0;
    }
}

static void poly_finish(poly_t *p, uint8_t tag[16]) {
    if (p->n) {                                  // a bare message's short last block
        p->buf[p->n] = 1;
        for (uint32_t i = p->n + 1; i < 16; i++) p->buf[i] = 0;
        poly_block(p, p->buf, 0);
    }
    uint32_t h0 = p->h[0], h1 = p->h[1], h2 = p->h[2], h3 = p->h[3], h4 = p->h[4], c;
    c = h1 >> 26; h1 &= 0x3FFFFFFu; h2 += c;
    c = h2 >> 26; h2 &= 0x3FFFFFFu; h3 += c;
    c = h3 >> 26; h3 &= 0x3FFFFFFu; h4 += c;
    c = h4 >> 26; h4 &= 0x3FFFFFFu; h0 += c * 5;
    c = h0 >> 26; h0 &= 0x3FFFFFFu; h1 += c;
    uint32_t g0 = h0 + 5; c = g0 >> 26; g0 &= 0x3FFFFFFu;
    uint32_t g1 = h1 + c; c = g1 >> 26; g1 &= 0x3FFFFFFu;
    uint32_t g2 = h2 + c; c = g2 >> 26; g2 &= 0x3FFFFFFu;
    uint32_t g3 = h3 + c; c = g3 >> 26; g3 &= 0x3FFFFFFu;
    uint32_t g4 = h4 + c - (1u << 26);
    uint32_t mask = (g4 >> 31) - 1;              // all ones if h >= p: take g
    h0 = (h0 & ~mask) | (g0 & mask); h1 = (h1 & ~mask) | (g1 & mask);
    h2 = (h2 & ~mask) | (g2 & mask); h3 = (h3 & ~mask) | (g3 & mask);
    h4 = (h4 & ~mask) | (g4 & mask);
    uint32_t w0 = h0 | (h1 << 26), w1 = (h1 >> 6) | (h2 << 20), w2 = (h2 >> 12) | (h3 << 14), w3 = (h3 >> 18) | (h4 << 8);
    uint64_t f;
    f = (uint64_t)w0 + p->pad[0];             wg_st32(tag, (uint32_t)f);
    f = (uint64_t)w1 + p->pad[1] + (f >> 32); wg_st32(tag + 4, (uint32_t)f);
    f = (uint64_t)w2 + p->pad[2] + (f >> 32); wg_st32(tag + 8, (uint32_t)f);
    f = (uint64_t)w3 + p->pad[3] + (f >> 32); wg_st32(tag + 12, (uint32_t)f);
}

// ---------------------------------------------------------------- ChaCha20-Poly1305 (RFC 8439 2.8)
static void aead_core(uint8_t tag[16], const uint8_t key[32], const uint8_t nonce[12],
                      const uint8_t *ct, size_t len, const uint8_t *aad, size_t alen) {
    uint8_t blk[64], lens[16];
    poly_t p;
    wg_chacha_block(blk, key, 0, nonce);
    poly_init(&p, blk);
    poly_update(&p, aad, alen); poly_pad16(&p);
    poly_update(&p, ct, len);   poly_pad16(&p);
    wg_st64(lens, alen); wg_st64(lens + 8, len);
    poly_update(&p, lens, 16);
    poly_finish(&p, tag);
    wg_zero(blk, 64); wg_zero(&p, sizeof p);
}
static void chacha_xor(uint8_t *out, const uint8_t *in, size_t len, const uint8_t key[32], const uint8_t nonce[12]) {
    uint8_t ks[64];
    for (uint32_t ctr = 1; len; ctr++) {
        wg_chacha_block(ks, key, ctr, nonce);
        size_t k = len < 64 ? len : 64;
        for (size_t i = 0; i < k; i++) out[i] = in[i] ^ ks[i];
        out += k; in += k; len -= k;
    }
    wg_zero(ks, 64);
}
// out = ciphertext || tag (len + 16 bytes); out may be in
static void wg_aead_seal_n(uint8_t *out, const uint8_t key[32], const uint8_t nonce[12],
                           const uint8_t *pt, size_t len, const uint8_t *aad, size_t alen) {
    chacha_xor(out, pt, len, key, nonce);
    aead_core(out + len, key, nonce, out, len, aad, alen);
}
// in = ciphertext || tag (len + 16 bytes) -> out (len bytes); 0 if it authenticates
static int wg_aead_open_n(uint8_t *out, const uint8_t key[32], const uint8_t nonce[12],
                          const uint8_t *in, size_t len, const uint8_t *aad, size_t alen) {
    uint8_t tag[16];
    aead_core(tag, key, nonce, in, len, aad, alen);
    if (wg_neq(tag, in + len, 16)) return -1;
    chacha_xor(out, in, len, key, nonce);
    return 0;
}
// WireGuard's nonce: 32 zero bits, then a 64-bit counter (the handshake always uses 0)
static void wg_aead_seal(uint8_t *out, const uint8_t key[32], uint64_t ctr, const uint8_t *pt, size_t len,
                         const uint8_t *aad, size_t alen) {
    uint8_t n[12] = {0};
    wg_st64(n + 4, ctr);
    wg_aead_seal_n(out, key, n, pt, len, aad, alen);
}
static int wg_aead_open(uint8_t *out, const uint8_t key[32], uint64_t ctr, const uint8_t *in, size_t len,
                        const uint8_t *aad, size_t alen) {
    uint8_t n[12] = {0};
    wg_st64(n + 4, ctr);
    return wg_aead_open_n(out, key, n, in, len, aad, alen);
}
#endif

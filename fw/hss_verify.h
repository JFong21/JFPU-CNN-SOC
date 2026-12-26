// HSS / LMS signature verification (RFC 8554 sections 4.6, 5.4.2, 6.3) for the secure boot ROM
// (guide 49), on fw/sb_hash.h. The same file builds for the PC (SB_HOST, with SB_SW), where
// sboot/dv/test_hss_c.py checks it against the RFC's test cases, NIST's vectors and the Python
// reference on altered signatures.
//
// Supported: LMS_SHA256_M32_H5..H25 with LMOTS_SHA256_N32_W4 or _W8, up to HSS_MAX_LEVELS levels.
// W1 and W2 are refused (their 133-265 chain ends would need up to 8.5 KB of stack here).
//
// hss_verify(pub, pub_len, msg, msg_len, sig, sig_len, q_out) returns 0 for a good signature, or
// a reason (HSS_E_*). Every length is checked against the parameter sets before anything is read,
// so a signature that is too short, too long, or has unknown types is refused without reading past
// its end. q_out (32 bytes) gets the bottom level's message digest Q = H(I || q || D_MESG || C || msg),
// which the boot ROM records as its measurement of what it started.
#pragma once
#include <stdint.h>
#include "sb_hash.h"

#define HSS_MAX_LEVELS 2
#define HSS_E_FORMAT   1      // a length or type field doesn't fit
#define HSS_E_PARAMS   2      // a parameter set this verifier doesn't support
#define HSS_E_SIG      3      // the signature doesn't verify

#define LMS_D_PBLC 0x8080u
#define LMS_D_MESG 0x8181u
#define LMS_D_LEAF 0x8282u
#define LMS_D_INTR 0x8383u
#define LMOTS_P_MAX 67

static uint32_t be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static void put_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}

static int bytes_eq(const uint8_t *a, const uint8_t *b, uint32_t n) {
    uint32_t d = 0;
    for (uint32_t i = 0; i < n; i++) d |= (uint32_t)(a[i] ^ b[i]);
    return d == 0;
}

// LMS tree height for a type (n = m = 32), 0 if unsupported
static uint32_t lms_h(uint32_t type) {
    if (type == 5) return 5;
    if (type == 6) return 10;
    if (type == 7) return 15;
    if (type == 8) return 20;
    if (type == 9) return 25;
    return 0;
}

// LMOTS Winternitz width, 0 if unsupported; p chains and checksum shift ls
static uint32_t lmots_w(uint32_t type, uint32_t *p, uint32_t *ls) {
    if (type == 3) { *p = 67; *ls = 4; return 4; }
    if (type == 4) { *p = 34; *ls = 0; return 8; }
    return 0;
}

// the length of an LMS signature at sig, 0 if it can't be one (unknown or unsupported types)
static uint32_t lms_sig_len(const uint8_t *sig, uint32_t avail) {
    uint32_t p = 0, ls = 0, w, h;
    if (avail < 8) return 0;
    w = lmots_w(be32(sig + 4), &p, &ls);
    if (!w) return 0;
    uint32_t t = 8 + 32 * (p + 1);            // q, then the LMOTS signature
    if (avail < t + 4) return 0;
    h = lms_h(be32(sig + t));
    if (!h) return 0;
    return t + 4 + 32 * h;
}

static uint32_t lmots_coef(const uint8_t *s, uint32_t i, uint32_t w) {
    uint32_t mask = (1u << w) - 1;
    return (s[(i * w) >> 3] >> (8 - (w * (i % (8 / w)) + w))) & mask;
}

// Algorithm 6a: does sig (exactly sig_len bytes) sign msg under the LMS public key pub (56 bytes)?
static int lms_verify(const uint8_t *pub, const uint8_t *msg, uint32_t msg_len,
                      const uint8_t *sig, uint32_t sig_len, uint8_t *q_out) {
    uint32_t lms_type = be32(pub), ots_type = be32(pub + 4);
    uint32_t p = 0, ls = 0, w = lmots_w(ots_type, &p, &ls), h = lms_h(lms_type);
    if (!w || !h) return HSS_E_PARAMS;
    if (lms_sig_len(sig, sig_len) != sig_len) return HSS_E_FORMAT;
    const uint8_t *I = pub + 8, *T1 = pub + 24;
    uint32_t q = be32(sig);
    if (be32(sig + 4) != ots_type) return HSS_E_SIG;
    const uint8_t *C = sig + 8, *y = sig + 40;
    uint32_t t = 8 + 32 * (p + 1);
    if (be32(sig + t) != lms_type) return HSS_E_SIG;
    if (q >= (1u << h)) return HSS_E_SIG;
    const uint8_t *path = sig + t + 4;

    // Q = H(I || u32str(q) || u16str(D_MESG) || C || message), then Q || Cksm(Q)
    uint8_t hdr[22], Q[34];
    sb_ctx c;
    for (int k = 0; k < 16; k++) hdr[k] = I[k];
    put_be32(hdr + 16, q);
    hdr[20] = (uint8_t)(LMS_D_MESG >> 8); hdr[21] = (uint8_t)LMS_D_MESG;
    sb_init(&c);
    sb_update(&c, hdr, 22);
    sb_update(&c, C, 32);
    sb_update(&c, msg, msg_len);
    sb_final(&c, Q);
    if (q_out) for (int k = 0; k < 32; k++) q_out[k] = Q[k];
    uint32_t sum = 0, top = (1u << w) - 1;
    for (uint32_t i = 0; i < 256 / w; i++) sum += top - lmots_coef(Q, i, w);
    sum <<= ls;
    Q[32] = (uint8_t)(sum >> 8); Q[33] = (uint8_t)sum;

    // the chain ends z[i], then Kc = H(I || u32str(q) || u16str(D_PBLC) || z[0] || ... || z[p-1])
    uint8_t z[LMOTS_P_MAX][32];
    for (uint32_t i = 0; i < p; i++) {
        for (int k = 0; k < 32; k++) z[i][k] = y[32 * i + k];
        sb_chain(I, q, i, z[i], lmots_coef(Q, i, w), top);
    }
    uint8_t node[32];
    hdr[20] = (uint8_t)(LMS_D_PBLC >> 8); hdr[21] = (uint8_t)LMS_D_PBLC;
    sb_init(&c);
    sb_update(&c, hdr, 22);
    sb_update(&c, &z[0][0], 32 * p);
    sb_final(&c, node);

    // up the tree: the leaf, then the path to the root
    uint32_t r = (1u << h) + q;
    uint8_t b[22 + 64];
    for (int k = 0; k < 16; k++) b[k] = I[k];
    put_be32(b + 16, r);
    b[20] = (uint8_t)(LMS_D_LEAF >> 8); b[21] = (uint8_t)LMS_D_LEAF;
    for (int k = 0; k < 32; k++) b[22 + k] = node[k];
    sb_init(&c);
    sb_update(&c, b, 54);
    sb_final(&c, node);
    for (uint32_t i = 0; i < h; i++, r >>= 1) {
        put_be32(b + 16, r >> 1);
        b[20] = (uint8_t)(LMS_D_INTR >> 8); b[21] = (uint8_t)LMS_D_INTR;
        const uint8_t *left = (r & 1) ? path + 32 * i : node;
        const uint8_t *right = (r & 1) ? node : path + 32 * i;
        for (int k = 0; k < 32; k++) { b[22 + k] = left[k]; b[54 + k] = right[k]; }
        sb_init(&c);
        sb_update(&c, b, 86);
        sb_final(&c, node);
    }
    return bytes_eq(node, T1, 32) ? 0 : HSS_E_SIG;
}

// RFC 8554 6.3: does sig sign msg under the HSS public key pub?
static int hss_verify(const uint8_t *pub, uint32_t pub_len, const uint8_t *msg, uint32_t msg_len,
                      const uint8_t *sig, uint32_t sig_len, uint8_t *q_out) {
    if (pub_len != 60 || sig_len < 4) return HSS_E_FORMAT;
    uint32_t L = be32(pub), nspk = be32(sig);
    if (L < 1 || L > HSS_MAX_LEVELS) return HSS_E_PARAMS;
    if (nspk + 1 != L) return HSS_E_SIG;
    const uint8_t *key = pub + 4;
    uint32_t off = 4;
    for (uint32_t lv = 0; lv < nspk; lv++) {
        uint32_t n = lms_sig_len(sig + off, sig_len - off);
        if (!n) return HSS_E_FORMAT;
        if (sig_len - off < n + 56) return HSS_E_FORMAT;
        const uint8_t *s = sig + off, *next = sig + off + n;
        int e = lms_verify(key, next, 56, s, n, 0);
        if (e) return e;
        key = next;
        off += n + 56;
    }
    return lms_verify(key, msg, msg_len, sig + off, sig_len - off, q_out);
}

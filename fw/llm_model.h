// The tiny language model's forward pass and sampler (guide 46), shared word for word by the
// firmware (fw/llm.c, on the SoC) and the PC reference (llm/model/llm_ref.c). Every matrix-vector
// product goes through a backend: the matrix engine (mve, LLM = 1 build), the CPU itself with
// the neural-network instructions, or the PC's C model of the engine. All three give the same
// int32 sums, and everything around them is integer arithmetic, so the SoC and the PC make the
// same text character for character. llm/model/llmint.py is the same arithmetic in Python,
// used to measure what quantization costs.
//
// Numbers:
//   - weights: int8, a scale per row, folded with 1/127 into a 15-bit multiplier M[r] and a
//     shift SH per matrix (llm_params.h). A product's int32 sums come back to fixed point by
//     llm_requant, which the matrix engine does itself as each row finishes (its M buffer holds
//     every multiplier, LLM_MALL)
//   - vectors between products (the residual stream, norms, q/k/v, attention, hidden, logits):
//     int32 fixed point with 16 fraction bits ("Q16")
//   - a vector going into a product: int8 with one scale (q = round(v * 127 / max|v|)); keys
//     and values one scale per head, kept for every cached position
//   - softmax: e^x from a 257-entry table of 2^-f; RMSNorm: an integer square root
#pragma once
#include <stdint.h>
#include "llm_params.h"

// how a product's sums come back to fixed point: llm_requant(sum, am, LLM_MALL[moff + r], k),
// then max(0, .) if relu
typedef struct {
    int32_t am;
    int k, moff, relu;
} llm_rq;

typedef struct {
    // put n int8s (n a multiple of 4) at byte off (a multiple of 4) of the engine's X buffer
    void (*put_x)(int off, const int8_t *v, int n);
    // y[r] = sum_c int8 [base + r*stride + c] * X[xoff + c], r < rows, c < cols (multiples of 16),
    // requantized when rq isn't 0; returns the largest |y[r]|
    int32_t (*mv)(uint32_t base, uint32_t stride, int rows, int cols, int xoff, int32_t *y, const llm_rq *rq);
    // byte [base + i*stride] = X[xoff + i], i < n
    void (*st)(uint32_t base, uint32_t stride, int n, int xoff);
    const uint8_t *img;          // where the CPU reads the model image (the embeddings)
    uint32_t kv;                 // the attention cache's byte offset (LLM_KV or the second copy)
} llm_backend;

// profiling hooks (fw/llm.c -DLLM_PROF): LLM_MARK(k) charges the clocks since the last mark to
// bucket k. Empty otherwise
#ifndef LLM_MARK
#define LLM_MARK(k) ((void)0)
#endif
enum { P_EMB, P_NORM, P_MV, P_SCALE, P_KV, P_SCORE, P_SOFTMAX, P_AV, P_FFN, P_HEAD, P_N };

#define LLM_Q        16
#define LLM_EPS_Q32  42950        // RMSNorm's 1e-5, x 2^32
#define LLM_LOG2E    94548        // log2(e) x 2^16
#define LLM_ATT_C    47074        // 2^32 / (127^2 sqrt(LLM_HD)): the score scale (q k / sqrt(LLM_HD) in
                                  // Q16 = sum * max|k| / 2^16 * (max|q| LLM_ATT_C / 2^16) / 2^16)

typedef struct {
    int32_t h[LLM_D];                       // the residual stream
    int32_t x[LLM_F];                       // scratch: a vector on its way into a product
    int32_t qkv[3 * LLM_D];
    int32_t att[LLM_D];
    int32_t sc[LLM_CTX];                    // one head's attention scores, then e^(s - max)
    int32_t logits[LLM_V];
    int32_t y[LLM_F > 3 * LLM_D ? LLM_F : 3 * LLM_D];
    int8_t  xq[LLM_F > 2 * LLM_D ? LLM_F : 2 * LLM_D];
    int32_t ks[LLM_L][LLM_CTX][LLM_H];      // key and value scales (max |k|, Q16) of every cached position
    int32_t vs[LLM_L][LLM_CTX][LLM_H];
    uint32_t rng;
} llm_state;

// 2^(-k/256) x 2^16, k = 0..256
static const uint32_t LLM_EXP2[257] = {
#include "llm_exp2.h"
};

static inline int64_t llm_rsr(int64_t x, int s) {      // x / 2^s, rounded (half up)
    return s > 0 ? (x + ((int64_t)1 << (s - 1))) >> s : x << -s;
}

// the high word of a 32 x 32 product: floor(a b / 2^32), one mulh on the core
static inline int32_t llm_mulh(int32_t a, int32_t b) {
    return (int32_t)(((int64_t)a * b) >> 32);
}

// e^d x 2^16 for d <= 0 in Q16 (0 below -32)
static int32_t llm_exp(int32_t d) {
    if (d <= -(32 << 16)) return 0;
    uint32_t t = (uint32_t)llm_mulh(-d << 10, LLM_LOG2E << 6);     // -d log2 e, Q16
    uint32_t n = t >> 16, f = t & 0xFFFF;
    if (n > 16) return 0;
    uint32_t i = f >> 8, fr = f & 0xFF;
    uint32_t v = LLM_EXP2[i] - (((LLM_EXP2[i] - LLM_EXP2[i + 1]) * fr + 128) >> 8);
    return (int32_t)(n ? (v + (1u << (n - 1))) >> n : v);
}

static uint32_t llm_isqrt(uint64_t x) {                // floor(sqrt(x))
    uint64_t r = 0, bit = (uint64_t)1 << 62;
    while (bit > x) bit >>= 2;
    while (bit) {
        if (x >= r + bit) { x -= r + bit; r = (r >> 1) + bit; }
        else r >>= 1;
        bit >>= 2;
    }
    return (uint32_t)r;
}

static inline int llm_bits(uint32_t v) {               // bit length
    int n = 0;
    while (v) { n++; v >>= 1; }
    return n;
}

static uint32_t llm_maxabs(const int32_t *v, int n) {
    uint32_t a = 0;
    for (int i = 0; i < n; i++) {
        uint32_t m = (uint32_t)(v[i] < 0 ? -v[i] : v[i]);
        if (m > a) a = m;
    }
    return a;
}

// int8 with one scale, a = max|v| known: q = round(v * 127 / a); n is padded to a multiple of
// 16 with zeros in q. v and a are taken down to 16 bits first: q has only 7. Returns a
static int32_t llm_quant_a(const int32_t *v, int n, uint32_t a, int8_t *q) {
    int n16 = (n + 15) & ~15;
    for (int i = n; i < n16; i++) q[i] = 0;
    if (a == 0) {
        for (int i = 0; i < n; i++) q[i] = 0;
        return 0;
    }
    int s = llm_bits(a) - 16;
    if (s < 0) s = 0;
    int32_t inv = (int32_t)((127u << 16) / (a >> s));
    for (int i = 0; i < n; i++) {
        int32_t r = ((v[i] >> s) * inv + 32768) >> 16;
        q[i] = (int8_t)(r > 127 ? 127 : r < -127 ? -127 : r);
    }
    return (int32_t)a;
}

static int32_t llm_quant(const int32_t *v, int n, int8_t *q) {
    return llm_quant_a(v, n, llm_maxabs(v, n), q);
}

// a product's int32 sum s back to Q16: s * a * M / 2^sh, a the input's max (its int8 scale) =
// am 2^e. |s| < 2^24 (at most 1024 columns) and am M < 2^30, so one mulh takes s am M / 2^24
// and a shift of k = sh - e - 24 finishes it. The matrix engine does the same per row (SCALE)
static inline int32_t llm_requant(int32_t s, int32_t am, int32_t m, int k) {
    return (llm_mulh((int32_t)((uint32_t)s << 7), (int32_t)((uint32_t)(am * m) << 1)) + (1 << (k - 1))) >> k;
}

// a software backend's last step for row r (the engine's requantize stage): returns y, keeps
// the largest |y| in *mx
static inline int32_t llm_post(int32_t v, const llm_rq *rq, int r, uint32_t *mx) {
    if (rq) {
        v = llm_requant(v, rq->am, LLM_MALL[rq->moff + r], rq->k);
        if (rq->relu && v < 0) v = 0;
    }
    uint32_t m = (uint32_t)(v < 0 ? -v : v);
    if (m > *mx) *mx = m;
    return v;
}

static llm_rq llm_rq_make(int32_t a, int sh, int moff, int relu) {
    llm_rq q;
    int e = llm_bits((uint32_t)a) - 15;
    if (e < 0) e = 0;
    q.am = (a + ((1 << e) >> 1)) >> e;
    q.k = sh - e - 24;
    if (q.k < 1) q.k = 1;                   // (an input over 2^23 in Q16: never for this model)
    if (q.k > 31) q.k = 31;
    q.moff = moff;
    q.relu = relu;
    return q;
}

// RMSNorm with gain g (Q14), then int8 into the X buffer at 0; returns the int8 scale.
// The int8 conversion divides by the largest element, so the norm's 1/rms only changes that
// scale: q comes from h g, and the scale is max|h g| / rms
static int32_t llm_norm_in(const llm_backend *b, llm_state *s, const int32_t *g) {
    uint64_t ss = 0;
    // The 32-bit products (one mul, one mulh) are exact for |h| < 2^22 (64.0); the largest residual
    // seen on held-out text is ~2^20.8 (llmint.py evalint). Past that, 64-bit products give the
    // same numbers instead of wrapping (good to |h| < 2^27); the branch costs ~1% vs always 64-bit's 2%
    for (int i = 0; i < LLM_D; i++) {
        int32_t h = s->h[i], v = h >> 8;
        if ((uint32_t)h + (1u << 22) < (1u << 23)) {
            ss += (uint32_t)(v * v);                               // h^2 / 2^16
            s->x[i] = llm_mulh(h << 8, g[i] << 14);                 // h g / 2^10 (g < 2^17)
        } else {
            ss += (uint64_t)((int64_t)v * v);
            s->x[i] = (int32_t)(((int64_t)h * g[i]) >> 10);
        }
    }
    uint32_t rms = llm_isqrt((ss << 16) / LLM_D + LLM_EPS_Q32);   // Q16
    uint32_t r = 0xFFFFFFFFu / rms;                                // 1 / rms, Q16
    int32_t a = llm_quant(s->x, LLM_D, s->xq);
    b->put_x(0, s->xq, LLM_D);
    return (int32_t)(((int64_t)a * r) >> 20);
}

static inline int32_t llm_emb(const llm_backend *b, uint32_t off, int i) {
    return ((const int32_t *)(b->img + off))[i];
}

// one token at position pos through the model: s->logits (Q16)
static void llm_forward(const llm_backend *b, llm_state *s, int tok, int pos) {
    const uint32_t kbase = b->kv, vbase = b->kv + LLM_L * LLM_CTX * LLM_D;
    LLM_MARK(P_HEAD);
    for (int i = 0; i < LLM_D; i++)
        s->h[i] = llm_emb(b, LLM_TOK, tok * LLM_D + i) + llm_emb(b, LLM_POS, pos * LLM_D + i);
    LLM_MARK(P_EMB);
    for (int l = 0; l < LLM_L; l++) {
        const uint32_t kl = kbase + (uint32_t)l * LLM_CTX * LLM_D, vl = vbase + (uint32_t)l * LLM_D * LLM_CTX;
        // ---- attention: q, k and v in one product
        int32_t a = llm_norm_in(b, s, LLM_G1[l]);
        LLM_MARK(P_NORM);
        llm_rq rq = llm_rq_make(a, LLM_SHQKV[l], LLM_MO_QKV[l], 0);
        b->mv(LLM_WQKV[l], LLM_D, 3 * LLM_D, LLM_D, 0, s->qkv, &rq);
        LLM_MARK(P_MV);
        // this position's key (a row of K) and value (a column of VT) into the cache, per head
        for (int h = 0; h < LLM_H; h++) {
            s->ks[l][pos][h] = llm_quant(&s->qkv[LLM_D + h * LLM_HD], LLM_HD, &s->xq[h * LLM_HD]);
            s->vs[l][pos][h] = llm_quant(&s->qkv[2 * LLM_D + h * LLM_HD], LLM_HD, &s->xq[LLM_D + h * LLM_HD]);
        }
        b->put_x(0, s->xq, 2 * LLM_D);
        b->st(kl + (uint32_t)pos * LLM_D, 1, LLM_D, 0);
        b->st(vl + (uint32_t)pos, LLM_CTX, LLM_D, LLM_D);
        LLM_MARK(P_KV);
        int n = pos + 1, n16 = (n + 15) & ~15;
        for (int h = 0; h < LLM_H; h++) {
            // scores: this head's query against every cached key
            int32_t aq = llm_quant(&s->qkv[h * LLM_HD], LLM_HD, s->xq);
            b->put_x(0, s->xq, LLM_HD);
            b->mv(kl + h * LLM_HD, LLM_D, n, LLM_HD, 0, s->y, 0);
            LLM_MARK(P_SCORE);
            int32_t cq = (int32_t)(((int64_t)aq * LLM_ATT_C) >> 16);
            int32_t m = INT32_MIN;
            for (int j = 0; j < n; j++) {
                s->sc[j] = (int32_t)llm_rsr(llm_rsr((int64_t)s->y[j] * s->ks[l][j][h], 16) * cq, 16);
                if (s->sc[j] > m) m = s->sc[j];
            }
            // e^(s - max), and those times each position's value scale (the softmax's 1/sum is
            // taken out after the product): int8, so the weighted sum of values is one
            // product with VT (a row per dimension, a column per position)
            uint32_t sum = 0;
            for (int j = 0; j < n; j++) {
                int32_t e = llm_exp(s->sc[j] - m);
                sum += (uint32_t)e;
                s->sc[j] = llm_mulh(e << 14, s->vs[l][j][h] << 2);       // e vs / 2^16
            }
            int32_t au = llm_quant(s->sc, n, s->xq);
            b->put_x(0, s->xq, n16);
            LLM_MARK(P_SOFTMAX);
            b->mv(vl + (uint32_t)h * LLM_HD * LLM_CTX, LLM_CTX, LLM_HD, n16, 0, s->y, 0);
            int64_t ca = ((int64_t)au << 32) / ((int64_t)16129 * sum);   // au 2^32 / (127^2 sum)
            for (int i = 0; i < LLM_HD; i++) s->att[h * LLM_HD + i] = (int32_t)llm_rsr(s->y[i] * ca, 16);
            LLM_MARK(P_AV);
        }
        a = llm_quant(s->att, LLM_D, s->xq);
        b->put_x(0, s->xq, LLM_D);
        rq = llm_rq_make(a, LLM_SHO[l], LLM_MO_O[l], 0);
        b->mv(LLM_WO[l], LLM_D, LLM_D, LLM_D, 0, s->x, &rq);
        for (int r = 0; r < LLM_D; r++) s->h[r] += s->x[r];
        LLM_MARK(P_SCALE);
        // ---- feed-forward
        a = llm_norm_in(b, s, LLM_G2[l]);
        LLM_MARK(P_NORM);
        rq = llm_rq_make(a, LLM_SH1[l], LLM_MO_1[l], 1);
        uint32_t mx = (uint32_t)b->mv(LLM_W1[l], LLM_D, LLM_F, LLM_D, 0, s->x, &rq);
        LLM_MARK(P_MV);
        a = llm_quant_a(s->x, LLM_F, mx, s->xq);
        b->put_x(0, s->xq, LLM_F);
        LLM_MARK(P_FFN);
        rq = llm_rq_make(a, LLM_SH2[l], LLM_MO_2[l], 0);
        b->mv(LLM_W2[l], LLM_F, LLM_D, LLM_F, 0, s->x, &rq);
        LLM_MARK(P_MV);
        for (int r = 0; r < LLM_D; r++) s->h[r] += s->x[r];
        LLM_MARK(P_SCALE);
    }
    int32_t a = llm_norm_in(b, s, LLM_GF);
    llm_rq rq = llm_rq_make(a, LLM_SHHEAD, LLM_MO_HEAD, 0);
    b->mv(LLM_HEAD, LLM_D, LLM_V, LLM_D, 0, s->logits, &rq);
}

static uint32_t llm_rand(llm_state *s) {      // xorshift32
    uint32_t x = s->rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return s->rng = x;
}

// the next token: argmax when greedy, else drawn from softmax(logits / 0.8)
static int llm_sample(llm_state *s, int greedy) {
    int best = 0;
    for (int i = 1; i < LLM_V; i++)
        if (s->logits[i] > s->logits[best]) best = i;
    if (greedy) return best;
    uint32_t sum = 0;
    for (int i = 0; i < LLM_V; i++) {
        s->x[i] = llm_exp((int32_t)(((int64_t)(s->logits[i] - s->logits[best]) * 5) >> 2));
        sum += (uint32_t)s->x[i];
    }
    uint32_t u = (uint32_t)(((uint64_t)(llm_rand(s) >> 8) * sum) >> 24), c = 0;
    for (int i = 0; i < LLM_V; i++) {
        c += (uint32_t)s->x[i];
        if (c > u) return i;
    }
    return LLM_V - 1;
}

static int llm_index(char ch) {
    for (int i = 0; i < LLM_V; i++)
        if (LLM_CHARS[i] == ch) return i;
    return 0;
}

// the demo both sides run: feed the prompt, then generate until n characters or the context
// is full, calling emit(ch) for every generated character
static void llm_generate(const llm_backend *b, llm_state *s, const char *prompt, int n, int greedy,
                         uint32_t seed, void (*emit)(char)) {
    s->rng = seed ? seed : 1;
    int pos = 0, tok = llm_index(prompt[0]);
    for (const char *p = prompt + 1; *p && pos < LLM_CTX - 1; p++) {
        llm_forward(b, s, tok, pos++);
        tok = llm_index(*p);
    }
    for (int i = 0; i < n && pos < LLM_CTX; i++) {
        llm_forward(b, s, tok, pos++);
        tok = llm_sample(s, greedy);
        emit(LLM_CHARS[tok]);
    }
}


// A story longer than the context (the board's chat program, fw/llmchat.c, and llm_ref's story
// mode): the same as llm_generate while everything fits; when the context is full, the last
// LLM_SLIDE characters (prompt or generated alike) are fed again from position 0 and writing
// goes on from there, so the text can run as long as asked. A prompt longer than the context
// slides the same way. emit(ch) returning non-zero stops the story (the board: a byte arrived
// on the UART). Returns the characters written.
#define LLM_SLIDE (LLM_CTX / 2)
static int llm_story(const llm_backend *b, llm_state *s, const char *prompt, int n, int greedy,
                     uint32_t seed, int (*emit)(char)) {
    char win[LLM_CTX + 1];                  // the characters behind positions 0..pos (the last: tok's)
    int pos = 0, done = 0;
    s->rng = seed ? seed : 1;
    win[0] = prompt[0] ? prompt[0] : '\n';
    int tok = llm_index(win[0]);
    for (const char *p = prompt[0] ? prompt + 1 : prompt; ; ) {
        int more = *p != 0;                 // a prompt character still to feed, else generate
        if (!more && done >= n) break;
        if (pos == LLM_CTX) {               // full: slide the window
            for (int j = 0; j < LLM_SLIDE; j++) win[j] = win[LLM_CTX + 1 - LLM_SLIDE + j];
            for (pos = 0; pos < LLM_SLIDE - 1; pos++) llm_forward(b, s, llm_index(win[pos]), pos);
            tok = llm_index(win[pos]);
        }
        llm_forward(b, s, tok, pos++);
        if (more) {
            tok = llm_index(*p);
            win[pos] = *p++;
        } else {
            tok = llm_sample(s, greedy);
            win[pos] = LLM_CHARS[tok];
            done++;
            if (emit(LLM_CHARS[tok])) break;
        }
    }
    return done;
}

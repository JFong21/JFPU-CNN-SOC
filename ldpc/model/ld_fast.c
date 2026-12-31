/* Fast versions of the decoders for the error-rate curves (ldpc/model/ber.py loads this with
 * ctypes; it is compiled on first use). Same algorithms as ld_model.py:
 *   dec_fixed  the hardware's layered offset min-sum, integer for integer (test_model.py checks
 *              it against ld_model.decode on thousands of codewords)
 *   dec_bp     floating-point layered belief propagation (sum-product, the exact check rule),
 *              stopping when H x = 0: the "ideal" decoder the hardware is compared with
 *   dec_nms    floating-point layered normalized min-sum (scale alpha), same stop
 *   dec_flood  floating-point *flooding* belief propagation (every check from the last
 *              iteration's totals, then every total), inputs to the check rule clipped to +-20,
 *              same stop: the decoder of the published curve ber.py compares with
 * The code is given as tables: for layer l, d[l] blocks with columns col[] and shifts sh[]
 * (flattened). Z = 81, N = 1944. Bit order: j * Z + z. */
#include <math.h>
#include <stdint.h>
#include <string.h>

#define Z 81
#define NBC 24
#define N (NBC * Z)
#define DMAX 24
#define MBMAX 12

static int sat(int v, int b) {
    int m = (1 << (b - 1)) - 1;
    return v > m ? m : v < -m ? -m : v;
}

/* q: N channel values; params: SH AB QB RM OFF. Returns iterations; *conv = stop rule fired. */
int dec_fixed(const int8_t *q, int mb, const int *d, const int *col, const int *sh, int maxit,
              int SH, int AB, int QB, int RM, int OFF, uint8_t *bits, int *conv) {
    static int app[N];
    static int m1[MBMAX][Z], m2[MBMAX][Z], ix[MBMAX][Z];
    static uint8_t sg[MBMAX][DMAX][Z];
    int qv[DMAX][Z];
    int it, l, k, z;
    for (int i = 0; i < N; i++) app[i] = q[i] * (1 << SH);
    memset(m1, 0, sizeof m1); memset(m2, 0, sizeof m2); memset(ix, 0, sizeof ix); memset(sg, 0, sizeof sg);
    *conv = 0;
    for (it = 0; it < maxit; it++) {
        int changed = 0, odd = 0, off = 0;
        for (l = 0; l < mb; l++) {
            int dl = d[l];
            for (z = 0; z < Z; z++) {
                int a1 = RM + 1, a2 = RM + 1, ai = 0;
                int prod = 0, par = 0;
                for (k = 0; k < dl; k++) {
                    int v = col[off + k] * Z + (z + sh[off + k]) % Z;
                    int ro = 0;
                    if (it > 0) {
                        int mag = (k == ix[l][z]) ? m2[l][z] : m1[l][z];
                        ro = sg[l][k][z] ? -mag : mag;
                    }
                    int qq = sat(app[v] - ro, QB);
                    int mg = qq < 0 ? -qq : qq;
                    if (mg > RM) mg = RM;
                    qv[k][z] = qq;
                    if (mg < a1) { a2 = a1; a1 = mg; ai = k; }
                    else if (mg < a2) a2 = mg;
                    prod ^= qq < 0;
                }
                if (a2 > RM) a2 = RM;
                a1 = a1 > OFF ? a1 - OFF : 0;
                a2 = a2 > OFF ? a2 - OFF : 0;
                m1[l][z] = a1; m2[l][z] = a2; ix[l][z] = ai;
                for (k = 0; k < dl; k++) {
                    int v = col[off + k] * Z + (z + sh[off + k]) % Z;
                    int s = (qv[k][z] < 0) ^ prod;
                    int mag = (k == ai) ? a2 : a1;
                    int an = sat(qv[k][z] + (s ? -mag : mag), AB);
                    sg[l][k][z] = s;
                    if ((an < 0) != (app[v] < 0)) changed = 1;
                    par ^= an < 0;
                    app[v] = an;
                }
                if (par) odd = 1;
            }
            off += dl;
        }
        if (!changed && !odd) { *conv = 1; it++; break; }
    }
    for (int i = 0; i < N; i++) bits[i] = app[i] < 0;
    return it;
}

static int syndrome_ok(const double *app, int mb, const int *d, const int *col, const int *sh) {
    int off = 0;
    for (int l = 0; l < mb; l++) {
        for (int z = 0; z < Z; z++) {
            int p = 0;
            for (int k = 0; k < d[l]; k++) p ^= app[col[off + k] * Z + (z + sh[off + k]) % Z] < 0;
            if (p) return 0;
        }
        off += d[l];
    }
    return 1;
}

/* kind 0: sum-product; 1: normalized min-sum with alpha */
static int dec_float(const double *llr, int mb, const int *d, const int *col, const int *sh, int maxit,
                     int kind, double alpha, uint8_t *bits, int *conv) {
    static double app[N];
    static double R[MBMAX][DMAX][Z];
    double qv[DMAX], t[DMAX];
    int it;
    memcpy(app, llr, sizeof app);
    memset(R, 0, sizeof R);
    *conv = 0;
    for (it = 0; it < maxit; it++) {
        int off = 0;
        for (int l = 0; l < mb; l++) {
            int dl = d[l];
            for (int z = 0; z < Z; z++) {
                int vi[DMAX];
                for (int k = 0; k < dl; k++) {
                    vi[k] = col[off + k] * Z + (z + sh[off + k]) % Z;
                    qv[k] = app[vi[k]] - R[l][k][z];
                }
                if (kind == 0) {
                    /* exact rule through tanh, with prefix/suffix products (no divisions by ~0) */
                    double pre[DMAX + 1], suf[DMAX + 1];
                    for (int k = 0; k < dl; k++) {
                        double x = qv[k];
                        if (x > 40) x = 40;
                        if (x < -40) x = -40;
                        t[k] = tanh(x / 2);
                    }
                    pre[0] = 1;
                    for (int k = 0; k < dl; k++) pre[k + 1] = pre[k] * t[k];
                    suf[dl] = 1;
                    for (int k = dl - 1; k >= 0; k--) suf[k] = suf[k + 1] * t[k];
                    for (int k = 0; k < dl; k++) {
                        double e = pre[k] * suf[k + 1];
                        if (e > 0.999999999999) e = 0.999999999999;
                        if (e < -0.999999999999) e = -0.999999999999;
                        R[l][k][z] = 2 * atanh(e);
                    }
                } else {
                    double a1 = 1e300, a2 = 1e300;
                    int ai = 0, prod = 0;
                    for (int k = 0; k < dl; k++) {
                        double mg = fabs(qv[k]);
                        if (mg < a1) { a2 = a1; a1 = mg; ai = k; }
                        else if (mg < a2) a2 = mg;
                        prod ^= qv[k] < 0;
                    }
                    for (int k = 0; k < dl; k++) {
                        double mg = alpha * (k == ai ? a2 : a1);
                        R[l][k][z] = ((qv[k] < 0) ^ prod) ? -mg : mg;
                    }
                }
                for (int k = 0; k < dl; k++) app[vi[k]] = qv[k] + R[l][k][z];
            }
            off += dl;
        }
        if (syndrome_ok(app, mb, d, col, sh)) { *conv = 1; it++; break; }
    }
    for (int i = 0; i < N; i++) bits[i] = app[i] < 0;
    return it;
}

int dec_bp(const double *llr, int mb, const int *d, const int *col, const int *sh, int maxit,
           uint8_t *bits, int *conv) {
    return dec_float(llr, mb, d, col, sh, maxit, 0, 1.0, bits, conv);
}

int dec_nms(const double *llr, int mb, const int *d, const int *col, const int *sh, int maxit, double alpha,
            uint8_t *bits, int *conv) {
    return dec_float(llr, mb, d, col, sh, maxit, 1, alpha, bits, conv);
}

int dec_flood(const double *llr, int mb, const int *d, const int *col, const int *sh, int maxit,
              uint8_t *bits, int *conv) {
    static double app[N], nxt[N];
    static double R[MBMAX][DMAX][Z];
    int it;
    memcpy(app, llr, sizeof app);
    memset(R, 0, sizeof R);
    *conv = 0;
    for (it = 0; it < maxit; it++) {
        memcpy(nxt, llr, sizeof nxt);
        int off = 0;
        for (int l = 0; l < mb; l++) {
            int dl = d[l];
            for (int z = 0; z < Z; z++) {
                int vi[DMAX];
                double t[DMAX], pre[DMAX + 1], suf[DMAX + 1];
                for (int k = 0; k < dl; k++) {
                    vi[k] = col[off + k] * Z + (z + sh[off + k]) % Z;
                    double x = app[vi[k]] - R[l][k][z];
                    if (x > 20) x = 20;
                    if (x < -20) x = -20;
                    t[k] = tanh(x / 2);
                }
                pre[0] = 1;
                for (int k = 0; k < dl; k++) pre[k + 1] = pre[k] * t[k];
                suf[dl] = 1;
                for (int k = dl - 1; k >= 0; k--) suf[k] = suf[k + 1] * t[k];
                for (int k = 0; k < dl; k++) {
                    double e = pre[k] * suf[k + 1];
                    if (e > 0.999999999999) e = 0.999999999999;
                    if (e < -0.999999999999) e = -0.999999999999;
                    R[l][k][z] = 2 * atanh(e);
                    nxt[vi[k]] += R[l][k][z];
                }
            }
            off += dl;
        }
        memcpy(app, nxt, sizeof app);
        if (syndrome_ok(app, mb, d, col, sh)) { *conv = 1; it++; break; }
    }
    for (int i = 0; i < N; i++) bits[i] = app[i] < 0;
    return it;
}

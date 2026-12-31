/* The DNA engine's scan in C, cell for cell as dna/model/dn_model.py (the specification) and the
 * RTL do it, for references too long for Python. Built by dn_model.py (gcc -O2 -shared).
 *
 *   dn_scan:   the search pass over ref[rs..re-1] -> s1 s2 i1 j1 (the column tracker)
 *   dn_window: the window pass over ref[j0..j1]: every cell's direction bits (dir[j*m + i]) and
 *              the last column's best (score, i)
 * Bases are codes 0..3 (A C G T); a query code 4 is N. Scores are unsigned: E and F floor at 0
 * (dn_model.py explains why that changes nothing).
 */
#include <stdint.h>
#include <string.h>

#define MAXM 256

static inline int sub0(int a, int b) { return a > b ? a - b : 0; }

/* one column: H/E/F of the previous column in h, e; returns column max and its first row */
static inline void column(int m, const uint8_t *q, int r, int ma, int mi, int mn, int goe, int ge,
                          int *h, int *e, int *best, int *bi, uint8_t *dir)
{
    int hup = 0, fup = 0, hdiag = 0;           /* row -1: H = F = 0 */
    *best = 0; *bi = 0;
    for (int i = 0; i < m; i++) {
        int hleft = h[i];
        int d = q[i] == 4 ? sub0(hdiag, mn) : (q[i] == r ? hdiag + ma : sub0(hdiag, mi));
        int eo = sub0(hleft, goe), ex = sub0(e[i], ge);
        int en = ex > eo ? ex : eo, eb = ex > eo;
        int fo = sub0(hup, goe), fx = sub0(fup, ge);
        int fn = fx > fo ? fx : fo, fb = fx > fo;
        int hn = d;
        if (en > hn) hn = en;
        if (fn > hn) hn = fn;
        int hd = hn == 0 ? 0 : (hn == d ? 1 : (hn == en ? 2 : 3));
        if (dir) dir[i] = (uint8_t)(hd | (eb << 2) | (fb << 3));
        if (hn > *best) { *best = hn; *bi = i; }
        hdiag = hleft;
        h[i] = hn; e[i] = en;
        hup = hn; fup = fn;
    }
}

/* out: s1 s2 i1 j1 */
void dn_scan(const uint8_t *ref, int rs, int re, const uint8_t *q, int m, int ma, int mi, int go, int ge,
             int mn, int *out)
{
    int h[MAXM], e[MAXM];
    memset(h, 0, sizeof h); memset(e, 0, sizeof e);
    int s1 = 0, s2 = 0, i1 = 0, j1 = 0;
    for (int j = rs; j < re; j++) {
        int b, bi;
        column(m, q, ref[j], ma, mi, mn, go + ge, ge, h, e, &b, &bi, 0);
        int far = j > j1 + m;
        if (b > s1) {
            if (far) s2 = s1;
            s1 = b; i1 = bi; j1 = j;
        } else if (far && b > s2) s2 = b;
    }
    out[0] = s1; out[1] = s2; out[2] = i1; out[3] = j1;
}

/* dir: (j1 - j0 + 1) * m bytes; out: last column's best, its row */
void dn_window(const uint8_t *ref, int j0, int j1, const uint8_t *q, int m, int ma, int mi, int go, int ge,
               int mn, uint8_t *dir, int *out)
{
    int h[MAXM], e[MAXM], b = 0, bi = 0;
    memset(h, 0, sizeof h); memset(e, 0, sizeof e);
    for (int j = j0; j <= j1; j++)
        column(m, q, ref[j], ma, mi, mn, go + ge, ge, h, e, &b, &bi, dir + (size_t)(j - j0) * m);
    out[0] = b; out[1] = bi;
}

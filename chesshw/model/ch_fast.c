/* ch_fast.c: the chess computer's reference model (ch_model.py) in C, for speed.
 *
 * It must decide exactly what ch_model.py decides: same move order, evaluation, search,
 * node counts. dv/test_model.py checks the two against each other on random positions; the
 * RTL tests then use this one because it is ~1000x faster.
 *
 *   ch_fast perft  "<fen>" <depth>
 *   ch_fast search "<fen>" <max depth> <node limit>       prints info lines, then the result
 *   ch_fast eval   "<fen>"
 *   ch_fast serve      one request per stdin line, one answer line each (see main)
 *
 * Build: cc -O2 -o ch_fast ch_fast.c
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
#include "ch_tables.h"

typedef uint64_t u64;
enum { EMPTY, P, N, B, R, Q, K };
#define BLACK 8

typedef struct { uint8_t b[64]; int stm, castle, ep, hm; } Pos;   /* hm: halfmove clock, max 127 */
#define HM_MAX 127
typedef struct { int f, t, pr; } Move;           /* f < 0: none */

static u64 KN_ATT[64], KG_ATT[64], PW_ATT[64], PB_ATT[64];
static signed char RAY[64][8][8];                 /* RAY[s][d][i], -1 ends */
static u64 FILE_M[8], SPAN_W[64], SPAN_B[64];
static const int DF[8] = {1, 0, -1, 0, 1, -1, -1, 1}, DR[8] = {0, 1, 0, -1, 1, 1, -1, -1};

static int stepsq(int s, int df, int dr) {
    int f = (s & 7) + df, r = (s >> 3) + dr;
    return (f >= 0 && f < 8 && r >= 0 && r < 8) ? r * 8 + f : -1;
}

static void init(void) {
    static const int kn[8][2] = {{1,2},{2,1},{2,-1},{1,-2},{-1,-2},{-2,-1},{-2,1},{-1,2}};
    static const int kg[8][2] = {{1,0},{1,1},{0,1},{-1,1},{-1,0},{-1,-1},{0,-1},{1,-1}};
    for (int s = 0; s < 64; s++) {
        for (int i = 0; i < 8; i++) {
            int u = stepsq(s, kn[i][0], kn[i][1]); if (u >= 0) KN_ATT[s] |= 1ULL << u;
            u = stepsq(s, kg[i][0], kg[i][1]);     if (u >= 0) KG_ATT[s] |= 1ULL << u;
        }
        int u;
        if ((u = stepsq(s, -1, 1)) >= 0) PW_ATT[s] |= 1ULL << u;
        if ((u = stepsq(s, 1, 1)) >= 0)  PW_ATT[s] |= 1ULL << u;
        if ((u = stepsq(s, -1, -1)) >= 0) PB_ATT[s] |= 1ULL << u;
        if ((u = stepsq(s, 1, -1)) >= 0)  PB_ATT[s] |= 1ULL << u;
        for (int d = 0; d < 8; d++) {
            int n = 0; u = stepsq(s, DF[d], DR[d]);
            while (u >= 0) { RAY[s][d][n++] = u; u = stepsq(u, DF[d], DR[d]); }
            while (n < 8) RAY[s][d][n++] = -1;
        }
    }
    for (int f = 0; f < 8; f++) for (int r = 0; r < 8; r++) FILE_M[f] |= 1ULL << (r * 8 + f);
    for (int s = 0; s < 64; s++) {
        int f = s & 7, r = s >> 3;
        for (int ff = f - 1; ff <= f + 1; ff++) {
            if (ff < 0 || ff > 7) continue;
            for (int rr = 0; rr < 8; rr++) {
                if (rr > r) SPAN_W[s] |= 1ULL << (rr * 8 + ff);
                if (rr < r) SPAN_B[s] |= 1ULL << (rr * 8 + ff);
            }
        }
    }
}

static int popc(u64 x) { return __builtin_popcountll(x); }

/* ---- FEN ---- */
static int from_fen(const char *fen, Pos *p) {
    memset(p, 0, sizeof *p); p->ep = -1;
    int r = 7, c = 0; const char *s = fen;
    for (; *s && *s != ' '; s++) {
        if (*s == '/') { r--; c = 0; }
        else if (*s >= '1' && *s <= '8') c += *s - '0';
        else {
            const char *pc = strchr("PNBRQK", *s >= 'a' ? *s - 32 : *s);
            if (!pc || r < 0 || c > 7) return -1;
            p->b[r * 8 + c] = (uint8_t)((pc - "PNBRQK" + 1) | (*s >= 'a' ? BLACK : 0)); c++;
        }
    }
    while (*s == ' ') s++;
    p->stm = (*s == 'b'); if (*s) s++;
    while (*s == ' ') s++;
    for (; *s && *s != ' '; s++)
        p->castle |= *s == 'K' ? 1 : *s == 'Q' ? 2 : *s == 'k' ? 4 : *s == 'q' ? 8 : 0;
    while (*s == ' ') s++;
    if (*s >= 'a' && *s <= 'h' && s[1] >= '1' && s[1] <= '8') p->ep = (s[0] - 'a') + 8 * (s[1] - '1');
    while (*s && *s != ' ') s++;
    while (*s == ' ') s++;
    if (*s >= '0' && *s <= '9') { p->hm = atoi(s); if (p->hm > HM_MAX) p->hm = HM_MAX; }
    return 0;
}

/* ---- attacks ---- */
static u64 piece_att(const Pos *p, int s) {
    int v = p->b[s], t = v & 7;
    if (t == EMPTY) return 0;
    if (t == P) return (v & BLACK) ? PB_ATT[s] : PW_ATT[s];
    if (t == N) return KN_ATT[s];
    if (t == K) return KG_ATT[s];
    int d0 = t == B ? 4 : 0, d1 = t == R ? 4 : 8;
    u64 m = 0;
    for (int d = d0; d < d1; d++)
        for (int i = 0; i < 8 && RAY[s][d][i] >= 0; i++) {
            int u = RAY[s][d][i]; m |= 1ULL << u;
            if (p->b[u]) break;
        }
    return m;
}

typedef struct { u64 att[64]; u64 by[2]; u64 occ[2]; int ksq[2]; } Att;

static void attacks(const Pos *p, Att *a) {
    a->by[0] = a->by[1] = a->occ[0] = a->occ[1] = 0; a->ksq[0] = a->ksq[1] = -1;
    for (int s = 0; s < 64; s++) {
        int v = p->b[s];
        a->att[s] = piece_att(p, s);
        if (!v) continue;
        int c = v >> 3;
        a->by[c] |= a->att[s]; a->occ[c] |= 1ULL << s;
        if ((v & 7) == K && a->ksq[c] < 0) a->ksq[c] = s;
    }
}

static int in_check_a(const Att *a, int side) {
    return a->ksq[side] >= 0 && ((a->by[side ^ 1] >> a->ksq[side]) & 1);
}

/* ---- moves ---- */
static int victim_rank(const Pos *p, int t) {
    static const int vr[8] = {5, 4, 3, 2, 1, 0, 0, 5};
    int v = p->b[t];
    if (v) return vr[v & 7];
    return t == p->ep ? 4 : 5;
}
static int is_promo(const Pos *p, int f, int t) { return (p->b[f] & 7) == P && ((t >> 3) == 0 || (t >> 3) == 7); }
static int okey(const Pos *p, Move m) {
    return (victim_rank(p, m.t) << 17) | (m.t << 11) | (((p->b[m.f] & 7) - 1) << 8) | (m.f << 2) | m.pr;
}

typedef struct { Move m[256]; int key[256]; int n; } MList;

static void gen(const Pos *p, const Att *a, MList *L) {
    int s = p->stm;
    u64 own = a->occ[s], enemy = a->occ[s ^ 1], occ = own | enemy;
    u64 epm = p->ep >= 0 ? 1ULL << p->ep : 0;
    u64 mv[64];
    for (int f = 0; f < 64; f++) {
        mv[f] = 0;
        if (!((own >> f) & 1)) continue;
        if ((p->b[f] & 7) != P) { mv[f] = a->att[f] & ~own; continue; }
        u64 m = a->att[f] & (enemy | epm);
        int fwd = s == 0 ? 8 : -8, one = f + fwd;
        if (one >= 0 && one < 64 && !((occ >> one) & 1)) {
            m |= 1ULL << one;
            int two = one + fwd;
            if ((f >> 3) == (s == 0 ? 1 : 6) && !((occ >> two) & 1)) m |= 1ULL << two;
        }
        mv[f] = m;
    }
    u64 them = a->by[s ^ 1];
    int base = s ? 56 : 0, kk = K | (s << 3), rr = R | (s << 3);
    if (p->b[base + 4] == kk) {
        if ((p->castle & (s ? 4 : 1)) && p->b[base + 7] == rr && !((occ >> (base + 5)) & 3) && !((them >> (base + 4)) & 7))
            mv[base + 4] |= 1ULL << (base + 6);
        if ((p->castle & (s ? 8 : 2)) && p->b[base] == rr && !((occ >> (base + 1)) & 7) && !((them >> (base + 2)) & 7))
            mv[base + 4] |= 1ULL << (base + 2);
    }
    L->n = 0;
    for (int f = 0; f < 64; f++) {
        u64 m = mv[f];
        while (m) {
            int t = __builtin_ctzll(m); m &= m - 1;
            int np = is_promo(p, f, t) ? 4 : 1;
            for (int pr = 0; pr < np; pr++) {
                Move mm = {f, t, pr};
                L->m[L->n] = mm; L->key[L->n] = okey(p, mm); L->n++;
            }
        }
    }
    for (int i = 1; i < L->n; i++) {                       /* insertion sort by key */
        Move m = L->m[i]; int k = L->key[i], j = i - 1;
        while (j >= 0 && L->key[j] > k) { L->m[j + 1] = L->m[j]; L->key[j + 1] = L->key[j]; j--; }
        L->m[j + 1] = m; L->key[j + 1] = k;
    }
}

static void make(const Pos *p, Move m, Pos *q) {
    static const int PROMO[4] = {Q, N, R, B};
    int f = m.f, t = m.t, s = p->stm, v = p->b[f], typ = v & 7;
    *q = *p;
    q->b[f] = 0;
    q->b[t] = is_promo(p, f, t) ? (uint8_t)(PROMO[m.pr] | (s << 3)) : (uint8_t)v;
    if (typ == P && t == p->ep && p->b[t] == 0) q->b[s == 0 ? t - 8 : t + 8] = 0;
    if (typ == K && abs(t - f) == 2) {
        if (t > f) { q->b[f + 3] = 0; q->b[f + 1] = (uint8_t)(R | (s << 3)); }
        else       { q->b[f - 4] = 0; q->b[f - 1] = (uint8_t)(R | (s << 3)); }
    }
    static const int CS[6] = {4, 7, 0, 60, 63, 56}, CB[6] = {3, 1, 2, 12, 4, 8};
    for (int i = 0; i < 6; i++) if (f == CS[i] || t == CS[i]) q->castle &= ~CB[i];
    q->ep = (typ == P && abs(t - f) == 16) ? (f + t) / 2 : -1;
    q->stm = s ^ 1;
    q->hm = (typ == P || p->b[t] != 0) ? 0 : (p->hm < HM_MAX ? p->hm + 1 : HM_MAX);
}

/* see ch_model.dead_position */
static int dead_position(const Pos *p) {
    int n = 0, light = 0, dark = 0;
    for (int s = 0; s < 64; s++) {
        int t = p->b[s] & 7;
        if (t == P || t == R || t == Q) return 0;
        if (t == N) n++;
        else if (t == B) { if (((s >> 3) + s) & 1) light++; else dark++; }
    }
    return n + light + dark <= 1 || (n == 0 && (light == 0 || dark == 0));
}

static int same_pos(const Pos *a, const Pos *b) {
    return !memcmp(a->b, b->b, 64) && a->stm == b->stm && a->castle == b->castle && a->ep == b->ep;
}

static u64 perft(const Pos *p, int d) {
    if (d == 0) return 1;
    Att a; MList L; attacks(p, &a); gen(p, &a, &L);
    u64 n = 0;
    for (int i = 0; i < L.n; i++) {
        Pos q; Att qa; make(p, L.m[i], &q); attacks(&q, &qa);
        if (in_check_a(&qa, p->stm)) continue;
        n += d == 1 ? 1 : perft(&q, d - 1);
    }
    return n;
}

/* ---- evaluation ---- */
static int eval_white(const Pos *p, const Att *a) {
    int e = 0, cnt[16] = {0};
    for (int s = 0; s < 64; s++) { cnt[p->b[s]]++; e += BASE[p->b[s]][s]; }
    int ph = 0;
    for (int t = N; t <= Q; t++) ph += PH_W[t] * (cnt[t] + cnt[t | BLACK]);
    if (ph > 32) ph = 32;
    int wk = a->ksq[0], bk = a->ksq[1];
    int mg = (wk >= 0 ? KMG[wk] : 0) - (bk >= 0 ? KMG[bk ^ 56] : 0);
    int eg = (wk >= 0 ? KEG[wk] : 0) - (bk >= 0 ? KEG[bk ^ 56] : 0);
    e += (mg * ph + eg * (32 - ph)) >> 5;                 /* arithmetic shift = floor */
    e += CH_MOB * (popc(a->by[0] & ~a->occ[0]) - popc(a->by[1] & ~a->occ[1]));
    e += (cnt[B] >= 2 ? CH_BPAIR : 0) - (cnt[B | BLACK] >= 2 ? CH_BPAIR : 0);
    u64 pw = 0, pb = 0;
    for (int s = 0; s < 64; s++) { if (p->b[s] == P) pw |= 1ULL << s; if (p->b[s] == (P | BLACK)) pb |= 1ULL << s; }
    for (int f = 0; f < 8; f++) {
        int nw = popc(pw & FILE_M[f]), nb = popc(pb & FILE_M[f]);
        u64 nbr = (f > 0 ? FILE_M[f - 1] : 0) | (f < 7 ? FILE_M[f + 1] : 0);
        e -= CH_DBL * ((nw > 1 ? nw - 1 : 0) - (nb > 1 ? nb - 1 : 0));
        if (!(pw & nbr)) e -= CH_ISO * nw;
        if (!(pb & nbr)) e += CH_ISO * nb;
    }
    for (int s = 0; s < 64; s++) {
        if (((pw >> s) & 1) && !(pb & SPAN_W[s])) e += PASSED[s >> 3];
        if (((pb >> s) & 1) && !(pw & SPAN_B[s])) e -= PASSED[7 - (s >> 3)];
    }
    return e;
}
static int evaluate(const Pos *p, const Att *a) { int e = eval_white(p, a); return p->stm ? -e : e; }

/* ---- search (see ch_model.py Search for the rules) ---- */
typedef struct {
    u64 nodes, node_limit; int armed, max_depth;
    Move killers[CH_MAXPLY][2];
    Move it_best; int it_score, it_have;
    Pos path[CH_MAXPLY];                 /* the position at each ply of the current line */
    const Pos *hist; int nhist;          /* game positions before the root, oldest first */
    jmp_buf abort;
} Srch;

/* see ch_model.Search.is_draw */
static int is_draw(Srch *S, const Pos *p, int ply) {
    if (p->hm >= 100) { Att a; attacks(p, &a); if (!in_check_a(&a, p->stm)) return 1; }
    if (dead_position(p)) return 1;
    for (int d = 4; d <= p->hm; d += 2) {
        const Pos *q;
        if (d <= ply) q = &S->path[ply - d];
        else if (d - ply <= S->nhist) q = &S->hist[S->nhist - (d - ply)];
        else break;
        if (same_pos(q, p)) return 1;
    }
    return 0;
}

static int meq(Move a, Move b) { return a.f == b.f && a.t == b.t && a.pr == b.pr; }
static const Move NOMOVE = {-1, 0, 0};

static void count(Srch *S) {
    if (S->armed && S->node_limit && S->nodes >= S->node_limit) longjmp(S->abort, 1);
    S->nodes++;
}

static int qsearch(Srch *S, const Pos *p, int alpha, int beta, int ply) {
    S->path[ply] = *p;
    if (is_draw(S, p, ply)) return 0;
    Att a; attacks(p, &a);
    int stand = evaluate(p, &a);
    if (ply >= CH_MAXPLY - 1 || stand >= beta) return stand;
    if (stand > alpha) alpha = stand;
    int best = stand;
    MList L; gen(p, &a, &L);
    for (int i = 0; i < L.n; i++) {
        if ((L.key[i] >> 17) == 5) break;
        Pos q; Att qa; make(p, L.m[i], &q); attacks(&q, &qa);
        if (in_check_a(&qa, p->stm)) continue;
        count(S);
        int s = -qsearch(S, &q, -beta, -alpha, ply + 1);
        if (s > best) { best = s; if (s > alpha) { alpha = s; if (alpha >= beta) break; } }
    }
    return best;
}

static int negamax(Srch *S, const Pos *p, int depth, int alpha, int beta, int ply, Move pv, Move *bmo) {
    *bmo = NOMOVE;
    S->path[ply] = *p;
    if (ply > 0 && is_draw(S, p, ply)) return 0;
    Att a; attacks(p, &a);
    if (ply >= CH_MAXPLY - 1) return evaluate(p, &a);
    int chk = in_check_a(&a, p->stm);
    if (chk && ply > 0) depth++;
    int fifty = ply > 0 && p->hm >= 100;   /* in check here: see is_draw */
    if (depth <= 0) return qsearch(S, p, alpha, beta, ply);
    MList L; gen(p, &a, &L);
    /* build the order: pv, captures, killers, quiets */
    Move ord[260]; int quiet[260], no = 0;
    Move tried[3]; int nt = 0;
    int pv_in = 0;
    if (pv.f >= 0) for (int i = 0; i < L.n; i++) if (meq(L.m[i], pv)) pv_in = 1;
    if (pv_in) { ord[no] = pv; quiet[no++] = victim_rank(p, pv.t) == 5; tried[nt++] = pv; }
    for (int i = 0; i < L.n; i++)
        if ((L.key[i] >> 17) < 5 && !(pv_in && meq(L.m[i], pv))) { ord[no] = L.m[i]; quiet[no++] = 0; }
    for (int k = 0; k < 2; k++) {
        Move km = S->killers[ply][k];
        if (km.f < 0) continue;
        int in = 0;
        for (int i = 0; i < L.n; i++) if ((L.key[i] >> 17) == 5 && meq(L.m[i], km)) in = 1;
        int dup = 0;
        for (int j = 0; j < nt; j++) if (meq(tried[j], km)) dup = 1;
        if (in && !dup) { ord[no] = km; quiet[no++] = 1; tried[nt++] = km; }
    }
    for (int i = 0; i < L.n; i++) {
        if ((L.key[i] >> 17) != 5) continue;
        int dup = 0;
        for (int j = 0; j < nt; j++) if (meq(tried[j], L.m[i])) dup = 1;
        if (!dup) { ord[no] = L.m[i]; quiet[no++] = 1; }
    }
    int best = -CH_INF, legal = 0; Move bm = NOMOVE;
    for (int i = 0; i < no; i++) {
        Pos q; Att qa; make(p, ord[i], &q); attacks(&q, &qa);
        if (in_check_a(&qa, p->stm)) continue;
        count(S);
        legal = 1;
        Move dummy;
        int s = -negamax(S, &q, depth - 1, -beta, -alpha, ply + 1, NOMOVE, &dummy);
        if (s > best) {
            best = s; bm = ord[i];
            if (ply == 0) { S->it_best = bm; S->it_score = best; S->it_have = 1; }
            if (s > alpha) {
                alpha = s;
                if (alpha >= beta) {
                    if (quiet[i] && !meq(S->killers[ply][0], ord[i])) {
                        S->killers[ply][1] = S->killers[ply][0]; S->killers[ply][0] = ord[i];
                    }
                    break;
                }
            }
        }
    }
    if (!legal) return chk ? -(CH_MATE - ply) : 0;
    if (fifty) { *bmo = bm; return 0; }
    *bmo = bm;
    return best;
}

typedef struct { Move move; int score, depth; u64 nodes; } Result;

static void mstr(const Pos *p, Move m, char *o) {
    if (m.f < 0) { strcpy(o, "0000"); return; }
    sprintf(o, "%c%c%c%c", 'a' + (m.f & 7), '1' + (m.f >> 3), 'a' + (m.t & 7), '1' + (m.t >> 3));
    if (is_promo(p, m.f, m.t)) { o[4] = "qnrb"[m.pr]; o[5] = 0; }
}

static Result search(const Pos *root, int max_depth, u64 node_limit, int verbose, const Pos *hist, int nhist) {
    static Srch S;                       /* static: jmp_buf and killers */
    memset(&S, 0, sizeof S);
    S.hist = hist; S.nhist = nhist;
    for (int i = 0; i < CH_MAXPLY; i++) S.killers[i][0] = S.killers[i][1] = NOMOVE;
    S.node_limit = node_limit;
    if (max_depth > CH_MAXDEPTH) max_depth = CH_MAXDEPTH;
    Result r = {NOMOVE, 0, 0, 0};
    for (int d = 1; d <= max_depth; d++) {
        S.armed = d > 1; S.it_have = 0;
        Move m; int s;
        if (setjmp(S.abort)) {
            if (S.it_have) { r.move = S.it_best; r.score = S.it_score; }
            break;
        }
        s = negamax(&S, root, d, -CH_INF, CH_INF, 0, r.move, &m);
        r.move = m; r.score = s; r.depth = d;
        if (verbose) { char b[8]; mstr(root, m, b); printf("info %d %d %llu %s\n", d, s, (unsigned long long)S.nodes, b); }
        if (m.f < 0 || abs(s) >= CH_MATE - CH_MAXPLY) break;
    }
    r.nodes = S.nodes;
    return r;
}

int main(int argc, char **argv) {
    init();
    Pos p;
    if (argc >= 4 && !strcmp(argv[1], "perft")) {
        if (from_fen(argv[2], &p)) return 2;
        printf("%llu\n", (unsigned long long)perft(&p, atoi(argv[3])));
        return 0;
    }
    if (argc >= 3 && !strcmp(argv[1], "eval")) {
        if (from_fen(argv[2], &p)) return 2;
        Att a; attacks(&p, &a);
        printf("%d\n", evaluate(&p, &a));
        return 0;
    }
    if (argc >= 5 && !strcmp(argv[1], "search")) {
        if (from_fen(argv[2], &p)) return 2;
        Result r = search(&p, atoi(argv[3]), strtoull(argv[4], 0, 10), 1, 0, 0);
        char b[8]; mstr(&p, r.move, b);
        printf("best %s %d %d %llu\n", b, r.score, r.depth, (unsigned long long)r.nodes);
        return 0;
    }
    if (argc >= 2 && !strcmp(argv[1], "serve")) {
        /* lines: "search|<fen>|<depth>|<nodes>[|<fen>;<fen>;...]" -> "best <move> <score> <depth> <nodes>"
                  (the optional last field: the game positions before <fen>, oldest first)
                  "perft|<fen>|<depth>"         -> "<count>"
                  "eval|<fen>"                  -> "<score>"
                  "moves|<fen>"                 -> pseudo-legal moves in order, then legal flags */
        static char line[1 << 16];
        static Pos hist[256];
        while (fgets(line, sizeof line, stdin)) {
            char *f[5] = {0}; int n = 0; char *s = strtok(line, "|\n");
            while (s && n < 5) { f[n++] = s; s = strtok(0, "|\n"); }
            if (n < 2 || from_fen(f[1], &p)) { printf("error\n"); fflush(stdout); continue; }
            if (!strcmp(f[0], "search") && (n == 4 || n == 5)) {
                int nh = 0;
                if (n == 5) {
                    char *save = 0;
                    for (char *h = strtok_r(f[4], ";", &save); h && nh < 256; h = strtok_r(0, ";", &save))
                        if (!from_fen(h, &hist[nh])) nh++;
                }
                Result r = search(&p, atoi(f[2]), strtoull(f[3], 0, 10), 0, hist, nh);
                char b[8]; mstr(&p, r.move, b);
                printf("best %s %d %d %llu\n", b, r.score, r.depth, (unsigned long long)r.nodes);
            } else if (!strcmp(f[0], "perft") && n == 3) {
                printf("%llu\n", (unsigned long long)perft(&p, atoi(f[2])));
            } else if (!strcmp(f[0], "eval")) {
                Att a; attacks(&p, &a); printf("%d\n", evaluate(&p, &a));
            } else if (!strcmp(f[0], "moves")) {
                Att a; MList L; attacks(&p, &a); gen(&p, &a, &L);
                for (int i = 0; i < L.n; i++) {
                    Pos q; Att qa; char b[8]; make(&p, L.m[i], &q); attacks(&q, &qa); mstr(&p, L.m[i], b);
                    printf("%s%s%s", i ? " " : "", b, in_check_a(&qa, p.stm) ? "x" : "");
                }
                printf("\n");
            } else printf("error\n");
            fflush(stdout);
        }
        return 0;
    }
    fprintf(stderr, "usage: ch_fast perft|search|eval|serve ...\n");
    return 2;
}

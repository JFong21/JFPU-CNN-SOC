// The many-core chip's demo (docs/learn/66). Every tile runs this program; tile 0 is the
// boss, the rest are workers that do what the packets they receive tell them.
//
//  1. Ping map: the boss pings every tile and prints the round trip in clock cycles, laid out
//     like the chip. The farther the tile, the more routers the packets cross.
//  2. Mandelbrot scaling: the boss hands out image rows one at a time to 1, 2, 4, 8 ... all
//     workers (whoever finishes a row gets the next one) and times each run against itself
//     drawing the whole image alone. Every run's image must come out the same.
//  3. Heat spreading (Jacobi relaxation) on a grid split into strips, one per worker: every step
//     each worker swaps its edge rows with its neighbours before it can go on, so this one
//     talks a lot more and scales less well than the Mandelbrot. Checked against the boss alone.
//  4. The Mandelbrot image itself.
// Prints "DONE" at the end (the simulation tests wait for it).
#include "mc.h"

enum { T_PING = 1, T_PONG, T_ROW, T_RES, T_HEAT, T_HALO, T_HDONE, T_HGET, T_HROW };

// ---- Mandelbrot, fixed point with 12 fraction bits ---------------------------------------
#define COLS  64
#define ROWS  32
#define MAXIT 96
#define FRAC  12
#define CX0   (-8192)                   // -2.0
#define DX    166                       // 2.6 / 64
#define CY0   (-4915)                   // -1.2
#define DY    307                       // 2.4 / 32

static int mandel_px(int cx, int cy) {
    int zx = 0, zy = 0, i;
    for (i = 0; i < MAXIT; i++) {
        int zx2 = (zx * zx) >> FRAC, zy2 = (zy * zy) >> FRAC;
        if (zx2 + zy2 > (4 << FRAC)) break;
        zy = ((zx * zy) >> (FRAC - 1)) + cy;
        zx = zx2 - zy2 + cx;
    }
    return i;
}
// one row: iteration counts (capped at 255) packed four to a word
static void mandel_row(int r, uint32_t *out) {
    int cy = CY0 + r * DY;
    for (int w = 0; w < COLS / 4; w++) {
        uint32_t v = 0;
        for (int k = 0; k < 4; k++)
            v |= (uint32_t)mandel_px(CX0 + (w * 4 + k) * DX, cy) << (8 * k);
        out[w] = v;
    }
}

// ---- heat: an HR x HC grid, edges held fixed, NSTEP Jacobi steps -------------------------
#define HC    16
#define HR    30                        // rows that change (the strips); + 2 fixed edge rows
#define NSTEP 40
#ifndef HEAT_GAP
#define HEAT_GAP 0                      // test build (demo_gap): wait between hand-outs, so neighbours
#endif                                  // start far apart and early halos really happen
typedef int32_t hrow_t[HC];

static void heat_init_row(int r, int32_t *row) {          // r = -1 .. HR: -1 and HR are edges
    for (int c = 0; c < HC; c++) {
        int32_t v = 0;
        if (r < 0) v = 1000 << 8;                          // hot top edge
        if (c == 0 || c == HC - 1) v = (r * 37 + c * 11) & 0xFF;
        if (r >= 0 && r < HR && c > 0 && c < HC - 1 && ((r ^ c) & 7) == 0) v = 4096;
        row[c] = v;
    }
}
static void heat_step(const int32_t *up, const int32_t *me, const int32_t *dn, int32_t *out) {
    out[0] = me[0]; out[HC - 1] = me[HC - 1];
    for (int c = 1; c < HC - 1; c++)
        out[c] = (up[c] + dn[c] + me[c - 1] + me[c + 1]) >> 2;
}

// a strip with a halo row on each side, twice (this step and the next). One worker holds the
// whole grid, and the boss uses it for its own run
static hrow_t hbuf[2][HR + 2];

// rows [r0, r0+n) of the grid; neighbours up/dn (tile numbers, 0 = none). Returns which half
// of hbuf holds the result
// A neighbour that got its T_HEAT first can send its first halo before ours arrives: the
// worker loop keeps such halos here (at most one per neighbour, since a neighbour can't get
// past step 0 without our first halo) and heat_strip takes them as step 0's
static uint32_t pend_src[2];
static int32_t  pend[2][HC];
static int      npend;

static int heat_strip(uint32_t r0, uint32_t n, uint32_t up, uint32_t dn) {
    static int32_t early[2][HC];        // a neighbour's halo for the step after this one
    int has_early[2] = { 0, 0 };
    uint32_t buf[HC];
    for (int k = 0; k < npend; k++) {
        int sd = pend_src[k] != up;
        for (int c = 0; c < HC; c++) early[sd][c] = pend[k][c];
        has_early[sd] = 1;
    }
    npend = 0;
    for (uint32_t i = 0; i < n + 2; i++) {
        heat_init_row((int)(r0 + i) - 1, hbuf[0][i]);
        heat_init_row((int)(r0 + i) - 1, hbuf[1][i]);
    }
    int cur = 0;
    for (int s = 0; s < NSTEP; s++) {
        hrow_t *a = hbuf[cur], *b = hbuf[cur ^ 1];
        // swap edge rows with the neighbours: send our first/last row, get their halo rows.
        // A neighbour can be one step ahead of us (it only needs our halo for the step we are
        // on), so a second halo from the same side is the next step's: keep it for then
        if (up) mc_send(up, T_HALO, (const uint32_t *)a[1], HC);
        if (dn) mc_send(dn, T_HALO, (const uint32_t *)a[n], HC);
        int got[2] = { !up, !dn };
        for (int sd = 0; sd < 2; sd++)
            if (has_early[sd]) {
                int32_t *dst = sd ? a[n + 1] : a[0];
                for (int c = 0; c < HC; c++) dst[c] = early[sd][c];
                has_early[sd] = 0; got[sd] = 1;
            }
        while (!got[0] || !got[1]) {
            uint32_t h = mc_recv(buf, HC);
            int sd = mc_src(h) != up;
            int32_t *dst = got[sd] ? early[sd] : (sd ? a[n + 1] : a[0]);
            for (int c = 0; c < HC; c++) dst[c] = (int32_t)buf[c];
            if (got[sd]) has_early[sd] = 1; else got[sd] = 1;
        }
        for (uint32_t i = 1; i <= n; i++) heat_step(a[i - 1], a[i], a[i + 1], b[i]);
        for (int c = 0; c < HC; c++) { b[0][c] = a[0][c]; b[n + 1][c] = a[n + 1][c]; }
        cur ^= 1;
    }
    return cur;
}

static int heat_cur;
static void worker(void) {
    uint32_t b[MC_MAXW];
    for (;;) {
        uint32_t h = mc_recv(b, MC_MAXW);
        uint32_t src = mc_src(h);
        switch (HDR_TAG(h)) {
        case T_PING:
            mc_send(src, T_PONG, 0, 0);
            break;
        case T_ROW:
            mc_led(1);
            mandel_row((int)b[0], b + 1);
            mc_send(src, T_RES, b, 1 + COLS / 4);
            mc_led(0);
            break;
        case T_HEAT:                     // {r0, n, up, dn}
            mc_led(1);
            heat_cur = heat_strip(b[0], b[1], b[2], b[3]);
            mc_send(src, T_HDONE, 0, 0);
            mc_led(0);
            break;
        case T_HALO:                     // early: a neighbour started before our T_HEAT came
            if (npend < 2) {
                pend_src[npend] = src;
                for (int c = 0; c < HC; c++) pend[npend][c] = (int32_t)b[c];
                npend++;
            }
            break;
        case T_HGET:                     // {i}: send back row i of the strip
            mc_send(src, T_HROW, (const uint32_t *)hbuf[heat_cur][b[0] + 1], HC);
            break;
        default:
            break;
        }
    }
}

// ---- the boss ---------------------------------------------------------------------------
static uint8_t img[ROWS][COLS];
static uint32_t rows_by[16];

static uint32_t mandel_run(uint32_t nw) {
    uint32_t b[1 + COLS / 4];
    uint32_t t0 = mc_cycles();
    for (uint32_t i = 0; i < 16; i++) rows_by[i] = 0;
    if (nw == 0) {
        for (int r = 0; r < ROWS; r++) {
            mandel_row(r, b + 1);
            for (int c = 0; c < COLS; c++) img[r][c] = (uint8_t)(b[1 + c / 4] >> (8 * (c & 3)));
        }
        return mc_cycles() - t0;
    }
    uint32_t next = 0, out = 0;
    for (uint32_t k = 0; k < 2; k++)                     // two rows in flight per worker
        for (uint32_t w = 1; w <= nw && next < ROWS; w++) { mc_send1(w, T_ROW, next++); out++; }
    while (out) {
        uint32_t h = mc_recv(b, 1 + COLS / 4);
        uint32_t src = mc_src(h), r = b[0];
        out--;
        if (next < ROWS) { mc_send1(src, T_ROW, next++); out++; }
        for (int c = 0; c < COLS; c++) img[r][c] = (uint8_t)(b[1 + c / 4] >> (8 * (c & 3)));
        rows_by[src]++;
    }
    return mc_cycles() - t0;
}

static uint32_t img_sum(void) {
    uint32_t s = 0;
    for (int r = 0; r < ROWS; r++)
        for (int c = 0; c < COLS; c++) s = s * 31u + img[r][c];
    return s;
}

static uint32_t heat_sum(int cur, uint32_t n) {
    uint32_t sum = 0;
    for (uint32_t r = 1; r <= n; r++)
        for (int c = 0; c < HC; c++) sum = sum * 31u + (uint32_t)hbuf[cur][r][c];
    return sum;
}

static uint32_t heat_run(uint32_t nw, uint32_t *sum) {
    uint32_t t0 = mc_cycles();
    uint32_t b[HC];
    if (nw == 0) {
        int cur = heat_strip(0, HR, 0, 0);
        uint32_t t = mc_cycles() - t0;
        *sum = heat_sum(cur, HR);
        return t;
    }
    // strips: worker w gets rows [r0, r0+n)
    uint32_t r0 = 0;
    for (uint32_t w = 1; w <= nw; w++) {
        uint32_t n = HR / nw + (w <= HR % nw);
        uint32_t m[4] = { r0, n, w > 1 ? w - 1 : 0, w < nw ? w + 1 : 0 };
        mc_send(w, T_HEAT, m, 4);
        for (volatile int d = 0; d < HEAT_GAP; d++) ;
        r0 += n;
    }
    for (uint32_t k = 0; k < nw; k++) mc_recv(b, HC);    // T_HDONE from each
    uint32_t t = mc_cycles() - t0;
    // collect the result row by row (not timed) and checksum it
    uint32_t s = 0;
    for (uint32_t w = 1; w <= nw; w++) {
        uint32_t n = HR / nw + (w <= HR % nw);
        for (uint32_t i = 0; i < n; i++) {
            mc_send1(w, T_HGET, i);
            mc_recv(b, HC);
            for (int c = 0; c < HC; c++) s = s * 31u + b[c];
        }
    }
    *sum = s;
    return t;
}

static const uint32_t counts[] = { 1, 2, 4, 8, 12, 15 };

static void boss(void) {
    uint32_t nt = mc_ntiles(), w = mc_w(), h = mc_h();
    uint32_t b[4];
    puts_("\r\nmany-core chip: "); putu(w); putch('x'); putu(h); puts_(" tiles\r\n");

    // 1. ping map
    puts_("\r\nround trip to each tile, clock cycles (boss at top left):\r\n");
    for (uint32_t y = 0; y < h; y++) {
        for (uint32_t x = 0; x < w; x++) {
            uint32_t t = y * w + x;
            if (t == 0) { puts_("    --"); continue; }
            uint32_t best = ~0u;
            for (int k = 0; k < 4; k++) {
                uint32_t t0 = mc_cycles();
                mc_send(t, T_PING, 0, 0);
                mc_recv(b, 4);
                uint32_t d = mc_cycles() - t0;
                if (d < best) best = d;
            }
            putuw(best, 6);
        }
        puts_("\r\n");
    }

    // 2. Mandelbrot
    puts_("\r\nMandelbrot 64x32, rows handed out one at a time:\r\n");
    puts_(" workers     cycles  speedup  same image\r\n");
    uint32_t t1 = mandel_run(0), ref = img_sum();
    puts_("  1 alone"); putuw(t1, 11); puts_("     1.00   (reference)\r\n");
    for (unsigned i = 0; i < sizeof counts / sizeof counts[0]; i++) {
        uint32_t nw = counts[i];
        if (nw > nt - 1) break;
        uint32_t t = mandel_run(nw);
        putuw(nw, 8); putuw(t, 12); puts_("    ");
        putfix2(t1 * 100u / t);
        puts_(img_sum() == ref ? "   yes\r\n" : "   NO\r\n");
    }
    puts_(" rows per worker in the last run:");
    for (uint32_t t = 1; t < nt; t++) { putch(' '); putu(rows_by[t]); }
    puts_("\r\n");

    // 3. heat
    puts_("\r\nHeat 16x30, 40 steps, strips swap edges every step:\r\n");
    puts_(" workers     cycles  speedup  same result\r\n");
    uint32_t hs0, hs;
    uint32_t h1 = heat_run(0, &hs0);
    puts_("  1 alone"); putuw(h1, 11); puts_("     1.00   (reference)\r\n");
    for (unsigned i = 0; i < sizeof counts / sizeof counts[0]; i++) {
        uint32_t nw = counts[i];
        if (nw > nt - 1) break;
        uint32_t t = heat_run(nw, &hs);
        putuw(nw, 8); putuw(t, 12); puts_("    ");
        putfix2(h1 * 100u / t);
        puts_(hs == hs0 ? "   yes\r\n" : "   NO\r\n");
    }

    // 4. the picture
    static const char pal[] = " .,:-=+*%";
    puts_("\r\n");
    for (int r = 0; r < ROWS; r++) {
        for (int c = 0; c < COLS; c++) {
            int i = img[r][c];
            putch(i >= MAXIT ? '@' : pal[i < 16 ? i >> 1 : 8]);
        }
        puts_("\r\n");
    }
    puts_("mandel sum "); putu(ref); puts_(" heat sum "); putu(hs0); puts_("\r\nDONE\r\n");
    uart_drain();
}

int main(void) {
    if (mc_id() == 0) boss();
    else worker();
    for (;;) ;
}

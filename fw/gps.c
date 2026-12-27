// GPS receiver firmware (the GPS build, soc GPS = 1, guide 56). The hardware in slot 8
// (gps/rtl) finds and tracks the satellites; this program
//
//   1. captures a 16 ms snapshot and has the acquisition engine search each PRN: a coarse
//      search (29 x 500 Hz, every code delay), then a fine one (21 x 50 Hz, around the peak);
//      for each satellite found it starts a channel at a future sample with the code phase
//      and Doppler the search predicts for that sample;
//   2. reads the channels' 20 ms bit records: lock test, frame sync on the preamble, word parity,
//      subframes 1-3 -> ephemeris and clock, the HOW's time of week;
//   3. at every measurement latch (once a second of signal) turns each channel's code phase
//      and epoch count into the SV time its signal carried, and solves for position and the
//      receiver's clock (gps_nav.h).
// It prints what it does on the UART (and the simulation console). gps/model/receiver.py is
// the same program in Python.
//
// SW15..0 (simulation: +sw=N): stop after N fixes (0: never).
#include <stdint.h>
#include "soc.h"
#include "gps_hw.h"
#include "gps_params.h"
#include "gps_nav.h"

#define FS 2048000.0

// gcc emits memset for zeroed local arrays; there is no libc
void *memset(void *d, int c, unsigned n) {
    uint8_t *p = d;
    while (n--) *p++ = (uint8_t)c;
    return d;
}

// ---- output: the simulation console and the UART
static void oc(char c) { putc_(c); uart_putc((uint8_t)c); }
static void os(const char *s) { while (*s) oc(*s++); }
static void ou64(uint64_t v) {
    char b[21];
    int i = 20;
    b[i] = 0;
    do { b[--i] = (char)('0' + v % 10); v /= 10; } while (v);
    os(&b[i]);
}
static void od(int64_t v) {
    if (v < 0) { oc('-'); v = -v; }
    ou64((uint64_t)v);
}
static void ohex(uint32_t v) {
    for (int i = 28; i >= 0; i -= 4) oc("0123456789abcdef"[(v >> i) & 0xF]);
}
// a double with `dec` decimals
static void ofix(double x, int dec) {
    int64_t s = 1;
    for (int i = 0; i < dec; i++) s *= 10;
    int64_t v = (int64_t)(x * (double)s + (x < 0 ? -0.5 : 0.5));
    if (v < 0) { oc('-'); v = -v; }
    ou64((uint64_t)(v / s));
    if (dec) {
        oc('.');
        int64_t f = v % s;
        for (int64_t d = s / 10; d >= 1; d /= 10) oc((char)('0' + (f / d) % 10));
    }
}

// ---- channels
#define RING_BITS 512
typedef struct {
    int prn;                 // 0: free
    int lost;
    uint32_t bits[RING_BITS / 32];
    uint32_t n;              // bits seen
    uint16_t e_new;          // epoch count at the end of the newest bit
    int sync;                // subframe position known
    uint32_t sf_pos;         // bit number of the next subframe's first bit
    int inv;
    int ref_ok;
    uint16_t ref_e;          // epoch count at the start of the last subframe ...
    double ref_t;            // ... and its SV time
    gn_eph_t eph;
    int eph_ok;
    int32_t lock[LOCK_BITS];
    uint32_t nlock;
    int32_t si[50];
    uint32_t nsi;
} chan_t;

static chan_t ch[GPS_NCH];
static uint32_t ifw = 0;
static int nfix = 0;
static double rx_x[3] = {0, 0, 0};
static int have_t = 0;
static double t_prev;
static uint32_t n_prev;

static int bit_at(const chan_t *c, uint32_t i) {
    return (c->bits[(i % RING_BITS) / 32] >> (i % 32)) & 1;
}

// 30 bits from bit number i (first on the air in bit 29), inverted if inv
static uint32_t word_at(const chan_t *c, uint32_t i) {
    uint32_t w = 0;
    for (int k = 0; k < 30; k++) w = (w << 1) | (uint32_t)(bit_at(c, i + k) ^ c->inv);
    return w;
}

// TLM + HOW at bits i..i+59 (with the two bits before): the preamble, both parities, a
// subframe ID of 1..5. Sets c->inv from the preamble's polarity.
static int preamble_at(chan_t *c, uint32_t i) {
    uint32_t pre = 0;
    for (int k = 0; k < 8; k++) pre = (pre << 1) | (uint32_t)bit_at(c, i + k);
    int inv;
    if (pre == 0x8B) inv = 0;
    else if (pre == 0x74) inv = 1;
    else return 0;
    int save = c->inv;
    c->inv = inv;
    uint32_t tlm = word_at(c, i), how = word_at(c, i + 30), d1, d2;
    int a = bit_at(c, i - 2) ^ inv, b = bit_at(c, i - 1) ^ inv;
    int ok = gn_word(tlm, a, b, &d1) && gn_word(how, (tlm >> 1) & 1, tlm & 1, &d2);
    uint32_t sfid = (d2 >> 2) & 7;
    if (!(ok && sfid >= 1 && sfid <= 5)) {
        c->inv = save;
        return 0;
    }
    return 1;
}

static void handle_bit(int k, int bit, uint16_t e) {
    chan_t *c = &ch[k];
    uint32_t i = c->n;
    if (bit) c->bits[(i % RING_BITS) / 32] |= 1u << (i % 32);
    else     c->bits[(i % RING_BITS) / 32] &= ~(1u << (i % 32));
    c->n = i + 1;
    c->e_new = e;
    if (!c->sync && c->n >= 62 && preamble_at(c, c->n - 60)) {
        c->sync = 1;
        c->sf_pos = c->n - 60;
    }
    if (c->sync && c->n >= c->sf_pos + 300) {
        uint32_t p = c->sf_pos, w30[10], d24[10];
        for (int w = 0; w < 10; w++) w30[w] = word_at(c, p + 30 * w);
        int a = bit_at(c, p - 2) ^ c->inv, b = bit_at(c, p - 1) ^ c->inv;
        if (!gn_subframe(w30, a, b, d24)) {
            os("CH "); od(k); os(" PRN "); od(c->prn); os(" parity fail, resync\n");
            c->sync = 0;
            c->ref_ok = 0;
            return;
        }
        uint32_t sfid = gn_sfid(d24);
        c->ref_t = (double)gn_tow(d24) * 6.0 - 6.0;
        c->ref_e = (uint16_t)(c->e_new - 20 * (c->n - 1 - p) - 20);
        c->ref_ok = 1;
        if (sfid >= 1 && sfid <= 3) {
            gn_eph_sf(&c->eph, d24);
            if (!c->eph_ok && gn_eph_ok(&c->eph)) {
                c->eph_ok = 1;
                os("CH "); od(k); os(" PRN "); od(c->prn); os(" ephemeris toe "); od((int64_t)c->eph.toe);
                os(" iode "); od(c->eph.iode2); oc('\n');
            }
        }
        os("CH "); od(k); os(" PRN "); od(c->prn); os(" SF "); od(sfid); os(" TOW "); od((int64_t)c->ref_t);
        oc('\n');
        c->sf_pos = p + 300;
    }
}

static void stop_channel(int k) {
    GPS_CH_CMD = 0x200u | (uint32_t)k;
}

static void handle_record(uint32_t hi, uint32_t lo) {
    int k = (int)(hi >> 28);
    uint16_t e = (uint16_t)((hi >> 12) & 0xFFFF);
    int32_t si = (int32_t)((((hi & 0xFFF) << 10) | (lo >> 22)) << 10) >> 10;
    int32_t sq = (int32_t)(lo << 10) >> 10;
    if (k >= GPS_NCH) return;
    chan_t *c = &ch[k];
    if (!c->prn || c->lost) return;
    int64_t i2 = (int64_t)si * si, q2 = (int64_t)sq * sq;
    int64_t den = i2 + q2 ? i2 + q2 : 1;
    int32_t v = (int32_t)(((i2 - q2) * 1024) / den);
    c->lock[c->nlock % LOCK_BITS] = v;
    c->nlock++;
    c->si[c->nsi % 50] = si;
    c->nsi++;
    if (c->nlock >= LOCK_BITS) {
        int32_t s = 0;
        for (int j = 0; j < (int)LOCK_BITS; j++) s += c->lock[j];
        if (s < LOCK_MIN) {
            os("CH "); od(k); os(" PRN "); od(c->prn); os(" lost lock\n");
            c->lost = 1;
            stop_channel(k);
            return;
        }
    }
    handle_bit(k, si < 0, e);
}

static void drain(void) {
    while (GPS_STATUS & GPS_ST_REC) {
        uint32_t hi = GPS_NAV_HI;
        uint32_t lo = GPS_NAV_LO;
        handle_record(hi, lo);
    }
}

// C/N0 (dB-Hz) from the last 50 bit sums: second and fourth moments of I
static double cn0(const chan_t *c) {
    int n = c->nsi < 50 ? (int)c->nsi : 50;
    if (n < 10) return 0.0;
    double m2 = 0, m4 = 0;
    for (int j = 0; j < n; j++) {
        double v = (double)c->si[j], v2 = v * v;
        m2 += v2;
        m4 += v2 * v2;
    }
    m2 /= n;
    m4 /= n;
    double t = (3.0 * m2 * m2 - m4) / 2.0;
    double a2 = t > 0 ? gm_sqrt(t) : 0.0;
    double s2 = m2 - a2 > 1e-9 ? m2 - a2 : 1e-9;
    double r = a2 / (2.0 * s2 * 0.02);
    // 10 log10(r) from the exponent and a short series
    if (r < 1.0) return 0.0;
    int e2 = 0;
    while (r >= 2.0) { r *= 0.5; e2++; }
    double y = (r - 1.0) / (r + 1.0), y2 = y * y;
    double ln = 2.0 * y * (1.0 + y2 / 3.0 + y2 * y2 / 5.0 + y2 * y2 * y2 / 7.0);
    return 10.0 * (ln + e2 * 0.6931471805599453) / 2.302585092994046;
}

// Samples over Ethernet: datagrams, lost ones (filled with blanks), sequence errors, and clocks
// the intake waited. Nothing with the simulation's file source.
static void net_stats(void) {
    if (GPS_STATUS & GPS_ST_WAIT) return;
    uint32_t s0 = GPS_SRC0;
    os("NET pkts "); od((int)(s0 & 0xFFFF)); os(" lost "); od((int)(s0 >> 16));
    os(" errs "); od((int)(GPS_SRC1 & 0xFFFF)); os(" stalls "); ou64(GPS_STALLS); oc('\n');
}

static void fix(void) {
    uint32_t n = GPS_MEAS_N_LO;
    const gn_eph_t *eph[GN_MAXSAT];
    double tsv[GN_MAXSAT];
    int prn[GN_MAXSAT], ns = 0;
    for (int k = 0; k < GPS_NCH; k++) {
        uint32_t m0 = GPS_CH_MEAS0(k), m1 = GPS_CH_MEAS1(k);
        chan_t *c = &ch[k];
        if (!((m0 >> 31) && c->prn && c->eph_ok && c->ref_ok && !c->lost)) continue;
        uint16_t de = (uint16_t)((uint16_t)m1 - c->ref_e);
        double chips = (double)((m0 >> 16) & 0x3FF) + (double)(m0 & 0xFFFF) / 65536.0;
        eph[ns] = &c->eph;
        tsv[ns] = c->ref_t + (double)de * 1e-3 + chips / GN_FCHIP;
        prn[ns] = c->prn;
        ns++;
    }
    GPS_MEAS_ACK = 1;
    net_stats();
    if (ns < 4) {
        os("MEAS "); ou64(n); os(" sats "); od(ns); oc('\n');
        return;
    }
    double t_rx;
    if (!have_t) {
        t_rx = tsv[0];
        for (int i = 1; i < ns; i++) if (tsv[i] > t_rx) t_rx = tsv[i];
        t_rx += 0.075;
    } else {
        t_rx = t_prev + (double)(uint32_t)(n - n_prev) / FS;
    }
    double x[4] = {rx_x[0], rx_x[1], rx_x[2], 0.0}, gdop = 0.0;
    uint32_t c0 = CYCLES;
    int it = gn_solve(eph, tsv, ns, t_rx, x, &gdop);
    uint32_t cyc = CYCLES - c0;
    if (!it) {
        os("FIX failed\n");
        return;
    }
    rx_x[0] = x[0]; rx_x[1] = x[1]; rx_x[2] = x[2];
    t_prev = t_rx - x[3] / GN_C;
    n_prev = n;
    have_t = 1;
    double lat, lon, h;
    gn_lla(x, &lat, &lon, &h);
    nfix++;
    LEDS = (uint32_t)((1u << ns) - 1u);                  // one LED per satellite in the fix
    SEG7 = ((uint32_t)ns << 24) | ((uint32_t)nfix & 0xFFFFu);  // display: satellites, fixes (hex)
    os("FIX "); ou64(n); oc(' '); ofix(t_prev, 3); oc(' ');
    ofix(lat * (180.0 / GM_PI), 7); oc(' '); ofix(lon * (180.0 / GM_PI), 7); oc(' '); ofix(h, 2);
    os(" sats "); od(ns); os(" gdop "); ofix(gdop, 2); os(" ecef "); ofix(x[0], 3); oc(' ');
    ofix(x[1], 3); oc(' '); ofix(x[2], 3); os(" clk "); ofix(x[3], 3); os(" it "); od(it);
    os(" cyc "); ou64(cyc); oc('\n');
    os("SATS");
    for (int i = 0; i < ns; i++) {
        for (int k = 0; k < GPS_NCH; k++)
            if (ch[k].prn == prn[i]) { oc(' '); od(prn[i]); oc(':'); ofix(cn0(&ch[k]), 1); }
    }
    oc('\n');
}

// ---- acquisition
// While the engine searches (up to ~150 ms a PRN), keep taking nav records and the measurement
// latch: either one left waiting stops the sample intake, and a live UDP stream can't wait (its
// FIFO holds 2 ms), so samples would be lost and the channels would drop out
static void acq_wait(void) {
    while (GPS_STATUS & (GPS_ST_ACQ | GPS_ST_CAP)) {
        drain();
        if (GPS_STATUS & GPS_ST_MEAS) fix();
    }
}

static void search(int prn, uint32_t k_ms, uint32_t fstart, uint32_t fstep, uint32_t nbins,
                   uint32_t dstart, uint32_t nblk) {
    GPS_ACQ_PRN = (uint32_t)prn;
    GPS_ACQ_K = k_ms;
    GPS_ACQ_FSTART = fstart;
    GPS_ACQ_FSTEP = fstep;
    GPS_ACQ_NBINS = nbins;
    GPS_ACQ_DSTART = dstart;
    GPS_ACQ_NBLK = nblk;
    GPS_ACQ_CMD = 2;
    acq_wait();
}

// Search one PRN in the snapshot taken at sample s0 with k_ms milliseconds added
// non-coherently; above the threshold, fine-search the Doppler and start channel slot k.
static int try_prn(int prn, uint32_t s0, int k_ms, uint32_t thr16, int fine_k) {
    uint32_t fstart = ifw + (uint32_t)ACQ_FSTART;
    search(prn, k_ms, fstart, ACQ_FSTEP, ACQ_NBINS, 0, 16);
    uint32_t peak = GPS_ACQ_PEAK, d = GPS_ACQ_PD, b = GPS_ACQ_PB;
    uint64_t tot = GPS_ACQ_SUM_LO | ((uint64_t)GPS_ACQ_SUM_HI << 32);
    uint64_t ncell = (uint64_t)ACQ_NBINS * 2048;
    uint32_t r100 = tot ? (uint32_t)((uint64_t)peak * ncell * 100 / tot) : 0;
    if ((uint64_t)peak * ncell * 16 < (uint64_t)thr16 * tot) {
        os("ACQ PRN "); od(prn); os(" -- K"); od(k_ms); os(" ratio "); ofix(r100 / 100.0, 2); oc('\n');
        return 0;
    }
    uint32_t ff0 = fstart + b * ACQ_FSTEP - (FINE_BINS / 2) * FINE_FSTEP;
    search(prn, fine_k, ff0, FINE_FSTEP, FINE_BINS, (d - 64) & 2047, 1);
    uint32_t fd = GPS_ACQ_PD, fb = GPS_ACQ_PB;
    uint32_t fcw = ff0 + fb * FINE_FSTEP;
    uint32_t fcode = GPS_FCODE0 + (uint32_t)(((int64_t)(int32_t)fcw - (int32_t)ifw) * (int64_t)GPS_KA >> 27);
    int k = 0;
    while (ch[k].prn) k++;
    uint32_t at = GPS_COUNT_LO + START_AHEAD;
    uint64_t dn = (uint32_t)(at - s0 - fd);
    uint64_t ph = (dn * fcode) % (1023ull << 32);
    GPS_ST_PRN = (uint32_t)prn;
    GPS_ST_C = (uint32_t)(ph >> 32);
    GPS_ST_F = (uint32_t)ph;
    GPS_ST_FCW = fcw;
    GPS_ST_FCODE = fcode;
    GPS_ST_AT = at;
    GPS_CH_CMD = 0x100u | (uint32_t)k;
    chan_t *c = &ch[k];
    memset(c, 0, sizeof *c);
    c->prn = prn;
    os("ACQ PRN "); od(prn); os(" ok K"); od(k_ms); os(" ratio "); ofix(r100 / 100.0, 2); os(" dop ");
    ofix((double)((int32_t)(fcw - ifw)) / GPS_HZ_WORD, 1); os(" delay "); od(fd); os(" -> CH "); od(k);
    oc('\n');
    os("START "); od(k); oc(' '); od(prn); oc(' '); ou64(at); oc(' '); ohex((uint32_t)(ph >> 32));
    ohex((uint32_t)ph); oc(' '); ohex(fcw); oc(' '); ohex(fcode); oc('\n');
    return 1;
}

// Take a 16 ms snapshot and search every PRN not being tracked: first the quick 4 ms search
// (strong signals, ~40 ms a PRN at 100 MHz), then, while slots are still free, the 16 ms
// search with its lower threshold (weak signals down to ~35 dB-Hz, ~150 ms a PRN). While the
// source can wait (simulation), the stream stops during the search.
static void acquire(void) {
    int can_wait = (GPS_STATUS & GPS_ST_WAIT) != 0;
    int free_ch = 0;
    for (int k = 0; k < GPS_NCH; k++) free_ch += !ch[k].prn;
    if (!free_ch) return;
    GPS_ACQ_CMD = 1;
    GPS_CTRL = 1;
    acq_wait();
    if (can_wait) GPS_CTRL = 0;
    uint32_t s0 = GPS_SNAP_N;
    os("ACQ snapshot at "); ou64(s0); oc('\n');
    for (int pass = 0; pass < 2 && free_ch; pass++) {
        for (int prn = 1; prn <= 32 && free_ch; prn++) {
            int used = 0;
            for (int k = 0; k < GPS_NCH; k++) used |= ch[k].prn == prn;
            if (used) continue;
            if (pass == 0 ? try_prn(prn, s0, ACQ_K, ACQ_THR16, FINE_K)
                          : try_prn(prn, s0, ACQ_K2, ACQ_THR2_16, ACQ_K2))
                free_ch--;
        }
    }
    GPS_CTRL = 1;
}

int main(void) {
    os("GPS receiver: ID "); ohex(GPS_ID); oc('\n');
    uint32_t want = SWITCHES & 0xFFFF;
    GPS_IFW = ifw;
    for (int i = 0; i < 12; i++) GPS_GAIN(i) = GPS_GAINS[i];
    GPS_PULLMS = GPS_PULL_MS;
    GPS_SYNCTH = GPS_SYNC_TH;
    GPS_FCODE0R = GPS_FCODE0;
    GPS_KAR = GPS_KA;
    GPS_BITEN = GPS_BIT_EN;
    GPS_MEAS_PERIOD = GPS_MEAS_SAMPLES;
    GPS_MEAS_NEXT = GPS_MEAS_SAMPLES;
    acquire();
    uint32_t last_n = GPS_COUNT_LO, idle = CYCLES, last_acq = last_n;
    for (;;) {
        drain();
        if (GPS_STATUS & GPS_ST_MEAS) fix();
        if (want && nfix >= (int)want) {
            os("DONE "); od(nfix); os(" fixes\n");
            SCRATCH = SIM_PASS;
            for (;;) ;
        }
        uint32_t now = GPS_COUNT_LO;
        // lost channels free their slot; every 5 s of signal, search again if a slot is free
        for (int k = 0; k < GPS_NCH; k++)
            if (ch[k].prn && ch[k].lost) ch[k].prn = 0;
        if (now - last_acq > 5u * 2048000u) {
            last_acq = now;
            int busy = 0;
            for (int k = 0; k < GPS_NCH; k++) busy += ch[k].prn != 0;
            if (busy < GPS_NCH) {
                acquire();
            }
        }
        if (now != last_n) {
            last_n = now;
            idle = CYCLES;
        } else if (CYCLES - idle > 50000000u) {
            net_stats();
            os("END of samples, "); od(nfix); os(" fixes\n");
            SCRATCH = nfix ? SIM_PASS : SIM_FAIL;
            for (;;) ;
        }
    }
}

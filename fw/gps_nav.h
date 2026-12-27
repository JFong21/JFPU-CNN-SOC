// GPS navigation message and position fix for fw/gps.c, kept free of hardware so the PC can
// compile it too (gps/dv/test_gps.py checks it against gps/model/gpslib.py).
//
//   gn_word / gn_subframe   LNAV parity (IS-GPS-200 table 20-XIV), D30* inversion
//   gn_eph_sf               subframes 1-3 -> ephemeris and clock fields (table 20-III scale factors)
//   gn_satpos / gn_satclock the user algorithm of table 20-IV: Kepler orbit with harmonic
//                           corrections; SV clock with the relativistic term and TGD
//   gn_solve                least squares for x, y, z and the receiver clock (4 unknowns)
//   gn_lla                  ECEF -> latitude, longitude, height (WGS 84)
#pragma once
#include <stdint.h>
#include "gps_math.h"

#define GN_C       299792458.0
#define GN_MU      3.986005e14
#define GN_OMEGAE  7.2921151467e-5
#define GN_PI      3.1415926535898          // IS-GPS-200's value, for semicircles
#define GN_F       -4.442807633e-10
#define GN_FCHIP   1.023e6

typedef struct {
    double tgd, toc, af0, af1, af2;
    double crs, dn, m0, cuc, e, cus, sqrta, toe;
    double cic, omega0, cis, i0, crc, omega, omegadot, idot;
    uint32_t wn, iodc, iode2, iode3, health;
    uint32_t have;                          // bit n: subframe n seen
} gn_eph_t;

// One received word: w30 bit 29 is the first bit on the air (D1), bit 0 is D30. d29s, d30s
// are the previous word's D29, D30. Returns 1 if the parity checks; *d24 = the source bits.
static int gn_word(uint32_t w30, int d29s, int d30s, uint32_t *d24) {
    uint32_t d = (w30 >> 6) & 0xFFFFFF;
    if (d30s) d ^= 0xFFFFFF;
#define B(i) ((d >> (24 - (i))) & 1u)
    uint32_t p25 = d29s ^ B(1) ^ B(2) ^ B(3) ^ B(5) ^ B(6) ^ B(10) ^ B(11) ^ B(12) ^ B(13) ^ B(14) ^ B(17) ^ B(18) ^ B(20) ^ B(23);
    uint32_t p26 = d30s ^ B(2) ^ B(3) ^ B(4) ^ B(6) ^ B(7) ^ B(11) ^ B(12) ^ B(13) ^ B(14) ^ B(15) ^ B(18) ^ B(19) ^ B(21) ^ B(24);
    uint32_t p27 = d29s ^ B(1) ^ B(3) ^ B(4) ^ B(5) ^ B(7) ^ B(8) ^ B(12) ^ B(13) ^ B(14) ^ B(15) ^ B(16) ^ B(19) ^ B(20) ^ B(22);
    uint32_t p28 = d30s ^ B(2) ^ B(4) ^ B(5) ^ B(6) ^ B(8) ^ B(9) ^ B(13) ^ B(14) ^ B(15) ^ B(16) ^ B(17) ^ B(20) ^ B(21) ^ B(23);
    uint32_t p29 = d30s ^ B(1) ^ B(3) ^ B(5) ^ B(6) ^ B(7) ^ B(9) ^ B(10) ^ B(14) ^ B(15) ^ B(16) ^ B(17) ^ B(18) ^ B(21) ^ B(22) ^ B(24);
    uint32_t p30 = d29s ^ B(3) ^ B(5) ^ B(6) ^ B(8) ^ B(9) ^ B(10) ^ B(11) ^ B(13) ^ B(15) ^ B(19) ^ B(22) ^ B(23) ^ B(24);
#undef B
    uint32_t par = (p25 << 5) | (p26 << 4) | (p27 << 3) | (p28 << 2) | (p29 << 1) | p30;
    *d24 = d;
    return par == (w30 & 0x3F);
}

// Ten words (each as in gn_word) -> ten data words; 1 if every parity checks and word 1 starts
// with the preamble
static int gn_subframe(const uint32_t w30[10], int d29s, int d30s, uint32_t d24[10]) {
    for (int i = 0; i < 10; i++) {
        if (!gn_word(w30[i], d29s, d30s, &d24[i])) return 0;
        d29s = (w30[i] >> 1) & 1;
        d30s = w30[i] & 1;
    }
    return (d24[0] >> 16) == 0x8B;
}

// bits first..first+n-1 of the subframe (1-based, as in IS-GPS-200), MSB first
static uint32_t gn_bits(const uint32_t d24[10], int first, int n) {
    uint32_t v = 0;
    for (int k = 0; k < n; k++) {
        int p = first - 1 + k;
        v = (v << 1) | ((d24[p / 30] >> (23 - p % 30)) & 1u);
    }
    return v;
}

static double gn_s(uint32_t v, int n) {     // n-bit two's complement
    return (double)((int32_t)(v << (32 - n)) >> (32 - n));
}

static uint32_t gn_sfid(const uint32_t d24[10]) { return (d24[1] >> 2) & 7; }
static uint32_t gn_tow(const uint32_t d24[10]) { return d24[1] >> 7; }   // the HOW's 17-bit TOW count

static void gn_eph_sf(gn_eph_t *e, const uint32_t d[10]) {
    uint32_t sf = gn_sfid(d);
    if (sf == 1) {
        e->wn = gn_bits(d, 61, 10);
        e->health = gn_bits(d, 77, 6);
        e->tgd = gn_s(gn_bits(d, 197, 8), 8) * 0x1p-31;
        e->iodc = (gn_bits(d, 83, 2) << 8) | gn_bits(d, 211, 8);
        e->toc = gn_bits(d, 219, 16) * 16.0;
        e->af2 = gn_s(gn_bits(d, 241, 8), 8) * 0x1p-55;
        e->af1 = gn_s(gn_bits(d, 249, 16), 16) * 0x1p-43;
        e->af0 = gn_s(gn_bits(d, 271, 22), 22) * 0x1p-31;
    } else if (sf == 2) {
        e->iode2 = gn_bits(d, 61, 8);
        e->crs = gn_s(gn_bits(d, 69, 16), 16) * 0x1p-5;
        e->dn = gn_s(gn_bits(d, 91, 16), 16) * 0x1p-43 * GN_PI;
        e->m0 = gn_s((gn_bits(d, 107, 8) << 24) | gn_bits(d, 121, 24), 32) * 0x1p-31 * GN_PI;
        e->cuc = gn_s(gn_bits(d, 151, 16), 16) * 0x1p-29;
        e->e = (double)((gn_bits(d, 167, 8) << 24) | gn_bits(d, 181, 24)) * 0x1p-33;
        e->cus = gn_s(gn_bits(d, 211, 16), 16) * 0x1p-29;
        e->sqrta = (double)((gn_bits(d, 227, 8) << 24) | gn_bits(d, 241, 24)) * 0x1p-19;
        e->toe = gn_bits(d, 271, 16) * 16.0;
    } else if (sf == 3) {
        e->cic = gn_s(gn_bits(d, 61, 16), 16) * 0x1p-29;
        e->omega0 = gn_s((gn_bits(d, 77, 8) << 24) | gn_bits(d, 91, 24), 32) * 0x1p-31 * GN_PI;
        e->cis = gn_s(gn_bits(d, 121, 16), 16) * 0x1p-29;
        e->i0 = gn_s((gn_bits(d, 137, 8) << 24) | gn_bits(d, 151, 24), 32) * 0x1p-31 * GN_PI;
        e->crc = gn_s(gn_bits(d, 181, 16), 16) * 0x1p-5;
        e->omega = gn_s((gn_bits(d, 197, 8) << 24) | gn_bits(d, 211, 24), 32) * 0x1p-31 * GN_PI;
        e->omegadot = gn_s(gn_bits(d, 241, 24), 24) * 0x1p-43 * GN_PI;
        e->iode3 = gn_bits(d, 271, 8);
        e->idot = gn_s(gn_bits(d, 279, 14), 14) * 0x1p-43 * GN_PI;
    }
    if (sf >= 1 && sf <= 3) e->have |= 1u << sf;
}

// subframes 1, 2, 3 all seen, and all from the same issue of data
static int gn_eph_ok(const gn_eph_t *e) {
    return (e->have & 0xE) == 0xE && (e->iodc & 0xFF) == e->iode2 && e->iode2 == e->iode3;
}

static double gn_wrap(double dt) {
    if (dt > 302400.0) dt -= 604800.0;
    else if (dt < -302400.0) dt += 604800.0;
    return dt;
}

static double gn_kepler(const gn_eph_t *e, double tk) {
    double a = e->sqrta * e->sqrta;
    double n = gm_sqrt(GN_MU / (a * a * a)) + e->dn;
    double mk = e->m0 + n * tk;
    double ek = mk;
    for (int i = 0; i < 10; i++) ek = mk + e->e * gm_sin(ek);
    return ek;
}

// position (ECEF of time t, m) of the satellite at GPS time t
static void gn_satpos(const gn_eph_t *e, double t, double p[3]) {
    double tk = gn_wrap(t - e->toe);
    double ek = gn_kepler(e, tk);
    double a = e->sqrta * e->sqrta;
    double ce = gm_cos(ek), se = gm_sin(ek);
    double vk = gm_atan2(gm_sqrt(1.0 - e->e * e->e) * se, ce - e->e);
    double phik = vk + e->omega;
    double s2 = gm_sin(2.0 * phik), c2 = gm_cos(2.0 * phik);
    double uk = phik + e->cus * s2 + e->cuc * c2;
    double rk = a * (1.0 - e->e * ce) + e->crs * s2 + e->crc * c2;
    double ik = e->i0 + e->idot * tk + e->cis * s2 + e->cic * c2;
    double xp = rk * gm_cos(uk), yp = rk * gm_sin(uk);
    double om = e->omega0 + (e->omegadot - GN_OMEGAE) * tk - GN_OMEGAE * e->toe;
    double co = gm_cos(om), so = gm_sin(om), ci = gm_cos(ik), si = gm_sin(ik);
    p[0] = xp * co - yp * ci * so;
    p[1] = xp * so + yp * ci * co;
    p[2] = yp * si;
}

// SV clock offset for L1 C/A at SV time tsv (s): GPS time = tsv - this
static double gn_satclock(const gn_eph_t *e, double tsv) {
    double dt = gn_wrap(tsv - e->toc);
    double ek = gn_kepler(e, gn_wrap(tsv - (e->af0 + e->af1 * dt) - e->toe));
    double rel = GN_F * e->e * e->sqrta * gm_sin(ek);
    return e->af0 + e->af1 * dt + e->af2 * dt * dt + rel - e->tgd;
}

#define GN_MAXSAT 12

// Least squares fix. eph[i], tsv[i]: each satellite's ephemeris and the SV time its signal
// carried at the receiver time t_rx. x: start / result {x, y, z, clock bias in m}. Returns
// the iterations used (0: singular), *gdop the geometry's dilution of precision.
static int gn_solve(const gn_eph_t *const eph[], const double tsv[], int n, double t_rx, double x[4],
                    double *gdop) {
    double sp0[GN_MAXSAT][3], pr[GN_MAXSAT];
    for (int i = 0; i < n; i++) {
        double dts = gn_satclock(eph[i], tsv[i]);
        gn_satpos(eph[i], tsv[i] - dts, sp0[i]);
        pr[i] = GN_C * (t_rx - tsv[i]) + GN_C * dts;
    }
    int it;
    x[3] = 0.0;
    for (it = 1; it <= 10; it++) {
        double a[4][5] = {{0}};
        for (int i = 0; i < n; i++) {
            double tau = 0.075, sp[3], rng = 0.0;
            for (int k = 0; k < 3; k++) {
                double th = GN_OMEGAE * tau, c = gm_cos(th), s = gm_sin(th);
                sp[0] = sp0[i][0] * c + sp0[i][1] * s;
                sp[1] = -sp0[i][0] * s + sp0[i][1] * c;
                sp[2] = sp0[i][2];
                double dx = sp[0] - x[0], dy = sp[1] - x[1], dz = sp[2] - x[2];
                rng = gm_sqrt(dx * dx + dy * dy + dz * dz);
                tau = rng / GN_C;
            }
            double h[4] = {(x[0] - sp[0]) / rng, (x[1] - sp[1]) / rng, (x[2] - sp[2]) / rng, 1.0};
            double r = pr[i] - (rng + x[3]);
            for (int p = 0; p < 4; p++) {
                for (int q = 0; q < 4; q++) a[p][q] += h[p] * h[q];
                a[p][4] += h[p] * r;
            }
        }
        // H'H dx = H'r, and the inverse's diagonal for the DOP: Gauss-Jordan on [A | b | I]
        double m[4][9];
        for (int p = 0; p < 4; p++) {
            for (int q = 0; q < 5; q++) m[p][q] = a[p][q];
            for (int q = 0; q < 4; q++) m[p][5 + q] = (p == q);
        }
        for (int c = 0; c < 4; c++) {
            int piv = c;
            for (int r = c + 1; r < 4; r++) if (gm_fabs(m[r][c]) > gm_fabs(m[piv][c])) piv = r;
            if (gm_fabs(m[piv][c]) < 1e-12) return 0;
            if (piv != c) for (int q = 0; q < 9; q++) { double t = m[c][q]; m[c][q] = m[piv][q]; m[piv][q] = t; }
            double inv = 1.0 / m[c][c];
            for (int q = 0; q < 9; q++) m[c][q] *= inv;
            for (int r = 0; r < 4; r++) if (r != c) {
                double f = m[r][c];
                for (int q = 0; q < 9; q++) m[r][q] -= f * m[c][q];
            }
        }
        for (int p = 0; p < 4; p++) x[p] += m[p][4];
        *gdop = gm_sqrt(m[0][5] + m[1][6] + m[2][7] + m[3][8]);
        double d2 = m[0][4] * m[0][4] + m[1][4] * m[1][4] + m[2][4] * m[2][4];
        if (d2 < 1e-8) break;
    }
    return it > 10 ? 10 : it;
}

static void gn_lla(const double p[3], double *lat, double *lon, double *h) {
    const double A = 6378137.0, F = 1.0 / 298.257223563, E2 = F * (2.0 - F);
    *lon = gm_atan2(p[1], p[0]);
    double r = gm_sqrt(p[0] * p[0] + p[1] * p[1]);
    double la = gm_atan2(p[2], r * (1.0 - E2)), hh = 0.0;
    for (int i = 0; i < 8; i++) {
        double s = gm_sin(la);
        double nn = A / gm_sqrt(1.0 - E2 * s * s);
        hh = r / gm_cos(la) - nn;
        la = gm_atan2(p[2], r * (1.0 - E2 * nn / (nn + hh)));
    }
    *lat = la;
    *h = hh;
}

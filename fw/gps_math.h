// Double-precision sqrt, sin, cos, atan, atan2 for the GPS firmware (fw/gps.c): the firmware
// links no libm. The polynomials are fdlibm's (Sun Microsystems, freely redistributable): sin
// and cos on [-pi/4, pi/4] after a Cody-Waite reduction by pi/2, atan after reducing to
// |x| < 7/16. Good to about one unit in the last place for the angles the receiver sees (a few
// thousand radians at most). The arithmetic itself is libgcc's soft-float (rv32im has no FPU
// for doubles). gps/dv/test_gps.py compiles this file for the PC and checks it against libm.
#pragma once
#include <stdint.h>

#define GM_PI   3.14159265358979311600e+00
#define GM_PIO2 1.57079632679489655800e+00

static inline double gm_fabs(double x) { return x < 0 ? -x : x; }

static double gm_sqrt(double x) {
    if (x <= 0.0) return 0.0;
    union { double d; uint64_t u; } v = {x};
    v.u = (v.u >> 1) + (0x3FF0000000000000ull >> 1);      // halve the exponent: within ~6%
    double y = v.d;
    for (int i = 0; i < 6; i++) y = 0.5 * (y + x / y);
    return y;
}

static double gm_ksin(double x) {
    const double S1 = -1.66666666666666324348e-01, S2 = 8.33333333332248946124e-03,
                 S3 = -1.98412698298579493134e-04, S4 = 2.75573137070700676789e-06,
                 S5 = -2.50507602534068634195e-08, S6 = 1.58969099521155010221e-10;
    double z = x * x;
    return x + x * z * (S1 + z * (S2 + z * (S3 + z * (S4 + z * (S5 + z * S6)))));
}

static double gm_kcos(double x) {
    const double C1 = 4.16666666666666019037e-02, C2 = -1.38888888888741095749e-03,
                 C3 = 2.48015872894767294178e-05, C4 = -2.75573143513906633035e-07,
                 C5 = 2.08757232129817482790e-09, C6 = -1.13596475577881948265e-11;
    double z = x * x;
    return 1.0 - 0.5 * z + z * z * (C1 + z * (C2 + z * (C3 + z * (C4 + z * (C5 + z * C6)))));
}

// x = k pi/2 + r, |r| <= pi/4: returns r and k mod 4
static double gm_reduce(double x, int *q) {
    const double INVPIO2 = 6.36619772367581382433e-01;
    const double PIO2_1 = 1.57079632673412561417e+00, PIO2_1T = 6.07710050650619224932e-11;
    double kf = x * INVPIO2;
    long k = (long)(kf + (kf >= 0 ? 0.5 : -0.5));
    double r = (x - (double)k * PIO2_1) - (double)k * PIO2_1T;
    *q = (int)(k & 3);
    return r;
}

static double gm_sin(double x) {
    int q;
    double r = gm_reduce(x, &q);
    switch (q) {
    case 0:  return gm_ksin(r);
    case 1:  return gm_kcos(r);
    case 2:  return -gm_ksin(r);
    default: return -gm_kcos(r);
    }
}

static double gm_cos(double x) {
    int q;
    double r = gm_reduce(x, &q);
    switch (q) {
    case 0:  return gm_kcos(r);
    case 1:  return -gm_ksin(r);
    case 2:  return -gm_kcos(r);
    default: return gm_ksin(r);
    }
}

static double gm_atan(double x) {
    static const double hi[] = {4.63647609000806093515e-01, 7.85398163397448278999e-01,
                                9.82793723247329054082e-01, 1.57079632679489655800e+00};
    static const double lo[] = {2.26987774529616870924e-17, 3.06161699786838301793e-17,
                                1.39033110312309984516e-17, 6.12323399573676603587e-17};
    static const double aT[] = {3.33333333333329318027e-01, -1.99999999998764832476e-01,
                                1.42857142725034663711e-01, -1.11111104054623557880e-01,
                                9.09088713343650656196e-02, -7.69187620504482999495e-02,
                                6.66107313738753120669e-02, -5.83357013379057348645e-02,
                                4.97687799461593236017e-02, -3.65315727442169155270e-02,
                                1.62858201153657823623e-02};
    int neg = x < 0;
    if (neg) x = -x;
    int id;
    if (x < 0.4375) id = -1;
    else if (x < 1.1875) {
        if (x < 0.6875) { id = 0; x = (2.0 * x - 1.0) / (2.0 + x); }
        else            { id = 1; x = (x - 1.0) / (x + 1.0); }
    } else if (x < 2.4375) { id = 2; x = (x - 1.5) / (1.0 + 1.5 * x); }
    else { id = 3; x = -1.0 / x; }
    double z = x * x, w = z * z;
    double s1 = z * (aT[0] + w * (aT[2] + w * (aT[4] + w * (aT[6] + w * (aT[8] + w * aT[10])))));
    double s2 = w * (aT[1] + w * (aT[3] + w * (aT[5] + w * (aT[7] + w * aT[9]))));
    double r;
    if (id < 0) r = x - x * (s1 + s2);
    else        r = hi[id] - ((x * (s1 + s2) - lo[id]) - x);
    return neg ? -r : r;
}

static double gm_atan2(double y, double x) {
    if (x > 0) return gm_atan(y / x);
    if (x < 0) return y >= 0 ? gm_atan(y / x) + GM_PI : gm_atan(y / x) - GM_PI;
    if (y > 0) return GM_PIO2;
    if (y < 0) return -GM_PIO2;
    return 0.0;
}

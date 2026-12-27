// PC build of the firmware's navigation code (fw/gps_nav.h, fw/gps_math.h) for
// gps/dv/test_gps.py::test_fw_nav. stdin: three subframes, each "d29 d30 w0 .. w9" (30-bit
// words, the first bit on the air in bit 29), then a count and that many times. stdout: the
// parity result of each subframe, gn_eph_ok, then for each time the satellite position and
// clock; gn_lla of one point; then gm_sin/gm_cos/gm_atan2/gm_sqrt on a fixed grid. All with 17 digits.
#include <stdio.h>
#include "gps_nav.h"

int main(void) {
    gn_eph_t e = {0};
    for (int s = 0; s < 3; s++) {
        unsigned d29, d30, w[10], d24[10];
        if (scanf("%u %u", &d29, &d30) != 2) return 1;
        for (int k = 0; k < 10; k++)
            if (scanf("%u", &w[k]) != 1) return 1;
        int ok = gn_subframe(w, (int)d29, (int)d30, d24);
        printf("sf %d ok %d tow %u\n", (int)gn_sfid(d24), ok, (unsigned)gn_tow(d24));
        if (ok) gn_eph_sf(&e, d24);
    }
    printf("eph_ok %d\n", gn_eph_ok(&e));
    int n;
    if (scanf("%d", &n) != 1) return 1;
    for (int i = 0; i < n; i++) {
        double t, p[3];
        if (scanf("%lf", &t) != 1) return 1;
        gn_satpos(&e, t, p);
        printf("pos %.17g %.17g %.17g clk %.17g\n", p[0], p[1], p[2], gn_satclock(&e, t));
    }
    double xyz[3] = {4484127.992325785, 550581.6865701446, 4487560.540900275}, lat, lon, h;
    gn_lla(xyz, &lat, &lon, &h);
    printf("lla %.17g %.17g %.17g\n", lat, lon, h);
    for (int i = -40; i <= 40; i++) {
        double x = i * 0.37;
        printf("math %.17g %.17g %.17g %.17g %.17g\n", x, gm_sin(x), gm_cos(x),
               gm_atan2(x, 1.3 - 0.07 * i), gm_sqrt(x * x * 1e6 + 1e-3));
    }
    return 0;
}

// The voice detector's firmware side (voice/rtl/vd_core.sv in sar_io.sv): what to notch out
// for the rotors, and where on the ground a heard voice is. No MMIO here: fw/sar.c writes the
// registers, and fw/test_sar.py runs this on the PC against voice/model/vdmodel.py
// (plan_notches, plan_lagmask), bit for bit.
//
// Rotor noise is the drone's own: each motor's blades pass the mics BLADES times a turn, so
// the noise has tones at h * RPM * BLADES / 60 Hz. The flight controller reports the RPM
// (MAVLink ESC_STATUS or ESC_TELEMETRY_1_TO_4, ~10 times a second); vd_plan turns that into
// 16 notch filters (the lowest harmonics first, one notch shared by harmonics of different
// motors closer than VD_TOL_HZ) and a mask of autocorrelation lags that are a blade-pass
// period or two (the rotors' leftover hum must not pass for a voice's pitch).
#pragma once
#include <stdint.h>
#include "geo.h"

static int32_t iabs_(int32_t v) { return v < 0 ? -v : v; }

#define VD_BLADES     2
#define VD_HMAX       24              // harmonics considered
#define VD_FMAX16     (3800 * 16)     // no notch above 3.8 kHz (1/16 Hz units)
#define VD_TOL16      (8 * 16)        // a harmonic within 8 Hz of a notch shares it
#define VD_NNOTCH     16
#define VD_RPM_MAX    60000           // more than this is a bad report: treated as unknown
#define VD_LAG0       24
#define VD_NLAG       128
#define VD_NBEAM      9
#define VD_OFF_NADIR_CD 4000          // beams 1..8: 40 degrees off straight down

typedef struct {
    uint32_t en;                      // NOTCH_EN
    int32_t  c[VD_NNOTCH];            // NOTCH_C: 2 cos(2 pi f / 12207.03125), Q14
    uint32_t lm[4];                   // LAGMASK
} vd_plan_t;

// rpm: the four motors (0 or less: unknown / stopped; the sign is the direction of turning)
static void vd_plan(const int32_t *rpm, vd_plan_t *p) {
    int32_t f16[4], slot[VD_NNOTCH], r[4];
    int n = 0;
    for (int i = 0; i < 4; i++) r[i] = rpm[i] > 0 && rpm[i] <= VD_RPM_MAX ? rpm[i] : 0;
    for (int i = 0; i < 4; i++) f16[i] = r[i] ? geo_div(r[i] * VD_BLADES * 16, 60) : 0;
    for (int h = 1; h <= VD_HMAX; h++)
        for (int i = 0; i < 4; i++) {
            if (!f16[i] || n == VD_NNOTCH) continue;
            int32_t f = h * f16[i];
            if (f > VD_FMAX16) continue;
            int near = 0;
            for (int k = 0; k < n; k++) if (iabs_(f - slot[k]) <= VD_TOL16) near = 1;
            if (!near) slot[n++] = f;
        }
    p->en = (1u << n) - 1;
    for (int k = 0; k < VD_NNOTCH; k++)        // centidegrees of 2 pi f / fs, then 2 cos
        p->c[k] = k < n ? 2 * geo_cos_cd(geo_div(slot[k] * 576 + 1562, 3125)) : 0;
    for (int w = 0; w < 4; w++) p->lm[w] = 0;
    for (int i = 0; i < 4; i++) {
        if (!r[i]) continue;
        int32_t p16 = geo_div(11718750, r[i] * VD_BLADES);   // period, 1/16 sample
        for (int m = 1; m <= 2; m++) {
            int32_t c16 = m * p16, tol16 = ((c16 >> 8) + 1) << 4;
            for (int l = 0; l < VD_NLAG; l++)
                if (iabs_(((VD_LAG0 + l) << 4) - c16) <= tol16) p->lm[l >> 5] |= 1u << (l & 31);
        }
    }
}

// Where on the ground the voice heard in beam b is: beam 0 straight down, beam b = 1..8
// 40 degrees off it towards 45 * (b - 1) degrees clockwise from the nose. The array is fixed
// to the airframe and taken as level (the attitude is ignored: at 40 degrees a 10-degree tilt
// moves the point by ~20 % of the height). Returns 0 without a fix.
static int vd_ground(const geo_pose_t *p, int beam, int32_t *lat, int32_t *lon) {
    geo_pose_t q;                                  // field by field: no memcpy on the SoC
    q.lat = p->lat; q.lon = p->lon; q.alt_mm = p->alt_mm; q.hdg_cd = p->hdg_cd;
    geo_cam_t cam = {9000, 16384};                 // straight down, the centre pixel
    if (beam > 0) {
        q.hdg_cd = (p->hdg_cd + 4500 * (beam - 1)) % 36000;
        cam.pitch_cd = 9000 - VD_OFF_NADIR_CD;
    }
    return geo_project(&q, &cam, 160, 120, lat, lon);
}

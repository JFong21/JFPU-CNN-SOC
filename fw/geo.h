// Where on the ground is that pixel? Integer-only camera-to-GPS projection for the search
// drone (fw/sar.c), bit for bit sar/geo.py's geo_int(), which fw/test_sar.py checks it
// against, along with sar/geo.py's floating-point geo_float() for accuracy.
//
// Inputs:
//   the drone   latitude / longitude in 1e-7 degrees (MAVLink GLOBAL_POSITION_INT lat, lon),
//               height above the ground in mm (relative_alt: above the take-off point, so
//               the ground is assumed flat and level with it), heading in 0.01 degrees,
//               clockwise from north (hdg)
//   the camera  on a gimbal that holds it level and pointing along the drone's heading,
//               tilted pitch degrees below the horizon (90 = straight down), with a horizontal
//               field of view given as tan(hfov / 2) in Q14 (1 << 14 = 1.0)
//   the pixel   in half pixels of a 160 x 120 picture (2x + 1 is pixel x's centre), so a
//               box's centre x0 + x1, y0 + y1 needs no division
//
// The ray through the pixel, in the camera's level frame (forward, right, down):
//   xn = (u - 80) / f, yn = (v - 60) / f with f = 80 / tan(hfov / 2)
//   forward = cos(pitch) - yn sin(pitch), down = sin(pitch) + yn cos(pitch), right = xn
// It meets the ground at height h below the camera: forward * h / down ahead, right * h /
// down to the right. Rotated by the heading into north/east metres, then into degrees (1e-7
// degree of latitude is 11.13 mm; of longitude, that times cos(latitude)).
//
// A ray at or above the horizon, or landing more than GEO_MAX_RANGE heights away (a few
// pixels' error there is tens of metres), gets no fix. Above 80 degrees latitude, none either.
// Positions wrap nowhere: a search crossing the 180th meridian is out of scope.
#pragma once
#include <stdint.h>

#define GEO_MAX_RANGE 10                  // ground distance / height, at most
#define GEO_MAX_LAT_E7 800000000          // |latitude| <= 80 degrees

// sin(d degrees) in Q14, d = 0..90
static const uint16_t geo_sin_tab[91] = {
    0, 286, 572, 857, 1143, 1428, 1713, 1997, 2280, 2563, 2845, 3126, 3406, 3686, 3964, 4240, 4516,
    4790, 5063, 5334, 5604, 5872, 6138, 6402, 6664, 6924, 7182, 7438, 7692, 7943, 8192, 8438, 8682,
    8923, 9162, 9397, 9630, 9860, 10087, 10311, 10531, 10749, 10963, 11174, 11381, 11585, 11786,
    11982, 12176, 12365, 12551, 12733, 12911, 13085, 13255, 13421, 13583, 13741, 13894, 14044,
    14189, 14330, 14466, 14598, 14726, 14849, 14968, 15082, 15191, 15296, 15396, 15491, 15582,
    15668, 15749, 15826, 15897, 15964, 16026, 16083, 16135, 16182, 16225, 16262, 16294, 16322,
    16344, 16362, 16374, 16382, 16384,
};

// C's / truncates towards zero; written out so the model can match it exactly
static int32_t geo_div(int32_t a, int32_t b) { return a / b; }

// sin and cos of c centidegrees (any value 0..35999), Q14, linear between whole degrees
static int32_t geo_sin_cd(int32_t c) {
    int32_t s = 1;
    c %= 36000;
    if (c < 0) c += 36000;
    if (c >= 18000) { c -= 18000; s = -1; }
    if (c > 9000) c = 18000 - c;
    int32_t d = geo_div(c, 100), f = c - d * 100;
    int32_t v = geo_sin_tab[d];
    if (f) v += geo_div((geo_sin_tab[d + 1] - v) * f, 100);
    return s * v;
}
static int32_t geo_cos_cd(int32_t c) { return geo_sin_cd(c + 9000); }

typedef struct {
    int32_t lat, lon;          // 1e-7 degrees
    int32_t alt_mm;            // above the ground
    int32_t hdg_cd;            // 0.01 degrees clockwise from north
} geo_pose_t;

typedef struct {
    int32_t pitch_cd;          // below the horizon, 0.01 degrees (9000 = straight down)
    int32_t tan_half_q14;      // tan(hfov / 2)
} geo_cam_t;

// a copy field by field: the firmware has no memcpy for a struct assignment to call
static void geo_pose_copy(geo_pose_t *d, const geo_pose_t *p) {
    d->lat = p->lat; d->lon = p->lon; d->alt_mm = p->alt_mm; d->hdg_cd = p->hdg_cd;
}

// 1e-7 degrees of longitude per 1e-7 degrees of latitude at this latitude: 1 / cos, Q14
static int32_t geo_inv_cos(int32_t lat) {
    int32_t a = lat < 0 ? -lat : lat;
    int32_t c = geo_cos_cd(geo_div(a, 100000));      // 1e-7 degrees -> centidegrees
    return geo_div(1 << 28, c);
}

// north/east offsets in mm -> latitude/longitude in 1e-7 degrees
static int32_t geo_mm_to_lat(int32_t mm) { return (int32_t)(((int64_t)mm * 5887) >> 16); }

// returns 1 and the ground point in *lat, *lon; 0 if the pixel has no fix
static int geo_project(const geo_pose_t *p, const geo_cam_t *cam, int32_t u2, int32_t v2,
                       int32_t *lat, int32_t *lon) {
    if (p->alt_mm <= 0 || p->lat > GEO_MAX_LAT_E7 || p->lat < -GEO_MAX_LAT_E7) return 0;
    int32_t xn = geo_div((u2 - 160) * cam->tan_half_q14, 160);    // Q14
    int32_t yn = geo_div((v2 - 120) * cam->tan_half_q14, 160);
    int32_t s = geo_sin_cd(cam->pitch_cd), c = geo_cos_cd(cam->pitch_cd);
    int32_t fw = c - ((yn * s) >> 14);
    int32_t dn = s + ((yn * c) >> 14);
    if (dn <= 0) return 0;
    int32_t afw = fw < 0 ? -fw : fw, axn = xn < 0 ? -xn : xn;
    if (afw > GEO_MAX_RANGE * dn || axn > GEO_MAX_RANGE * dn) return 0;
    int32_t rf = geo_div(fw << 14, dn), rr = geo_div(xn << 14, dn);       // Q14 metres per metre
    int64_t f_mm = ((int64_t)p->alt_mm * rf) >> 14;
    int64_t r_mm = ((int64_t)p->alt_mm * rr) >> 14;
    int32_t sh = geo_sin_cd(p->hdg_cd), ch = geo_cos_cd(p->hdg_cd);
    int32_t north = (int32_t)((f_mm * ch - r_mm * sh) >> 14);
    int32_t east  = (int32_t)((f_mm * sh + r_mm * ch) >> 14);
    *lat = p->lat + geo_mm_to_lat(north);
    *lon = p->lon + (int32_t)(((int64_t)geo_mm_to_lat(east) * geo_inv_cos(p->lat)) >> 14);
    return 1;
}

// The other way: where in the picture does a ground point show? For matching what one camera
// saw against another's picture (fw/sarcore.h: did the thermal camera look at the place a
// colour box is?). Same flat ground, same camera model as geo_project; the ray's forward,
// right and down parts (F, R, h) along the camera's axis (cos p, 0, sin p) give
//   xn = R / (F cos p + h sin p),  yn = (h cos p - F sin p) / (F cos p + h sin p)
// Returns 1 and half pixels in *u2, *v2 if the point is inside the 160 x 120 picture, else 0.
static int geo_unproject(const geo_pose_t *p, const geo_cam_t *cam, int32_t lat, int32_t lon,
                         int32_t *u2, int32_t *v2) {
    if (p->alt_mm <= 0 || p->lat > GEO_MAX_LAT_E7 || p->lat < -GEO_MAX_LAT_E7) return 0;
    int32_t dl = lat - p->lat, dn = lon - p->lon;
    if (dl > 100000 || dl < -100000 || dn > 1000000 || dn < -1000000) return 0;   // > ~1 km
    // 1e-7 degrees -> mm: 65536 / 5887 mm per unit of latitude (geo_mm_to_lat's inverse);
    // longitude units are shorter by cos(latitude)
    int32_t a = p->lat < 0 ? -p->lat : p->lat;
    int64_t north = ((int64_t)dl << 16) / 5887;
    int64_t east = ((((int64_t)dn << 16) / 5887) * geo_cos_cd(geo_div(a, 100000))) >> 14;
    int32_t sh = geo_sin_cd(p->hdg_cd), ch = geo_cos_cd(p->hdg_cd);
    int64_t f = (north * ch + east * sh) >> 14, r = (east * ch - north * sh) >> 14;
    int32_t s = geo_sin_cd(cam->pitch_cd), c = geo_cos_cd(cam->pitch_cd);
    int64_t h = p->alt_mm;
    int64_t z = (f * c + h * s) >> 14, y = (h * c - f * s) >> 14;
    if (z <= 0) return 0;
    int64_t k = z * cam->tan_half_q14;            // u2 = 160 + 160 R / (z tan(hfov / 2))
    int64_t u = 160 + ((r * 160) << 14) / k, v = 120 + ((y * 160) << 14) / k;
    if (u < 0 || u >= 320 || v < 0 || v >= 240) return 0;
    *u2 = (int32_t)u;
    *v2 = (int32_t)v;
    return 1;
}

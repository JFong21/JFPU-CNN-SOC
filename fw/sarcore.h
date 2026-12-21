// The search drone's judgement, with no MMIO, so fw/test_sar.py runs it on the PC:
//   - thermal tiles (rtl/thermal_stats.sv) -> fire hits and heat-only person hits
//   - the person detector's boxes -> person hits, marked warm when the thermal camera sees
//     body heat in the same place (the two cameras look the same way, boresighted)
//   - every hit -> a ground position (fw/geo.h) -> merged with the earlier hits near it into
//     one find; a find that has been seen often enough raises one alert, once
//
// Kinds of hit and find, strongest first (a person find takes the strongest kind it has seen):
//   'W'  the detector saw a person and the thermal camera saw body heat there
//   'P'  the detector saw a person (no thermal frame, or nothing warm there)
//   'T'  only the thermal camera: a small patch of body-temperature pixels (at night)
//   'F'  fire: pixels at or above the fire threshold; a class of its own
//   'V'  a voice: someone shouting, heard by the mic ring (voice/rtl/vd_core.sv); a class of
//        its own too, with a wider gate (its place is only as good as a 40-degree beam)
//
// Temperatures are the camera's TLinear units, hundredths of a kelvin (TL_C(c) for c degrees
// Celsius), as rtl/sar_io.sv's registers hold them.
#pragma once
#include <stdint.h>
#include "geo.h"
#include "boxes.h"
#include "voice.h"

#define TL_C(c)    (27315 + 100 * (c))
#define TH_TW      20                   // tile size, pixels (rtl/thermal_stats.sv)
#define TH_TH      15
#define TH_TILES   64
#define SAR_FINDS  16

typedef struct { uint16_t mx, band, fire; uint8_t mx_x, mx_y; } th_tile_t;

// the 128 words of the tile table -> tiles
static void th_unpack(const uint32_t *w, th_tile_t *t) {
    for (int i = 0; i < TH_TILES; i++) {
        uint32_t a = w[2 * i], b = w[2 * i + 1];
        t[i].mx = (uint16_t)a;
        t[i].mx_x = (uint8_t)((a >> 16) & 31);
        t[i].mx_y = (uint8_t)((a >> 21) & 15);
        t[i].band = (uint16_t)(b & 0x1FF);
        t[i].fire = (uint16_t)((b >> 16) & 0x1FF);
    }
}

static int32_t tl_to_c(uint32_t v) { return geo_div((int32_t)v - 27315, 100); }

typedef struct {
    geo_cam_t rgb, th;                   // both cameras' tilt (the same) and fields of view
    int32_t   rgb_to_th_q14;             // tan(rgb hfov / 2) / tan(thermal hfov / 2), Q14
    uint16_t  warm_min, warm_max;        // body-band pixels a heat-only person tile has
    uint16_t  fire_min;                  // fire pixels a fire tile has
    uint8_t   confirm_p, confirm_t, confirm_f;   // sightings before an alert, by class
    int32_t   gate_p_mm, gate_f_mm;      // how far apart two sightings can be and be one find
    uint8_t   confirm_v;                 // voice: heard this many times (fw/voice.h)
    int32_t   gate_v_mm;                 // a voice's place is rough: a wider gate
} sar_cfg_t;

typedef struct {
    int32_t  lat, lon;                   // 1e-7 degrees: the mean of the first 8 sightings,
                                         // then a running average
    uint32_t last_ms, stamp;             // last seen; the frame it was last counted in
    uint16_t id;                         // 0 = free
    uint8_t  kind, hits, conf, alerted;
    int16_t  temp_c;                     // hottest seen (fire, heat-only person)
} sar_find_t;

typedef struct {
    sar_find_t f[SAR_FINDS];
    uint16_t   next_id;
    uint8_t    n_new;                    // finds that reached their confirmation this call
    uint8_t    new_idx[SAR_FINDS];
    uint32_t   n_hits, n_nofix;          // hits that got a ground position / that didn't
    int32_t    gate_v_now;               // the voice gate for this sighting (grows with altitude)
    uint64_t   rgb_tiles;                // thermal tiles the last colour frame's people cover
} sar_state_t;

static void sar_init(sar_state_t *s) {
    for (int i = 0; i < SAR_FINDS; i++) s->f[i].id = 0;
    s->next_id = 1;
    s->n_new = 0;
    s->n_hits = s->n_nofix = 0;
    s->gate_v_now = 0;
    s->rgb_tiles = 0;
}

static int kind_rank(uint8_t k) { return k == 'W' ? 3 : k == 'P' ? 2 : k == 'T' ? 1 : 0; }
static int is_fire(uint8_t k) { return k == 'F'; }
// finds of different classes never merge: people (seen), fire, voices (heard)
static int sar_class(uint8_t k) { return k == 'F' ? 1 : k == 'V' ? 2 : 0; }

static int32_t iabs(int32_t v) { return v < 0 ? -v : v; }

// One sighting at (lat, lon). stamp: the frame it came from; a find counts at most one
// sighting per frame (a person in a colour box and in its own thermal tile is one).
static void sar_hit(sar_state_t *s, const sar_cfg_t *c, uint8_t kind, int32_t lat, int32_t lon,
                    uint8_t conf, int16_t temp_c, uint32_t stamp, uint32_t now_ms) {
    int32_t g = geo_mm_to_lat(is_fire(kind) ? c->gate_f_mm : kind == 'V' ? s->gate_v_now : c->gate_p_mm);
    int32_t gl = (int32_t)(((int64_t)g * geo_inv_cos(lat)) >> 14);
    int best = -1;
    int32_t bd = 0;
    for (int i = 0; i < SAR_FINDS; i++) {
        sar_find_t *f = &s->f[i];
        if (!f->id || sar_class(f->kind) != sar_class(kind)) continue;
        int32_t dl = iabs(f->lat - lat), dn = iabs(f->lon - lon);
        if (dl > g || dn > gl) continue;
        int32_t d = dl + dn;                         // nearest, roughly: only picks among a few
        if (best < 0 || d < bd) { best = i; bd = d; }
    }
    sar_find_t *f;
    if (best >= 0) {
        f = &s->f[best];
        if (f->stamp == stamp) {                     // already counted in this frame
            if (kind_rank(kind) > kind_rank(f->kind)) f->kind = kind;
            if (conf > f->conf) f->conf = conf;
            if (temp_c > f->temp_c) f->temp_c = temp_c;
            return;
        }
        int32_t w = f->hits < 8 ? f->hits + 1 : 8;  // running mean, then an average over ~8
        f->lat += geo_div(lat - f->lat, w);
        f->lon += geo_div(lon - f->lon, w);
        if (f->hits < 255) f->hits++;
        if (kind_rank(kind) > kind_rank(f->kind)) f->kind = kind;
        if (conf > f->conf) f->conf = conf;
        if (temp_c > f->temp_c) f->temp_c = temp_c;
    } else {
        // a new find: a free slot, else the one seen longest ago (an unconfirmed one first)
        int slot = -1;
        for (int i = 0; i < SAR_FINDS && slot < 0; i++) if (!s->f[i].id) slot = i;
        if (slot < 0) {
            for (int pass = 0; pass < 2 && slot < 0; pass++)
                for (int i = 0; i < SAR_FINDS; i++) {
                    if (pass == 0 && s->f[i].alerted) continue;
                    if (slot < 0 || (int32_t)(s->f[i].last_ms - s->f[slot].last_ms) < 0) slot = i;
                }
        }
        f = &s->f[slot];
        f->id = s->next_id++;
        if (!s->next_id) s->next_id = 1;
        f->lat = lat; f->lon = lon; f->hits = 1; f->kind = kind; f->conf = conf;
        f->temp_c = temp_c; f->alerted = 0;
    }
    f->stamp = stamp;
    f->last_ms = now_ms;
    uint8_t need = is_fire(f->kind) ? c->confirm_f : f->kind == 'V' ? c->confirm_v :
                   f->kind == 'T' ? c->confirm_t : c->confirm_p;
    if (!f->alerted && f->hits >= need) {
        f->alerted = 1;
        s->new_idx[s->n_new++] = (uint8_t)(f - s->f);
    }
}

// a pixel (half-pixel units) of a 160 x 120 picture -> the thermal tile it's in
static int th_tile_of(int32_t u2, int32_t v2) {
    int32_t x = u2 >> 1, y = v2 >> 1;
    if (x < 0) x = 0;
    if (x > 159) x = 159;
    if (y < 0) y = 0;
    if (y > 119) y = 119;
    return (int)(geo_div(y, TH_TH) * 8 + geo_div(x, TH_TW));
}

// colour pixel -> thermal pixel, both half pixels: same centre, scaled by the fields of view
static int32_t rgb_to_th(const sar_cfg_t *c, int32_t p2, int32_t mid) {
    return mid + (((p2 - mid) * c->rgb_to_th_q14) >> 14);
}

// One colour frame's boxes. th: the latest thermal tiles, or 0 if none is recent.
// What a colour frame shows of the camera's whole view (fw/zoom.h): zoom z, and the tile's
// top-left corner in the whole view's 160x120 pixels. first marks a sweep's first tile.
typedef struct { int32_t z, ox, oy; uint8_t first; } sar_view_t;

// a box edge sum (x0 + x1, in a tile's pixels) -> twice the whole view's pixel, rounded
static int32_t sar_unzoom2(int32_t sum, int32_t o, int32_t z) {
    return (2 * o * z + sum + z / 2) / z;
}

// One colour frame's boxes. v: what part of the view the frame shows (0 = all of it). The
// thermal tiles the frame's people cover are remembered for sar_th_frame, for a whole sweep
// when zoomed (one tile alone covers only part of the thermal picture).
static void sar_rgb_frame(sar_state_t *s, const sar_cfg_t *c, const geo_pose_t *p,
                          const box_t *b, int n, const th_tile_t *th, uint32_t stamp,
                          uint32_t now_ms, const sar_view_t *v) {
    if (!v || v->first) s->rgb_tiles = 0;
    for (int i = 0; i < n; i++) {
        int32_t u2 = b[i].x0 + b[i].x1, v2 = b[i].y0 + b[i].y1;
        if (v && v->z > 1) { u2 = sar_unzoom2(u2, v->ox, v->z); v2 = sar_unzoom2(v2, v->oy, v->z); }
        int t = th_tile_of(rgb_to_th(c, u2, 160), rgb_to_th(c, v2, 120));
        s->rgb_tiles |= (uint64_t)1 << t;
        uint8_t kind = th && th[t].band >= c->warm_min ? 'W' : 'P';
        int32_t lat, lon;
        if (!geo_project(p, &c->rgb, u2, v2, &lat, &lon)) { s->n_nofix++; continue; }
        s->n_hits++;
        uint8_t conf = (uint8_t)geo_div(b[i].score * 100 + 127, 255);
        sar_hit(s, c, kind, lat, lon, conf, 0, stamp, now_ms);
    }
}

// One thermal frame: fire tiles, then heat-only people in tiles no colour box covers
static void sar_th_frame(sar_state_t *s, const sar_cfg_t *c, const geo_pose_t *p,
                         const th_tile_t *th, uint32_t stamp, uint32_t now_ms) {
    for (int t = 0; t < TH_TILES; t++) {
        const th_tile_t *e = &th[t];
        int32_t u2 = 2 * ((t & 7) * TH_TW + e->mx_x) + 1, v2 = 2 * ((t >> 3) * TH_TH + e->mx_y) + 1;
        uint8_t kind;
        if (e->fire >= c->fire_min) kind = 'F';
        else if (e->band >= c->warm_min && e->band <= c->warm_max &&
                 !((s->rgb_tiles >> t) & 1)) kind = 'T';
        else continue;
        if (kind == 'T' && !(e->mx >= TL_C(0) && tl_to_c(e->mx) <= 45)) {
            u2 = 2 * ((t & 7) * TH_TW) + TH_TW;      // hottest pixel isn't the person: tile centre
            v2 = 2 * ((t >> 3) * TH_TH) + TH_TH;
        }
        int32_t lat, lon;
        if (!geo_project(p, &c->th, u2, v2, &lat, &lon)) { s->n_nofix++; continue; }
        s->n_hits++;
        sar_hit(s, c, kind, lat, lon, kind == 'F' ? 100 : 50, (int16_t)tl_to_c(e->mx), stamp, now_ms);
    }
}

// ---- a voice (fw/voice.h): beam b of the voice detector, cnt speech frames of the last 16 ----
static void sar_voice(sar_state_t *s, const sar_cfg_t *c, const geo_pose_t *p, int beam, int cnt,
                      uint32_t stamp, uint32_t now_ms) {
    int32_t lat, lon;
    if (beam >= VD_NBEAM || !vd_ground(p, beam, &lat, &lon)) { s->n_nofix++; return; }
    s->n_hits++;
    // neighbouring beams meet the ground ~0.64 x altitude apart, and near the limit of hearing
    // the best beam hops between them: the gate grows with height so one voice is one find
    s->gate_v_now = p->alt_mm > c->gate_v_mm ? p->alt_mm : c->gate_v_mm;
    sar_hit(s, c, 'V', lat, lon, (uint8_t)(cnt * 100 / 16), 0, stamp, now_ms);
}

// ---- alert text: "SAR W3 37.4219983 -122.0840000 87%" / "SAR F2 ... 412C" ------------------
static char *put_u(char *o, uint32_t v, int digits) {    // digits: zero-pad to this many, 0 = none
    char b[10];
    int n = 0;
    do { b[n++] = (char)('0' + v % 10u); v /= 10u; } while (v || n < digits);
    while (n) *o++ = b[--n];
    return o;
}
static char *put_deg(char *o, int32_t e7) {
    uint32_t a = (uint32_t)(e7 < 0 ? -e7 : e7);
    if (e7 < 0) *o++ = '-';
    o = put_u(o, a / 10000000u, 0);
    *o++ = '.';
    return put_u(o, a % 10000000u, 7);
}
// returns the length; buf needs 51 bytes
static int sar_alert_text(const sar_find_t *f, char *buf) {
    char *o = buf;
    const char *h = "SAR ";
    while (*h) *o++ = *h++;
    *o++ = (char)f->kind;
    o = put_u(o, f->id, 0);
    *o++ = ' ';
    o = put_deg(o, f->lat);
    *o++ = ' ';
    o = put_deg(o, f->lon);
    *o++ = ' ';
    if (f->kind == 'F' || f->kind == 'T') {
        if (f->temp_c < 0) { *o++ = '-'; o = put_u(o, (uint32_t)-f->temp_c, 0); }
        else o = put_u(o, (uint32_t)f->temp_c, 0);
        *o++ = 'C';
    } else {
        o = put_u(o, f->conf, 0);
        *o++ = '%';
    }
    *o = 0;
    return (int)(o - buf);
}

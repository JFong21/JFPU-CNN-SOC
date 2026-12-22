// The search drone's judgement, with no MMIO, so fw/test_sar.py runs it on the PC:
//   - thermal tiles (rtl/thermal_stats.sv) -> fire hits, and warm spots: heat-only person hits
//   - the person detector's boxes -> person hits, each checked against the thermal camera
//   - every hit -> a ground position (fw/geo.h) -> merged with the earlier hits near it into
//     one find; a find that has gathered enough evidence raises one alert, once
//
// Fusing the two cameras (docs/learn/27-thermal-colour-fusion.md). They differ in resolution
// (160x120 each, but 50 vs 57 degrees), frame time (the Lepton lands a frame every 115 ms, the
// colour camera every 130 ms to 1 s with zoom) and they never take a picture at the same
// moment, while the drone flies on at up to 10 m/s. So they are lined up on the ground, not in
// the picture: each thermal frame's warm spots are put on the map with the position the drone
// had for that frame, each colour box with the position it had for its frame, and a colour
// person with a warm spot within gate_w_mm of it on the map is one person seen by both.
// A colour box where the thermal camera looked (geo_unproject into its last frame) at cool
// ground and saw nothing warm is probably not a person (a rock, a pile of clothes): it counts
// little. Where the ground is as warm as a body (a sunny day), or the drone flies too high for
// the Lepton to see a person, thermal has no vote and a colour box counts as before.
//
// Evidence, in points per sighting (one per frame per find, the strongest of the frame):
//   colour box with a warm spot     pts_w  (6)
//   colour box, thermal can't tell  pts_p  (4)
//   colour box on cool, empty ground pts_c (2)
//   warm spot alone (thermal frame) pts_t  (3)
// and a person find alerts at need_pts (12): two seen-by-both, three colour-only, four
// heat-only, six colour boxes thermal saw nothing at.
// By day (s->dark = 0: fw/sar.c measures the colour picture's brightness) the heat-only points
// count towards an alert only once a colour box has landed on one of the find's warm spots (a
// 'W' sighting): sun-warmed rocks, car bonnets and animals are body-warm and stay in view for
// dozens of frames, so no count of thermal sightings tells them from a person, and a colour box
// merely somewhere in the find's 10 m gate isn't enough either. A body-warm spot the detector
// also calls a person, once, is. At night (or with no colour camera) heat alone counts.
// But a heat-only find by day is never dropped: someone under a light canopy, in camouflage,
// or at dusk while the picture still looks bright is warm and invisible to the detector. With
// the points an alert would need, it is reported once as a candidate, 'H' (alerted = 2): a
// quiet notice for the map, not a spoken alert (fw/sar.c), still upgraded to a 'W' alert if a
// colour box lands on it later. Heat-only finds are the first pushed out of a full table, so
// a field of warm rocks can't push out the colour camera's unconfirmed finds; and by day a
// thermal frame with no vote (too many warm spots: warm ground) makes no heat-only sightings.
// Boresight: the two cameras are never aimed exactly alike. 1 degree is 0.7 m at 40 m and the
// match gate (3 m) takes a few degrees, but 5 degrees misses. th_du2 / th_dv2 (half thermal
// pixels) say where the thermal camera shows a point relative to where the geometry puts it;
// the firmware measures them itself: every colour box with a warm spot of the last thermal
// frame within gate_cal_mm adds the pair's offset in that frame's pixels (sar_cal_get, the
// "SAR cal" report), and the operator sets the result (MAV_CMD 31014, fw/sar.c).
// A thermal frame with more than spot_max warm spots (a hot day: the ground itself is in the
// body band in patches) has no vote: a colour box would land near a spot by chance.
//
// Kinds of find, as alerts name them:
//   'W'  seen by both cameras: a colour box and body heat in the same place
//   'P'  only the person detector (no thermal frame, or nothing warm there)
//   'T'  only the thermal camera: a small patch of body-temperature pixels (at night)
//   'H'  the same by day: a candidate to look at, not an alert (alerted = 2; only in the text)
//   'F'  fire: pixels at or above the fire threshold; a class of its own (counted in sightings)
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
#define SAR_FUSION 2                    // ground-matched fusion with evidence points
#define SAR_SPOTS  24                   // warm spots kept from the last thermal frames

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
    uint16_t  warm_min, warm_max;        // body-band pixels a warm-spot tile has
    uint16_t  fire_min;                  // fire pixels a fire tile has
    uint8_t   confirm_f;                 // fire: sightings before an alert
    int32_t   gate_p_mm, gate_f_mm;      // how far apart two sightings can be and be one find
    uint8_t   confirm_v;                 // voice: heard this many times (fw/voice.h)
    int32_t   gate_v_mm;                 // a voice's place is rough: a wider gate
    // people: evidence points (see the top) and how the two cameras are matched
    uint8_t   pts_w, pts_p, pts_c, pts_t, need_pts;
    int32_t   gate_w_mm;                 // a colour person and a warm spot this close: the same
    uint16_t  spot_ms;                   // a thermal frame older than this has no vote
    uint8_t   spot_max;                  // a thermal frame with more warm spots has no vote
    uint16_t  cool_max;                  // a tile with at most this many body-band pixels is
                                         // cool ground, where a person would show as a spot
    int32_t   see_alt_mm;                // higher than this, a person is too few thermal pixels
                                         // to count their absence
    int16_t   th_du2, th_dv2;            // boresight: thermal shows a point this far (half
                                         // pixels) right / down of where geometry puts it
    int32_t   gate_cal_mm;               // box-to-spot pairs this close measure the boresight
} sar_cfg_t;

typedef struct {
    int32_t  lat, lon;                   // 1e-7 degrees: the mean of the first 8 sightings,
                                         // then a running average
    uint32_t last_ms, stamp;             // last seen; the frame it was last counted in
    uint16_t id;                         // 0 = free
    uint8_t  kind, hits, conf, alerted;  // alerted: 0 not yet, 1 alert, 2 'H' candidate (by day)
    uint8_t  src;                        // people: 1 the colour camera saw it, 2 the thermal,
                                         // 4 a colour box on one of its warm spots
    uint8_t  pts, tpts, fpts;            // people: colour and heat-only evidence points;
                                         // those of frame `stamp`
    int16_t  temp_c;                     // hottest seen (fire, heat-only person)
} sar_find_t;

typedef struct {
    sar_find_t f[SAR_FINDS];
    uint16_t   next_id;
    uint8_t    n_new;                    // finds that reached their confirmation this call
    uint8_t    new_idx[SAR_FINDS];
    uint32_t   n_hits, n_nofix;          // hits that got a ground position / that didn't
    int32_t    gate_v_now;               // the voice gate for this sighting (grows with altitude)
    // the thermal camera's last frames, on the map
    struct { int32_t lat, lon; uint32_t ms; uint8_t live; } spot[SAR_SPOTS];   // warm spots, a ring
    uint8_t    spot_w;                   // the next slot to write
    uint8_t    th_ok;                    // th_pose / th_cool hold a frame
    uint8_t    dark;                     // the colour camera can't see (night, or none): heat
                                         // alone may alert
    geo_pose_t th_pose;                  // where the drone was for the last thermal frame
    uint32_t   th_ms;                    // and when it came
    uint64_t   th_cool;                  // its tiles where a person would have shown
    uint32_t   n_w, n_c;                 // colour sightings matched with heat / on cool ground
    int32_t    cal_su, cal_sv;           // boresight measurement: sums of the pairs' offsets
    uint16_t   cal_n;                    // and how many (halved at 256: recent pairs count most)
} sar_state_t;

static void sar_init(sar_state_t *s) {
    for (int i = 0; i < SAR_FINDS; i++) s->f[i].id = 0;
    s->next_id = 1;
    s->n_new = 0;
    s->n_hits = s->n_nofix = 0;
    s->gate_v_now = 0;
    for (int i = 0; i < SAR_SPOTS; i++) s->spot[i].live = 0;
    s->spot_w = 0;
    s->th_ok = 0;
    s->dark = 1;
    s->th_cool = 0;
    s->n_w = s->n_c = 0;
    s->cal_su = s->cal_sv = 0;
    s->cal_n = 0;
}

// what a sighting adds to a person find's sources: 'P' and 'C' the colour camera, 'T' the
// thermal one, 'W' both
static uint8_t kind_src(uint8_t k) { return k == 'W' ? 7 : k == 'T' ? 2 : k == 'P' || k == 'C' ? 1 : 0; }
static uint8_t src_kind(uint8_t m) { return (m & 3) == 3 ? 'W' : m & 1 ? 'P' : 'T'; }
static int is_fire(uint8_t k) { return k == 'F'; }
// finds of different classes never merge: people (seen), fire, voices (heard)
static int sar_class(uint8_t k) { return k == 'F' ? 1 : k == 'V' ? 2 : 0; }

static int32_t iabs(int32_t v) { return v < 0 ? -v : v; }

// the gate g (mm) as latitude and longitude units at lat
static void sar_gate(int32_t mm, int32_t lat, int32_t *g, int32_t *gl) {
    *g = geo_mm_to_lat(mm);
    *gl = (int32_t)(((int64_t)*g * geo_inv_cos(lat)) >> 14);
}

// One sighting at (lat, lon). stamp: the frame it came from; a find counts at most one
// sighting per frame (several boxes on one person), the strongest. pts: its evidence (people).
static void sar_hit(sar_state_t *s, const sar_cfg_t *c, uint8_t kind, int32_t lat, int32_t lon,
                    uint8_t conf, int16_t temp_c, uint32_t stamp, uint32_t now_ms, uint8_t pts) {
    int32_t g, gl;
    sar_gate(is_fire(kind) ? c->gate_f_mm : kind == 'V' ? s->gate_v_now : c->gate_p_mm, lat, &g, &gl);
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
        if (f->stamp != stamp) {                     // a new frame: one more sighting
            int32_t w = f->hits < 8 ? f->hits + 1 : 8;  // running mean, then an average over ~8
            f->lat += geo_div(lat - f->lat, w);
            f->lon += geo_div(lon - f->lon, w);
            if (f->hits < 255) f->hits++;
            f->fpts = 0;
        }
        if (conf > f->conf) f->conf = conf;
        if (temp_c > f->temp_c) f->temp_c = temp_c;
    } else {
        // a new find: a free slot, else the one seen longest ago: a heat-only one not yet
        // alerted (or only a candidate) first, then any unconfirmed one, then any
        int slot = -1;
        for (int i = 0; i < SAR_FINDS && slot < 0; i++) if (!s->f[i].id) slot = i;
        if (slot < 0) {
            for (int pass = 0; pass < 3 && slot < 0; pass++)
                for (int i = 0; i < SAR_FINDS; i++) {
                    const sar_find_t *e = &s->f[i];
                    if (pass == 0 && !(sar_class(e->kind) == 0 && e->src == 2 && e->alerted != 1)) continue;
                    if (pass == 1 && e->alerted) continue;
                    if (slot < 0 || (int32_t)(s->f[i].last_ms - s->f[slot].last_ms) < 0) slot = i;
                }
        }
        f = &s->f[slot];
        f->id = s->next_id++;
        if (!s->next_id) s->next_id = 1;
        f->lat = lat; f->lon = lon; f->hits = 1; f->kind = kind; f->conf = conf;
        f->temp_c = temp_c; f->alerted = 0; f->src = 0; f->pts = 0; f->tpts = 0; f->fpts = 0;
    }
    f->stamp = stamp;
    f->last_ms = now_ms;
    uint8_t need;
    if (sar_class(kind) == 0) {
        // the frame's strongest sighting counts: top its points up to this one's
        if (pts > f->fpts) {
            uint8_t *q = kind == 'T' ? &f->tpts : &f->pts;
            uint32_t t = (uint32_t)*q + (uint32_t)(pts - f->fpts);
            *q = (uint8_t)(t > 255 ? 255 : t);
            f->fpts = pts;
        }
        f->src |= kind_src(kind);
        f->kind = src_kind(f->src);
        if (f->alerted != 1 && (uint32_t)f->pts + (s->dark || (f->src & 4) ? f->tpts : 0) >= c->need_pts) goto confirmed;
        // by day: heat alone, as much as an alert would take, is a candidate (see the top)
        if (!f->alerted && !(f->src & 4) && f->tpts >= c->need_pts) {
            f->alerted = 2;
            s->new_idx[s->n_new++] = (uint8_t)(f - s->f);
        }
        return;
    }
    need = is_fire(kind) ? c->confirm_f : c->confirm_v;
    if (f->alerted || f->hits < need) return;
confirmed:
    f->alerted = 1;
    s->new_idx[s->n_new++] = (uint8_t)(f - s->f);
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

// What a colour frame shows of the camera's whole view (fw/zoom.h): zoom z, and the tile's
// top-left corner in the whole view's 160x120 pixels. first marks a sweep's first tile.
typedef struct { int32_t z, ox, oy; uint8_t first; } sar_view_t;

// a box edge sum (x0 + x1, in a tile's pixels) -> twice the whole view's pixel, rounded
static int32_t sar_unzoom2(int32_t sum, int32_t o, int32_t z) {
    return (2 * o * z + sum + z / 2) / z;
}

// What the thermal camera says about a person the colour camera saw at (lat, lon), at now_ms:
// 'W' a warm spot of a recent thermal frame is within gate_w_mm; 'C' its last frame looked
// there, at cool ground, from low enough, and saw nothing warm; 'P' it can't tell.
static uint8_t sar_th_vote(sar_state_t *s, const sar_cfg_t *c, int32_t lat, int32_t lon,
                           uint32_t now_ms) {
    if (!s->th_ok || now_ms - s->th_ms >= c->spot_ms) return 'P';
    int32_t g, gl, u2, v2;
    int in = geo_unproject(&s->th_pose, &c->th, lat, lon, &u2, &v2);
    // the boresight measurement: the nearest of the last thermal frame's spots within
    // gate_cal_mm, its offset from the box in that frame's pixels
    if (in) {
        sar_gate(c->gate_cal_mm, lat, &g, &gl);
        int best = -1;
        int32_t bd = 0;
        for (int i = 0; i < SAR_SPOTS; i++) {
            if (!s->spot[i].live || s->spot[i].ms != s->th_ms) continue;
            int32_t dl = iabs(s->spot[i].lat - lat), dn = iabs(s->spot[i].lon - lon);
            if (dl > g || dn > gl) continue;
            if (best < 0 || dl + dn < bd) { best = i; bd = dl + dn; }
        }
        int32_t su, sv;
        if (best >= 0 && geo_unproject(&s->th_pose, &c->th, s->spot[best].lat, s->spot[best].lon, &su, &sv)) {
            if (s->cal_n >= 256) { s->cal_su /= 2; s->cal_sv /= 2; s->cal_n /= 2; }
            s->cal_su += su - u2;
            s->cal_sv += sv - v2;
            s->cal_n++;
        }
    }
    sar_gate(c->gate_w_mm, lat, &g, &gl);
    for (int i = 0; i < SAR_SPOTS; i++) {
        if (!s->spot[i].live || now_ms - s->spot[i].ms >= c->spot_ms) continue;
        if (iabs(s->spot[i].lat - lat) <= g && iabs(s->spot[i].lon - lon) <= gl) return 'W';
    }
    // where the thermal camera really shows this ground point: geometry plus the boresight
    if (in && ((s->th_cool >> th_tile_of(u2 + c->th_du2, v2 + c->th_dv2)) & 1)) return 'C';
    return 'P';
}

// the boresight the measurement suggests (the current setting plus the pairs' mean offset);
// returns how many pairs it rests on
static int sar_cal_get(const sar_state_t *s, const sar_cfg_t *c, int32_t *du2, int32_t *dv2) {
    int n = s->cal_n;
    *du2 = c->th_du2 + (n ? geo_div(s->cal_su, n) : 0);
    *dv2 = c->th_dv2 + (n ? geo_div(s->cal_sv, n) : 0);
    return n;
}

// One colour frame's boxes, seen with the drone at p. v: what part of the view the frame
// shows (0 = all of it).
static void sar_rgb_frame(sar_state_t *s, const sar_cfg_t *c, const geo_pose_t *p,
                          const box_t *b, int n, uint32_t stamp, uint32_t now_ms, const sar_view_t *v) {
    for (int i = 0; i < n; i++) {
        int32_t u2 = b[i].x0 + b[i].x1, v2 = b[i].y0 + b[i].y1;
        if (v && v->z > 1) { u2 = sar_unzoom2(u2, v->ox, v->z); v2 = sar_unzoom2(v2, v->oy, v->z); }
        int32_t lat, lon;
        if (!geo_project(p, &c->rgb, u2, v2, &lat, &lon)) { s->n_nofix++; continue; }
        s->n_hits++;
        uint8_t kind = sar_th_vote(s, c, lat, lon, now_ms);
        if (kind == 'W') s->n_w++;
        if (kind == 'C') s->n_c++;
        uint8_t conf = (uint8_t)geo_div(b[i].score * 100 + 127, 255);
        sar_hit(s, c, kind, lat, lon, conf, 0, stamp, now_ms,
                kind == 'W' ? c->pts_w : kind == 'C' ? c->pts_c : c->pts_p);
    }
}

// One thermal frame, seen with the drone at p: fire tiles, and warm spots (put on the map for
// the colour frames to match, and each a heat-only sighting)
static void sar_th_frame(sar_state_t *s, const sar_cfg_t *c, const geo_pose_t *p,
                         const th_tile_t *th, uint32_t stamp, uint32_t now_ms) {
    int nspot = 0;
    for (int t = 0; t < TH_TILES; t++)
        if (th[t].fire < c->fire_min && th[t].band >= c->warm_min && th[t].band <= c->warm_max) nspot++;
    int vote = nspot <= c->spot_max;           // else this frame neither matches nor clears
    geo_pose_copy(&s->th_pose, p);
    s->th_ms = now_ms;
    s->th_ok = (uint8_t)vote;
    s->th_cool = 0;
    int see = vote && p->alt_mm <= c->see_alt_mm;
    for (int t = 0; t < TH_TILES; t++) {
        const th_tile_t *e = &th[t];
        if (see && e->band <= c->cool_max) s->th_cool |= (uint64_t)1 << t;
        int32_t u2 = 2 * ((t & 7) * TH_TW + e->mx_x) + 1, v2 = 2 * ((t >> 3) * TH_TH + e->mx_y) + 1;
        uint8_t kind;
        if (e->fire >= c->fire_min) kind = 'F';
        else if (e->band >= c->warm_min && e->band <= c->warm_max) kind = 'T';
        else continue;
        if (kind == 'T' && !(e->mx >= TL_C(0) && tl_to_c(e->mx) <= 45)) {
            u2 = 2 * ((t & 7) * TH_TW) + TH_TW;      // hottest pixel isn't the person: tile centre
            v2 = 2 * ((t >> 3) * TH_TH) + TH_TH;
        }
        u2 -= c->th_du2;                         // the boresight: where geometry puts it
        v2 -= c->th_dv2;
        int32_t lat, lon;
        if (!geo_project(p, &c->th, u2, v2, &lat, &lon)) { s->n_nofix++; continue; }
        s->n_hits++;
        if (kind == 'T' && !vote && !s->dark) continue;   // by day, warm ground: not a person
        if (kind == 'T' && vote) {
            s->spot[s->spot_w].lat = lat;
            s->spot[s->spot_w].lon = lon;
            s->spot[s->spot_w].ms = now_ms;
            s->spot[s->spot_w].live = 1;
            s->spot_w = (uint8_t)((s->spot_w + 1) % SAR_SPOTS);
        }
        sar_hit(s, c, kind, lat, lon, kind == 'F' ? 100 : 50, (int16_t)tl_to_c(e->mx), stamp, now_ms,
                c->pts_t);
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
    sar_hit(s, c, 'V', lat, lon, (uint8_t)(cnt * 100 / 16), 0, stamp, now_ms, 0);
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
    uint8_t k = f->alerted == 2 ? 'H' : f->kind;
    *o++ = (char)k;
    o = put_u(o, f->id, 0);
    *o++ = ' ';
    o = put_deg(o, f->lat);
    *o++ = ' ';
    o = put_deg(o, f->lon);
    *o++ = ' ';
    if (k == 'F' || k == 'T' || k == 'H') {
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

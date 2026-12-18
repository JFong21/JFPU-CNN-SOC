// People counting for the smart camera: a small multi-object tracker over the decoded boxes
// (fw/boxes.h) and a counting line. A track that goes from one side of the line to the other
// is one crossing, "in" or "out" by direction. Integer only, no MMIO, so fw/test_counter.py
// compiles it on the PC and checks it against host/people_counter.py, step for step.
//
// Tracking: each box's centre (in half pixels) is matched to the nearest live track, greedily,
// closest pair first, within CNT_GATE pixels. A track that goes unmatched for more than
// CNT_MISS frames is dropped; a box left over starts a new track with a fresh id.
//
// The line runs from A (ax, ay) to B (bx, by) in frame pixels (160x120). A point's side is the
// sign of the cross product (B - A) x (P - A), with a dead band of CNT_BAND pixels either side
// of the line: inside it a track keeps the side it had, so a person standing on the line
// doesn't count over and over. Positive side to negative side is "in". With the frame's y
// pointing down, that's left to right across a line drawn top to bottom, and bottom to top
// across a line drawn left to right. Swap A and B to flip it.
#pragma once
#include <stdint.h>
#include "boxes.h"

#define CNT_TRACKS 8                     // at least BOX_MAX, so every box can have a track
#define CNT_GATE   24                    // pixels a centre may move between frames
#define CNT_MISS   4                     // frames a track survives without a box
#define CNT_BAND   6                     // dead band either side of the line, pixels (box jitter)
#define CNT_EV_MAX CNT_TRACKS            // crossings one frame can produce

#define CNT_IN  1
#define CNT_OUT 2

typedef struct {
    uint16_t id;                         // 0 = free slot
    int16_t  cx, cy;                     // centre, half pixels (x0 + x1, y0 + y1)
    int8_t   side;                       // last side outside the dead band: 1, -1, 0 = not yet
    uint8_t  miss;                       // frames since last matched
} cnt_track_t;

typedef struct { uint16_t id; uint8_t dir; } cnt_event_t;

typedef struct {
    cnt_track_t t[CNT_TRACKS];
    uint16_t next_id;
    uint8_t  ax, ay, bx, by;             // the line; A == B means no line
    int32_t  thr;                        // dead band in cross-product units
    uint32_t n_in, n_out;
    uint32_t n_ev;                       // this frame's crossings, in ev[]
    cnt_event_t ev[CNT_EV_MAX];
} counter_t;

static uint32_t cnt_isqrt(uint32_t v) {  // floor(sqrt(v)), bit by bit: no multiply needed
    uint32_t r = 0, b = 1u << 30;
    while (b > v) b >>= 2;
    while (b) {
        if (v >= r + b) { v -= r + b; r = (r >> 1) + b; } else r >>= 1;
        b >>= 2;
    }
    return r;
}

static int cnt_line_on(const counter_t *c) { return c->ax != c->bx || c->ay != c->by; }

// A new line: every track forgets its side, so moving the line never counts anyone by itself
static void counter_set_line(counter_t *c, int ax, int ay, int bx, int by) {
    c->ax = (uint8_t)box_clamp(ax, BOX_FRAME_W - 1); c->ay = (uint8_t)box_clamp(ay, BOX_FRAME_H - 1);
    c->bx = (uint8_t)box_clamp(bx, BOX_FRAME_W - 1); c->by = (uint8_t)box_clamp(by, BOX_FRAME_H - 1);
    int dx = c->bx - c->ax, dy = c->by - c->ay;
    // cross product with the centre in half pixels is 2 * |AB| * distance in pixels
    c->thr = 2 * CNT_BAND * (int32_t)cnt_isqrt((uint32_t)(dx * dx + dy * dy));
    for (int i = 0; i < CNT_TRACKS; i++) c->t[i].side = 0;
}

static void counter_init(counter_t *c) {
    for (int i = 0; i < CNT_TRACKS; i++) { c->t[i].id = 0; c->t[i].side = 0; c->t[i].miss = 0; }
    c->next_id = 1;
    c->n_in = c->n_out = c->n_ev = 0;
    counter_set_line(c, 0, 0, 0, 0);
}

static int cnt_side(const counter_t *c, int cx, int cy) {
    if (!cnt_line_on(c)) return 0;
    int32_t s = (int32_t)(c->bx - c->ax) * (cy - 2 * c->ay) - (int32_t)(c->by - c->ay) * (cx - 2 * c->ax);
    return s > c->thr ? 1 : s < -c->thr ? -1 : 0;
}

static uint32_t counter_tracks(const counter_t *c) {
    uint32_t n = 0;
    for (int i = 0; i < CNT_TRACKS; i++) n += c->t[i].id != 0;
    return n;
}

// One frame's boxes. Crossings land in c->ev[0 .. c->n_ev) and in the running totals.
static void counter_update(counter_t *c, const box_t *b, int n) {
    enum { GATE2 = (2 * CNT_GATE) * (2 * CNT_GATE) };
    int cx[BOX_MAX], cy[BOX_MAX];
    uint8_t det_used[BOX_MAX], trk_used[CNT_TRACKS];
    if (n > BOX_MAX) n = BOX_MAX;
    for (int d = 0; d < n; d++) { cx[d] = b[d].x0 + b[d].x1; cy[d] = b[d].y0 + b[d].y1; det_used[d] = 0; }
    for (int i = 0; i < CNT_TRACKS; i++) trk_used[i] = 0;
    c->n_ev = 0;

    // greedy matching, closest pair first; ties go to the lower track, then the lower box
    for (;;) {
        int32_t best = GATE2 + 1;
        int bt = -1, bd = -1;
        for (int i = 0; i < CNT_TRACKS; i++) {
            if (!c->t[i].id || trk_used[i]) continue;
            for (int d = 0; d < n; d++) {
                if (det_used[d]) continue;
                int32_t ex = cx[d] - c->t[i].cx, ey = cy[d] - c->t[i].cy;
                int32_t d2 = ex * ex + ey * ey;
                if (d2 < best) { best = d2; bt = i; bd = d; }
            }
        }
        if (bt < 0) break;
        trk_used[bt] = 1; det_used[bd] = 1;
        cnt_track_t *t = &c->t[bt];
        t->cx = (int16_t)cx[bd]; t->cy = (int16_t)cy[bd]; t->miss = 0;
        int s = cnt_side(c, t->cx, t->cy);
        if (s) {
            if (t->side && s != t->side && c->n_ev < CNT_EV_MAX) {
                uint8_t dir = t->side > 0 ? CNT_IN : CNT_OUT;
                if (dir == CNT_IN) c->n_in++; else c->n_out++;
                c->ev[c->n_ev].id = t->id; c->ev[c->n_ev].dir = dir; c->n_ev++;
            }
            t->side = (int8_t)s;
        }
    }
    // tracks nobody matched age, and go once they've been missing too long
    for (int i = 0; i < CNT_TRACKS; i++)
        if (c->t[i].id && !trk_used[i] && ++c->t[i].miss > CNT_MISS) c->t[i].id = 0;
    // boxes nobody matched start tracks, in box order, in the lowest free slots
    for (int d = 0; d < n; d++) {
        if (det_used[d]) continue;
        for (int i = 0; i < CNT_TRACKS; i++) {
            if (c->t[i].id) continue;
            cnt_track_t *t = &c->t[i];
            t->id = c->next_id;
            c->next_id = c->next_id == 0xFFFF ? 1 : c->next_id + 1;
            t->cx = (int16_t)cx[d]; t->cy = (int16_t)cy[d]; t->miss = 0;
            t->side = (int8_t)cnt_side(c, t->cx, t->cy);
            break;
        }
    }
}

static void counter_reset_counts(counter_t *c) { c->n_in = c->n_out = 0; }
static uint32_t counter_occupancy(const counter_t *c) { return c->n_in > c->n_out ? c->n_in - c->n_out : 0; }

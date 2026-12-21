// On-board box decoding for the person detector: the 400-byte grid -> up to BOX_MAX boxes in
// frame pixels, after non-max suppression. Integer only, table driven (fw/det_boxes.h), and bit
// for bit ml/det_netdef.py decode_int; fw/test_boxes.py checks the two against each other on the
// PC. No MMIO here: the caller copies the grid out of the act buffer first.
#pragma once
#include <stdint.h>
#ifndef BOX_TABLES_H
#define BOX_TABLES_H "det_boxes.h"     // fw/sar.c uses the drone's det_aerial_boxes.h
#endif
#include BOX_TABLES_H

#ifndef GRID_W
#define GRID_W 10
#define GRID_H 8
#endif
#define BOX_FRAME_W 160
#define BOX_FRAME_H 120

typedef struct { uint8_t score, x0, y0, x1, y1; } box_t;   // x1, y1 one past the box (clamped)

static int box_clamp(int v, int hi) { return v < 0 ? 0 : v > hi ? hi : v; }
// field by field: a struct assignment would call memcpy, which this firmware has no libc for
static void box_set(box_t *d, const box_t *s) {
    d->score = s->score; d->x0 = s->x0; d->y0 = s->y0; d->x1 = s->x1; d->y1 = s->y1;
}

// g: int8 [5][GRID_H][GRID_W], channel-planar as the accelerator writes it
static int decode_boxes(const int8_t *g, box_t *out) {
    enum { CELLS = GRID_W * GRID_H };
    box_t cand[CELLS];
    int n = 0;
    for (int y = 0, i = 0; y < GRID_H; y++) {
        for (int x = 0; x < GRID_W; x++, i++) {
            if (g[i] < BOX_OBJ_Q) continue;
            int cx = x * BOX_CELL_W + BOX_DX[g[CELLS + i] + 128];
            int cy = y * BOX_CELL_H + BOX_DY[g[2 * CELLS + i] + 128];
            int w = BOX_BW[g[3 * CELLS + i] + 128], h = BOX_BH[g[4 * CELLS + i] + 128];
            int x0 = cx - (w >> 1), y0 = cy - (h >> 1);
            box_t b = {BOX_SCORE[g[i] + 128],
                       (uint8_t)box_clamp(x0, BOX_FRAME_W - 1), (uint8_t)box_clamp(y0, BOX_FRAME_H - 1),
                       (uint8_t)box_clamp(x0 + w, BOX_FRAME_W - 1), (uint8_t)box_clamp(y0 + h, BOX_FRAME_H - 1)};
            // insertion sort by score, best first; equal scores keep grid order
            int j = n++;
            while (j > 0 && cand[j - 1].score < b.score) { box_set(&cand[j], &cand[j - 1]); j--; }
            box_set(&cand[j], &b);
        }
    }
    int k = 0;
    for (int c = 0; c < n && k < BOX_MAX; c++) {
        const box_t *b = &cand[c];
        int ok = 1;
        for (int j = 0; j < k && ok; j++) {
            const box_t *o = &out[j];
            int iw = (b->x1 < o->x1 ? b->x1 : o->x1) - (b->x0 > o->x0 ? b->x0 : o->x0);
            int ih = (b->y1 < o->y1 ? b->y1 : o->y1) - (b->y0 > o->y0 ? b->y0 : o->y0);
            int inter = (iw > 0 && ih > 0) ? iw * ih : 0;
            int uni = (b->x1 - b->x0) * (b->y1 - b->y0) + (o->x1 - o->x0) * (o->y1 - o->y0) - inter;
            if (uni > 0 && inter * 100 >= BOX_IOU_PCT * uni) ok = 0;
        }
        if (ok) box_set(&out[k++], b);
    }
    return k;
}

#!/usr/bin/env python3
"""fw/boxes.h, compiled for the PC, against ml/det_netdef.py decode_int on random and real grids:
every box must match exactly. Also reports how often the integer decode agrees with the float
one (det_netdef.decode at the same confidence and IoU): rounding moves edges by a pixel, and
on grids crowded with overlapping boxes that can flip an NMS decision, so only grids with at
most 3 candidate cells are scored.

    python3 fw/test_boxes.py [-n 20000] [--seed 1] [--set aerial]

--set aerial checks the drone's tables (fw/det_aerial_boxes.h, mem/det_aerial/meta.json) instead.
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'ml'))
import det_netdef as nd  # noqa: E402

HARNESS = r'''
#include <stdio.h>
#include "boxes.h"
int main(void) {
    int8_t g[400];
    int c;
    for (;;) {
        for (int i = 0; i < 400; i++) { if (scanf("%d", &c) != 1) return 0; g[i] = (int8_t)c; }
        box_t b[BOX_MAX];
        int n = decode_boxes(g, b);
        printf("%d", n);
        for (int i = 0; i < n; i++) printf(" %d %d %d %d %d", b[i].score, b[i].x0, b[i].y0, b[i].x1, b[i].y1);
        printf("\n");
    }
}
'''


def grids(rng, n, tag='det', obj_q=-4):
    """random grids biased toward boxes: many cells over the threshold, overlapping boxes,
    the int8 extremes, plus the golden frame's real grid"""
    out = []
    gold = os.path.join(ROOT, 'golden', f'{tag}_golden.npz')
    if os.path.exists(gold):
        d = np.load(gold)
        k = sorted(d.files)[-1]
        out.append(np.asarray(d[k]).reshape(-1)[:400].astype(np.int64))
    for i in range(n):
        g = rng.integers(-128, 128, 400)
        p = [0.02, 0.03, 0.1, 0.4, 0.9][i % 5]
        obj = np.where(rng.random(80) < p, rng.integers(obj_q - 2, 128, 80), rng.integers(-128, obj_q, 80))
        g[:80] = obj
        if i % 7 == 0:
            g[80:] = rng.choice([-128, 127, 0, -1], 320)
        if i % 6 == 0:                               # equal scores: ties keep grid order
            g[:80] = np.where(g[:80] >= obj_q, 40, g[:80])
        out.append(g)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-n', type=int, default=20000)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--set', default='', help="weight set: '' the ground detector, 'aerial' the drone's")
    a = ap.parse_args()
    tag = f'det_{a.set}' if a.set else 'det'
    meta = json.load(open(os.path.join(ROOT, 'mem', tag, 'meta.json')))
    s_out, conf = meta['s_out'], meta.get('box_conf', nd.BOX_CONF)
    t = nd.box_tables(s_out, conf)
    with tempfile.TemporaryDirectory() as td:
        src, exe = os.path.join(td, 'h.c'), os.path.join(td, 'h')
        open(src, 'w').write(HARNESS)
        subprocess.run(['gcc', '-O2', '-Wall', '-Wextra', '-Werror', '-I', HERE, f'-DBOX_TABLES_H="{tag}_boxes.h"',
                        src, '-o', exe], check=True)
        gs = grids(np.random.default_rng(a.seed), a.n, tag, t['OBJ_Q'])
        inp = '\n'.join(' '.join(str(int(v)) for v in g) for g in gs) + '\n'
        res = subprocess.run([exe], input=inp, capture_output=True, text=True, check=True).stdout.split('\n')
    bad, nboxes, agree, total_f = 0, 0, 0, 0
    for g, line in zip(gs, res):
        v = [int(x) for x in line.split()]
        got = [tuple(v[1 + 5 * i:6 + 5 * i]) for i in range(v[0])]
        want = decode_int(g, t)
        if got != want:
            bad += 1
            if bad <= 3:
                print('MISMATCH', got, want)
        nboxes += len(want)
        # integer vs float decode: a float box with an integer box within 1.5 pixels on every edge
        if (np.asarray(g[:80]) >= t['OBJ_Q']).sum() > 3:
            continue                                 # only sparse grids: real frames have few people
        fl = nd.decode(g, s_out, conf=conf, iou=nd.BOX_IOU_PCT / 100)[:nd.BOX_MAX]
        total_f += len(fl)
        for f in fl:
            fb = (0, min(max(f[1] * 160, 0), 159), min(max(f[2] * 120, 0), 119),
                  min(max(f[3] * 160, 0), 159), min(max(f[4] * 120, 0), 119))   # clamped like the board's
            if any(max(abs(fb[j] - w[j]) for j in range(1, 5)) <= 1.5 for w in want):
                agree += 1
    print(f'{len(gs)} grids, {nboxes} boxes: {bad} mismatches against decode_int. Sparse grids (<= 3 '
          f'candidates): float decode boxes with an integer box within 1.5 px: {agree}/{total_f}')
    sys.exit(1 if bad else 0)


decode_int = nd.decode_int

if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Integer-model accuracy on the aerial test sets (aerial_prep.py), for any det_qparams file.

  python ml/aerial_eval.py                                     # ground and aerial weights side by side
  python ml/aerial_eval.py --q ml/build/det_qparams.npz --sheet out.jpg

Runs the exact integer pipeline (det_quant.int_head, bit-equal to intmodel.py and the hardware)
and reports AP50 on test-dev windows at two ground scales: all people, and people at least 6 and
10 detector pixels tall (smaller people are dropped from those scores' ground truth, as in
det_eval.py). AP50 uses the float decode down to confidence 0.01; everything else uses the
firmware's own decode (decode_int: integer tables, at most BOX_MAX boxes), at the set's firmware
confidence (meta.json box_conf, or BOX_CONF) and at COMMON for a like-for-like comparison.

AP50 needs a box that overlaps the person by IoU 0.5, which for a person 6 px tall means edges
within a pixel or so. A search drone only needs to know where someone is: fw/sarcore.h geotags
the box centre. So this also reports "finds" (see finds()): a detection whose centre lands within
FIND_PAD px of a person's box finds that person, one person per detection; a detection whose
centre is near nobody is a false alarm.
"""
import argparse
import os

import numpy as np
import torch

import det_eval as de
import det_export as dx
import det_netdef as nd
import det_quant as dq
import det_train as dt

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
SETS = ('test_d2', 'test_d3')
SIZES = (6, 10)
COMMON = (0.15, 0.4)        # both weight sets are also scored at these, for a like-for-like comparison
FIND_PAD = 2                # px around a person's box that a detection's centre may land in


@torch.no_grad()
def detections(q, d, n=None):
    """-> float-decoded detections down to confidence 0.01 (for AP50), and the int8 grids"""
    for p in q:
        p['wt'] = torch.from_numpy(p['w'].astype(np.int64))
        p['bt'] = torch.from_numpy(p['b'].astype(np.int64))
    s = q[-1]['s_out']
    dets, grids = [], []
    for _, u in dt.val_batches(d, n=n):
        g = dq.int_head(u, q)
        grids.append(g.to(torch.int8).numpy())
        dets += dt.dets_from_head((g.double() * s).float())
    return dets, np.concatenate(grids)


def fw_dets(grids, s_out, conf):
    """what the firmware reports: det_netdef.decode_int (fw/boxes.h, bit-exact) with the tables
    for conf, at most BOX_MAX boxes, in frame units"""
    t = nd.box_tables(s_out, conf)
    sc = (255, nd.IMG_W, nd.IMG_H, nd.IMG_W, nd.IMG_H)
    return [[tuple(v / k for v, k in zip(b, sc)) for b in nd.decode_int(g, t)] for g in grids]


def finds(dets, gts, min_h=SIZES[0] / nd.IMG_H, pad=FIND_PAD, counted=None):
    """-> (precision, recall) of centre finds. Best score first, a detection finds the nearest
    person not found yet whose box (grown by pad px) holds its centre. A detection near people who
    are all found already is a duplicate: not a find, not a false alarm (fw/sarcore.h merges
    sightings of one place). A detection near nobody is a false alarm. Recall is over people at
    least min_h tall (and, if counted is given, with counted[k][j] true for image k's person j);
    finding anyone else counts for neither."""
    px, py = pad / nd.IMG_W, pad / nd.IMG_H
    tp = fp = hits = n = 0
    for k, (d, g) in enumerate(zip(dets, gts)):
        g = np.asarray(g, np.float64).reshape(-1, 4)
        big = g[:, 3] - g[:, 1] >= min_h
        if counted is not None:
            big &= np.asarray(counted[k], bool).reshape(-1)
        n += int(big.sum())
        found = np.zeros(len(g), bool)
        gc = (g[:, :2] + g[:, 2:]) / 2
        for t in sorted(d, key=lambda t: -t[0]):
            cx, cy = (t[1] + t[3]) / 2, (t[2] + t[4]) / 2
            near = (g[:, 0] - px <= cx) & (cx <= g[:, 2] + px) & (g[:, 1] - py <= cy) & (cy <= g[:, 3] + py)
            if not near.any():
                fp += 1
                continue
            hits += 1
            free = np.flatnonzero(near & ~found)
            if len(free):
                j = free[np.argmin(((gc[free] - (cx, cy)) ** 2).sum(1))]
                found[j] = True
                tp += int(big[j])
    return hits / max(hits + fp, 1), tp / max(n, 1)


def report(q, d, n=None, confs=(nd.BOX_CONF,)):
    dets, grids = detections(q, d, n)
    gts = dt.val_gts(d, n)
    r = dict(all=nd.ap50(dets, gts))
    for px in SIZES:
        r[f'>={px}px'] = de.scored(dets, gts, px / nd.IMG_H)
    for c in confs:
        r[c] = finds(fw_dets(grids, q[-1]['s_out'], c), gts)
    return r, dets, gts


def sheet(path, d, dets, gts, conf, n=24):
    import cv2
    cand = [i for i in range(len(gts)) if len(gts[i]) >= 2]
    idx = cand[::max(1, len(cand) // n)][:n]
    tiles = []
    for i in idx:
        im = cv2.cvtColor(cv2.resize(d.x[i].numpy(), (320, 240), interpolation=cv2.INTER_NEAREST), cv2.COLOR_RGB2BGR)
        for b in gts[i]:
            cv2.rectangle(im, (int(b[0] * 320), int(b[1] * 240)), (int(b[2] * 320), int(b[3] * 240)), (255, 160, 0), 1)
        for t in dets[i]:
            if t[0] >= conf:
                cv2.rectangle(im, (int(t[1] * 320), int(t[2] * 240)), (int(t[3] * 320), int(t[4] * 240)), (0, 255, 0), 2)
        tiles.append(im)
    cv2.imwrite(path, np.vstack([np.hstack(tiles[k:k + 6]) for k in range(0, len(tiles) - len(tiles) % 6, 6)]))


def conf_of(qpath):
    """the firmware's box confidence for a weight set: its meta.json box_conf, else BOX_CONF"""
    import json
    tag = os.path.basename(qpath).replace('_qparams.npz', '')
    meta = os.path.join(ROOT, 'mem', tag, 'meta.json')
    return json.load(open(meta)).get('box_conf', nd.BOX_CONF) if os.path.exists(meta) else nd.BOX_CONF


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cache', default='J:/cnn_soc/aerial_cache')
    ap.add_argument('--q', nargs='*', default=[os.path.join(ROOT, 'ml', 'build', 'det_qparams.npz'),
                                                os.path.join(ROOT, 'ml', 'build', 'det_aerial_qparams.npz')])
    ap.add_argument('-n', type=int, default=None, help='frames per test set, default all')
    ap.add_argument('--sheet', help='contact sheet of the last --q on test_d2 (blue truth, green detections)')
    a = ap.parse_args()
    for path in a.q:
        if not os.path.exists(path):
            print('missing', path)
            continue
        q = dx.load_q(path)
        conf = conf_of(path)
        confs = sorted({conf, *COMMON})
        for name in SETS:
            d = dt.Data(a.cache, name)
            r, dets, gts = report(q, d, a.n, confs)
            print(f'{os.path.basename(path)} {name} ({min(len(d), a.n or len(d))} frames): AP50 all {r["all"]:.3f}, '
                  + ', '.join(f'{k} {r[k]:.3f}' for k in r if isinstance(k, str) and k.startswith('>=')) +
                  f'; finds of people >= {SIZES[0]} px, precision/recall: '
                  + ', '.join(f'conf {c}{" (firmware)" if c == conf else ""} {r[c][0]:.2f}/{r[c][1]:.2f}' for c in confs),
                  flush=True)
            if a.sheet and name == SETS[0] and path == a.q[-1]:
                sheet(a.sheet, d, dets, gts, conf)

if __name__ == '__main__':
    main()

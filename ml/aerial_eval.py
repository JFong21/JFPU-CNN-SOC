#!/usr/bin/env python3
"""Integer-model accuracy on the aerial test sets (aerial_prep.py), for any det_qparams file.

  python ml/aerial_eval.py                                     # ground and aerial weights side by side
  python ml/aerial_eval.py --q ml/build/det_qparams.npz --sheet out.jpg

Runs the exact integer pipeline (det_quant.int_head, bit-equal to intmodel.py and the hardware)
and reports AP50 on test-dev windows at two ground scales: all people, and people at least 6 and
10 detector pixels tall (smaller people are dropped from those scores' ground truth, as in
det_eval.py). Precision and recall are at the firmware's confidence (meta.json box_conf, or BOX_CONF).

AP50 needs a box that overlaps the person by IoU 0.5, which for a person 6 px tall means edges
within a pixel or so. A search drone only needs to know where someone is: fw/sarcore.h geotags
the box centre. So this also reports the "find" rate: a person counts as found when a detection's
centre lands within FIND_PAD px of their box, and a detection counts as false when its centre is
near nobody (people of any size, so a find of a small person is never a false alarm).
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
FIND_PAD = 2                # px around a person's box that a detection's centre may land in


@torch.no_grad()
def detections(q, d, n=None):
    for p in q:
        p['wt'] = torch.from_numpy(p['w'].astype(np.int64))
        p['bt'] = torch.from_numpy(p['b'].astype(np.int64))
    s = q[-1]['s_out']
    dets = []
    for _, u in dt.val_batches(d, n=n):
        dets += dt.dets_from_head((dq.int_head(u, q).double() * s).float())
    return dets


def finds(dets, gts, conf, min_h=SIZES[0] / nd.IMG_H, pad=FIND_PAD):
    """-> (precision, recall) of centre finds at conf, recall over people >= min_h tall"""
    px, py = pad / nd.IMG_W, pad / nd.IMG_H
    tp = fp = n = 0
    for d, g in zip(dets, gts):
        g = np.asarray(g, np.float64).reshape(-1, 4)
        big = g[:, 3] - g[:, 1] >= min_h
        n += int(big.sum())
        found = np.zeros(len(g), bool)
        for t in d:
            if t[0] < conf:
                continue
            cx, cy = (t[1] + t[3]) / 2, (t[2] + t[4]) / 2
            near = (g[:, 0] - px <= cx) & (cx <= g[:, 2] + px) & (g[:, 1] - py <= cy) & (cy <= g[:, 3] + py)
            if near.any():
                found |= near
            else:
                fp += 1
        tp += int((found & big).sum())
    hits = sum(1 for d, g in zip(dets, gts) for t in d if t[0] >= conf) - fp
    return hits / max(hits + fp, 1), tp / max(n, 1)


def report(q, d, n=None, conf=nd.BOX_CONF):
    dets, gts = detections(q, d, n), dt.val_gts(d, n)
    r = dict(all=nd.ap50(dets, gts))
    for px in SIZES:
        r[f'>={px}px'] = de.scored(dets, gts, px / nd.IMG_H)
    r['P'], r['R'] = de.pr_at(dets, gts, SIZES[0] / nd.IMG_H, conf)
    r['fP'], r['fR'] = finds(dets, gts, conf)
    return r, dets, gts


def sheet(path, d, dets, gts, n=24):
    import cv2
    idx = [i for i in range(len(gts)) if len(gts[i]) >= 2][::97][:n]
    tiles = []
    for i in idx:
        im = cv2.cvtColor(cv2.resize(d.x[i].numpy(), (320, 240), interpolation=cv2.INTER_NEAREST), cv2.COLOR_RGB2BGR)
        for b in gts[i]:
            cv2.rectangle(im, (int(b[0] * 320), int(b[1] * 240)), (int(b[2] * 320), int(b[3] * 240)), (255, 160, 0), 1)
        for t in dets[i]:
            if t[0] >= nd.BOX_CONF:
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
        for name in SETS:
            d = dt.Data(a.cache, name)
            r, dets, gts = report(q, d, a.n, conf)
            print(f'{os.path.basename(path)} {name} ({min(len(d), a.n or len(d))} frames): AP50 all {r["all"]:.3f}, '
                  + ', '.join(f'{k} {r[k]:.3f}' for k in r if k.startswith('>=')) +
                  f'; conf {conf}, people >= {SIZES[0]} px: boxes precision {r["P"]:.2f} recall {r["R"]:.2f}, '
                  f'finds precision {r["fP"]:.2f} recall {r["fR"]:.2f}', flush=True)
            if a.sheet and name == SETS[0] and path == a.q[-1]:
                sheet(a.sheet, d, dets, gts)


if __name__ == '__main__':
    main()

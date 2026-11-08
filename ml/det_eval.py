#!/usr/bin/env python3
"""Integer-model accuracy by person size, plus a contact sheet of real detections.

  python ml/det_eval.py [--sheet out.jpg]

AP50 over every COCO person is dominated by people a few pixels tall at 160x120, so this also
reports AP50 for people at least 1/8 and 1/4 of the frame tall. Smaller people are removed from
those two scores' ground truth, and a detection matching one counts neither for nor against.
"""
import argparse

import numpy as np
import torch

import det_export as de
import det_netdef as nd
import det_quant as dq
import det_train as dt


def scored(dets, gts, min_h):
    """drop ground truth under min_h, and the detections that only match dropped people"""
    d_out, g_out = [], []
    for d, g in zip(dets, gts):
        big = [b for b in g if b[3] - b[1] >= min_h]
        small = [b for b in g if b[3] - b[1] < min_h]
        keep = []
        for det in d:
            hit_big = any(nd.box_iou(det, (0, *b)) >= 0.5 for b in big)
            hit_small = any(nd.box_iou(det, (0, *b)) >= 0.5 for b in small)
            if hit_big or not hit_small:
                keep.append(det)
        d_out.append(keep)
        g_out.append(big)
    return nd.ap50(d_out, g_out)


def pr_at(dets, gts, min_h, conf):
    """precision and recall at a confidence threshold, for people at least min_h tall"""
    tp = fp = n = 0
    for d, g in zip(dets, gts):
        big = [b for b in g if b[3] - b[1] >= min_h]
        small = [b for b in g if b[3] - b[1] < min_h]
        n += len(big)
        used = set()
        for det in sorted(d, key=lambda t: -t[0]):
            if det[0] < conf:
                continue
            best = max(((nd.box_iou(det, (0, *b)), j) for j, b in enumerate(big) if j not in used), default=(0, -1))
            if best[0] >= 0.5:
                used.add(best[1])
                tp += 1
            elif not any(nd.box_iou(det, (0, *b)) >= 0.5 for b in small):
                fp += 1
    return tp / max(tp + fp, 1), tp / max(n, 1)


@torch.no_grad()
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cache', default='J:/cnn_soc/det_cache')
    ap.add_argument('--sheet')
    ap.add_argument('-n', type=int, default=None)
    a = ap.parse_args()
    q = de.load_q()
    va = dt.Data(a.cache, 'val')
    for p in q:
        p['wt'] = torch.from_numpy(p['w'].astype(np.int64)).to(dt.DEV)
        p['bt'] = torch.from_numpy(p['b'].astype(np.int64)).to(dt.DEV)
    s = q[-1]['s_out']
    dets = []
    for _, u in dt.val_batches(va, n=a.n):
        dets += dt.dets_from_head((dq.int_head(u, q).double() * s).float())
    gts = dt.val_gts(va, a.n)
    print(f'integer AP50: all people {nd.ap50(dets, gts):.3f}, at least 1/8 frame tall {scored(dets, gts, 1 / 8):.3f}, '
          f'at least 1/4 {scored(dets, gts, 1 / 4):.3f}, at least 1/2 {scored(dets, gts, 1 / 2):.3f}')
    for c in (0.3, 0.5, 0.7):
        pr = pr_at(dets, gts, 1 / 4, c)
        print(f'  conf {c}: people at least 1/4 frame tall: precision {pr[0]:.2f} recall {pr[1]:.2f}')
    if a.sheet:
        import cv2
        idx = [i for i in range(len(gts)) if gts[i]][:40:2] + [i for i in range(len(gts)) if not gts[i]][:4]
        tiles = []
        for i in idx:
            im = cv2.cvtColor(cv2.resize(va.x[i].numpy(), (320, 240)), cv2.COLOR_RGB2BGR)
            for b in gts[i]:
                cv2.rectangle(im, (int(b[0] * 320), int(b[1] * 240)), (int(b[2] * 320), int(b[3] * 240)), (255, 160, 0), 1)
            for d in dets[i]:
                if d[0] >= 0.5:
                    cv2.rectangle(im, (int(d[1] * 320), int(d[2] * 240)), (int(d[3] * 320), int(d[4] * 240)), (0, 255, 0), 2)
            tiles.append(im)
        rows = [np.hstack(tiles[k:k + 6]) for k in range(0, len(tiles) - len(tiles) % 6, 6)]
        cv2.imwrite(a.sheet, np.vstack(rows))


if __name__ == '__main__':
    main()

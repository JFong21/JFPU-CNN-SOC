#!/usr/bin/env python3
"""How many people does the drone's colour camera find from 40 m, without and with zoom?

  python ml/zoom_eval.py --visdrone J:/cnn_soc/visdrone [--alt 40] [--person 1.0]

The OV7670 on the drone sees 50 degrees across (fw/sar.c cfg). At altitude A, looking straight
down, its 160 pixels span 2 A tan 25 deg of ground: 37.3 m at 40 m, 23 cm per pixel. fw/sar.c's
zoom scan (fw/zoom.h) instead takes a window of the sensor's full 640x480 at 2x or 4x the
detail, 1/4 or 1/16 of the area per frame, and sweeps the windows across the view.

VisDrone photos have no altitude, so each photo's scale is set from its people: the median
person's box is taken to be PERSON metres tall on the ground (default 1.0 m: between a person
seen from straight above, ~0.6 m, and standing at 45 degrees, ~1.2 m; --person changes it). The
photo is then shrunk to the zoom's ground scale and cut into 160x120 frames that don't overlap,
the same ground for every zoom. Zoom 1 and 2 keep every other pixel of a sensor picture with
twice the detail (rtl/cam_dvp.sv DECIM), zoom 4 every pixel; all go through RGB565. Only test-dev photos whose median person is at least MIN_MED native pixels tall
are used, so even 4x zoom never needs a photo enlarged (it would invent detail the camera lacks).

VisDrone is mostly streets and squares, often crowded, and the detector gives one box per
16x15-pixel cell and at most 8 per frame, so crowds cap what any zoom can find. A search is for
someone on their own, so recall is also given for "lone" people: nobody else within LONE_M metres.

For each zoom it reports the share of people found in a frame (one person per detection, a
detection's centre within 2 px of their box, aerial_eval.finds) and the share of detections that
are real, with the firmware's own decode at the weight set's confidence.
"""
import argparse
import glob
import math
import os

import numpy as np
import torch
from PIL import Image

import aerial_eval as ae
import aerial_prep as ap_
import det_export as dx
import det_netdef as nd
import det_quant as dq

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
HFOV = 50.0                # the colour camera's field of view, degrees (fw/sar.c cfg.rgb)
MIN_MED = 18               # px: photos whose median person is smaller can't be shown at 4x zoom
MIN_PEOPLE = 3
ZOOMS = (1, 2, 4)
LONE_M = 3.0               # metres to the nearest other person for someone to count as alone


def gsd(alt, z):
    """metres of ground per detector pixel, straight down, at zoom z"""
    return 2 * alt * math.tan(math.radians(HFOV / 2)) / nd.IMG_W / z


def rgb565(f):
    """what survives the camera's RGB565 and rtl/cam_dvp.sv's widening, in 8 bits"""
    r, g, b = (f[..., k].astype(np.uint16) for k in range(3))
    r, g, b = r >> 3, g >> 2, b >> 3
    return np.stack([r << 3 | r >> 2, g << 2 | g >> 4, b << 3 | b >> 2], -1).astype(np.uint8)


def frames_of(im, boxes, d, lone, decim):
    """photo seen at d native pixels per detector pixel, cut into 160x120 frames that don't overlap
    (as the zoom scan's tiles don't; a frame past the photo's edge is filled with grey, so every
    zoom counts the same people)
    -> [(frame, boxes in frame units, lone flags)]

    The sensor's pixels average the scene (a BOX shrink). With DECIM (zoom 1 and 2) the sensor
    sees twice the detail and rtl/cam_dvp.sv keeps every other pixel and line of it."""
    h, w = im.shape[:2]
    k = 2 if decim else 1
    sm = np.array(Image.fromarray(im).resize((max(1, round(w * k / d)), max(1, round(h * k / d))), Image.BOX))
    sm = rgb565(sm[::k, ::k])
    bs = boxes * (sm.shape[1] / w)
    H, W = sm.shape[:2]
    out = []
    for y in range(0, H, nd.IMG_H):
        for x in range(0, W, nd.IMG_W):
            f = np.full((nd.IMG_H, nd.IMG_W, 3), ap_.GREY, np.uint8)
            c = sm[y:y + nd.IMG_H, x:x + nd.IMG_W]
            f[:c.shape[0], :c.shape[1]] = c
            g, li = [], []
            for (x0, y0, x1, y1), l1 in zip(bs, lone):
                cx, cy = (x0 + x1) / 2 - x, (y0 + y1) / 2 - y
                if 0 <= cx < nd.IMG_W and 0 <= cy < nd.IMG_H:
                    li.append(l1)
                    g.append((max(x0 - x, 0) / nd.IMG_W, max(y0 - y, 0) / nd.IMG_H,
                              min(x1 - x, nd.IMG_W) / nd.IMG_W, min(y1 - y, nd.IMG_H) / nd.IMG_H))
            out.append((f, g, li))
    return out


@torch.no_grad()
def grids_of(q, frames):
    u = torch.from_numpy(np.stack(frames)).permute(0, 3, 1, 2).contiguous()
    return dq.int_head(u, q).to(torch.int8).numpy()


def main():
    a = argparse.ArgumentParser()
    a.add_argument('--visdrone', default='J:/cnn_soc/visdrone')
    a.add_argument('--alt', type=float, default=40.0)
    a.add_argument('--person', type=float, default=1.0, help="metres: the median person's box height on the ground")
    a.add_argument('--q', nargs='*', default=[os.path.join(ROOT, 'ml', 'build', 'det_qparams.npz'),
                                              os.path.join(ROOT, 'ml', 'build', 'det_aerial_qparams.npz')])
    a.add_argument('-n', type=int, default=None, help='photos, default all that qualify')
    a = a.parse_args()
    photos = []
    for p in sorted(glob.glob(os.path.join(a.visdrone, 'VisDrone2019-DET-test-dev', 'images', '*.jpg'))):
        im, b = ap_.load(p)
        if len(b) >= MIN_PEOPLE and np.median(b[:, 3] - b[:, 1]) >= MIN_MED:
            photos.append((im, b))
            if a.n and len(photos) == a.n:
                break
    qs = [(os.path.basename(p), dx.load_q(p), ae.conf_of(p)) for p in a.q]
    for _, q, _ in qs:
        for p in q:
            p['wt'] = torch.from_numpy(p['w'].astype(np.int64))
            p['bt'] = torch.from_numpy(p['b'].astype(np.int64))
    print(f'{len(photos)} test-dev photos, {sum(len(b) for _, b in photos)} people; altitude {a.alt} m, '
          f'median person {a.person} m', flush=True)
    for z in ZOOMS:
        G = gsd(a.alt, z)
        res = {name: [[], [], []] for name, _, _ in qs}
        n_frames, sizes, n_lone = 0, [], 0
        for im, b in photos:
            g_native = a.person / np.median(b[:, 3] - b[:, 1])     # metres per native pixel
            c = (b[:, :2] + b[:, 2:]) / 2
            dist = np.sqrt(((c[:, None] - c[None]) ** 2).sum(-1)) + np.eye(len(c)) * 1e9
            lone = dist.min(1) * g_native >= LONE_M
            fr = frames_of(im, b, G / g_native, lone, decim=z < 4)
            if not fr:                                  # the photo is smaller than one frame here
                continue
            n_frames += len(fr)
            sizes += [(t[3] - t[1]) * nd.IMG_H for _, g, _ in fr for t in g]
            n_lone += sum(sum(l) for _, _, l in fr)
            for name, q, conf in qs:
                grids = grids_of(q, [f for f, _, _ in fr])
                res[name][0] += ae.fw_dets(grids, q[-1]['s_out'], conf)
                res[name][1] += [g for _, g, _ in fr]
                res[name][2] += [l for _, _, l in fr]
        print(f'zoom {z}: {G * 100:.1f} cm per pixel, {n_frames} frames, {len(sizes)} people in them, {np.median(sizes):.1f} px '
              f'tall (median), {n_lone} of them alone', flush=True)
        for name, _, conf in qs:
            P, R = ae.finds(res[name][0], res[name][1], min_h=0)
            _, RL = ae.finds(res[name][0], res[name][1], min_h=0, counted=res[name][2])
            print(f'  {name} (conf {conf}): people found {R * 100:.1f}%, people alone found {RL * 100:.1f}%, '
                  f'detections that are people {P * 100:.1f}%', flush=True)


if __name__ == '__main__':
    main()

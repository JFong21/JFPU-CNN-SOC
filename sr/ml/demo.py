#!/usr/bin/env python3
"""Demo pictures of what the board shows, from test-set photos the network never saw.

For each picture: a 320 x 240 crop of the original, shrunk to the board's 160 x 120 input (as
sr_send.py would send it), then
  <name>_screen.png   the VGA screen in layout 2 (split: bicubic left of the divider, network
                      right), exactly as the bit-exact model says the pins show it (12-bit colour)
  <name>_zoom.png     a 4x enlarged detail, luma only: input pixel-doubled | bicubic | network |
                      original, with each one's PSNR on the whole crop in the file's log line

  python3 demo.py [--out DIR]
"""
import argparse
import os
import sys

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
sys.path.insert(0, os.path.join(HERE, "..", "host"))
import sr_model as M  # noqa: E402
import srdata as D  # noqa: E402
from sr_send import rgb_to_ycc420  # noqa: E402

# (set, picture, top-left of the zoomed 80 x 60 detail inside the 320 x 240 crop)
PICS = [("Set14", "img_007", (120, 90)), ("Set14", "img_002", (120, 90)), ("Set14", "img_014", (120, 90)),
        ("Urban100", "img_004", (120, 90)), ("Urban100", "img_062", (120, 90)), ("BSD100", "img_012", (120, 90))]


def hr_crop(s, name):
    p = os.path.join(D.DATA, "test", s, "%s_SRF_2_HR.png" % name)
    im = np.asarray(Image.open(p).convert("RGB"))
    h, w = im.shape[:2]
    y0, x0 = (h - M.HH) // 2 & ~1, (w - M.HW) // 2 & ~1
    return im[y0:y0 + M.HH, x0:x0 + M.HW]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/mnt/project-files/sr/")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    params = M.load_params()
    for s, name, (zx, zy) in PICS:
        hr = hr_crop(s, name)
        lr_rgb = np.asarray(Image.fromarray(hr).resize((M.W, M.H), Image.BICUBIC))
        y, c = rgb_to_ycc420(lr_rgb)
        res = M.residual(y, params)
        scr = M.screen(y, c, res, 2, div=160)
        Image.fromarray((scr * 17).astype(np.uint8)).save(os.path.join(a.out, "%s_%s_screen.png" % (s, name)))
        hy = np.clip(np.round(0.299 * hr[..., 0] + 0.587 * hr[..., 1] + 0.114 * hr[..., 2]), 0, 255)
        near = M.bicubic(y, "nearest")
        bic = M.bicubic(y)
        net = np.clip(bic + res, 0, 255)
        tiles = []
        for t in (near, bic, net, hy):
            d = t[zy:zy + 60, zx:zx + 80].astype(np.uint8)
            tiles.append(np.kron(d, np.ones((4, 4), np.uint8)))
            tiles.append(np.full((240, 6), 255, np.uint8))
        Image.fromarray(np.hstack(tiles[:-1])).save(os.path.join(a.out, "%s_%s_zoom.png" % (s, name)))
        print("%-18s bicubic %.2f dB  network %.2f dB  (pixel-doubled %.2f)" % (
            s + " " + name, D.psnr(bic, hy), D.psnr(net, hy), D.psnr(near, hy)))


if __name__ == "__main__":
    main()

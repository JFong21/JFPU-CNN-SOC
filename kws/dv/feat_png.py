#!/usr/bin/env python3
"""Picture of what the board's feature front end made of the two test clips, from the samples
kws_io took in the SoC simulation (make kws-sim first): time left to right, band 0 (150 Hz) at
the bottom, 7.6 kHz at the top, 4 pixels a feature. -> docs/img/features.png"""
import os
import sys

import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import kwsmodel as K   # noqa: E402

S = 4


def panel(word):
    path = os.path.join(HERE, "build", "soc", word + ".audio")
    s = np.array([int(l, 16) for l in open(path) if l.strip()])
    f = K.features(np.where(s >= 32768, s - 65536, s)).astype(np.float64)
    v = np.clip((f - f.mean() + 30) / 200, 0, 1)
    rgb = np.stack([np.clip(1.5 * v, 0, 1), np.clip(2 * v - 0.6, 0, 1), np.clip(0.6 - v, 0, 1) * v * 2], -1)
    img = (rgb.transpose(1, 0, 2)[::-1] * 255).astype(np.uint8)
    im = Image.fromarray(img).resize((img.shape[1] * S, img.shape[0] * S), Image.NEAREST)
    out = Image.new("RGB", (im.width, im.height + 18), "white")
    out.paste(im, (0, 18))
    ImageDraw.Draw(out).text((4, 3), '"%s": %d rows of 24 bands (21 ms a row)' % (word, f.shape[0]), fill="black")
    return out


def main():
    ps = [panel(w) for w in ("yes", "stop")]
    w = sum(p.width for p in ps) + 10 * (len(ps) - 1)
    img = Image.new("RGB", (w, max(p.height for p in ps)), "white")
    x = 0
    for p in ps:
        img.paste(p, (x, 0))
        x += p.width + 10
    out = os.path.join(HERE, "..", "docs", "img", "features.png")
    img.save(out)
    print("wrote", out)


if __name__ == "__main__":
    main()

"""The demo's effects from the model: <dir>/effect_<n>.png (320 x 240) and a contact sheet
<dir>/effects.png, with each frame's clocks, threads active per instruction and frame rate.

    python3 gp_pictures.py <dir> [t]
"""
import os
import sys

import numpy as np
from PIL import Image

import gp_model
import gpc

NAMES = ["plasma", "Mandelbrot", "Julia set", "rings", "rotozoomer", "divergence map", "colour bars"]


def to_rgb(pic):
    return (np.stack([(pic >> 8) & 15, (pic >> 4) & 15, pic & 15], axis=-1) * 17).astype(np.uint8)


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "."
    t = int(sys.argv[2]) if len(sys.argv) > 2 else 200
    os.makedirs(out, exist_ok=True)
    here = os.path.dirname(os.path.abspath(__file__))
    _, im, cm, _ = gpc.compile_src(open(os.path.join(here, "..", "shaders", "demo.gsl")).read())
    sheet = Image.new("RGB", (960, 480))
    for sw in range(6):
        pic, st = gp_model.Gpu(im, cm).render(t=t, sw=sw)
        img = Image.fromarray(to_rgb(pic))
        img.save(os.path.join(out, "effect_%d.png" % sw))
        sheet.paste(img, ((sw % 3) * 320, (sw // 3) * 240))
        fps = 60 / max(1, -(-st["cycles"] // 1_666_667))
        print("%d %-15s %9d clocks  %5.2f threads/instr  %2d fps at 100 MHz" %
              (sw, NAMES[sw], st["cycles"], st["laneops"] / st["instrs"], fps))
    sheet.save(os.path.join(out, "effects.png"))


if __name__ == "__main__":
    main()

"""Turn the VGA frames the tests grabbed off the pins (dv/build/<test>/frame.txt) into PNGs.

  python3 dv/frame_png.py [test ...]      (make picture: the demo, docs/img/eng_demo.png)

Each pixel is the 12-bit RGB444 the pins carried, scaled to 8 bits a channel.
"""
import os
import sys

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "docs", "img")


def frame_to_png(txt, png):
    rows = [l.strip() for l in open(txt) if l.strip()]
    img = np.zeros((len(rows), len(rows[0]) // 3, 3), dtype=np.uint8)
    for y, r in enumerate(rows):
        v = np.array([int(r[i:i + 3], 16) for i in range(0, len(r), 3)])
        img[y] = np.stack([v >> 8, (v >> 4) & 15, v & 15], axis=1) * 17
    Image.fromarray(img).save(png)


def main(names):
    os.makedirs(OUT, exist_ok=True)
    for n in names:
        txt = os.path.join(HERE, "build", n, "frame.txt")
        if os.path.exists(txt):
            frame_to_png(txt, os.path.join(OUT, n + ".png"))
            print("wrote", os.path.join(OUT, n + ".png"))
        else:
            print("no frame for", n, "(run make test first)")


if __name__ == "__main__":
    main(sys.argv[1:] or ["eng_demo"])

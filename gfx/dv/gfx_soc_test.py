"""The 3D graphics demo on the whole SoC, checked pixel for pixel (make gfx-test, guide 39).

  python3 gfx/dv/gfx_soc_test.py <Vsoc_top of PROG=gfx> [frames]

Runs fw/gfx.c on the SoC model (the RV32IM core, the graphics unit in slot 8, the DDR2 bridge
and MIG model) with SW7..0 = frames, grabbing every VGA frame off the pins. Then builds the same
geometry code for the host (gfx/model/geom_host.c includes fw/gfx3d.h), renders its triangles
with gfx/model/gfxmodel.py and checks:
  - every VGA frame is black (before the first frame went on screen) or exactly the model's
    frame k, k never going back, every k shown: no tearing, no stale tile, no missing pixel
  - the unit's counters the firmware prints (triangles kept and dropped, pixels inside and
    written) equal the model's
  - no scanout underflow
Writes the frames as PNG beside the model's into gfx/dv/build/soc/.
"""
import glob
import os
import re
import subprocess
import sys

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "model"))
import gfxmodel as M      # noqa: E402

BG = 0x10A6               # fw/gfx.c BG_COLOUR


def host_frames(n, out):
    exe = os.path.join(out, "geom_host")
    subprocess.run(["cc", "-O2", "-I" + os.path.join(ROOT, "..", "fw"),
                    os.path.join(ROOT, "model", "geom_host.c"), "-o", exe], check=True)
    frames, cur = [], None
    for l in subprocess.run([exe, str(n)], check=True, capture_output=True, text=True).stdout.splitlines():
        if l.startswith("F"):
            cur = []
            frames.append(cur)
        else:
            cur += [int(x, 16) for x in l.split()]
    return frames


def model_frames(n, out):
    """The model's VGA frames and counters (kept, dropped, pixels in, written) for frames 0..n-1."""
    exp, stats = [], []
    for k, words in enumerate(host_frames(n, out)):
        counts = {}
        st = {"pix_in": 0, "pix_wr": 0}
        tris = M.setup_all(words, True, counts=counts)
        fb, _ = M.render(tris, BG, st)
        exp.append(M.scanout(fb))
        M.rgb444_to_png(exp[-1], os.path.join(out, "model%d.png" % k))
        stats.append((len(tris), len(words) // 9 - counts.get(M.OK, 0), st["pix_in"], st["pix_wr"]))
    return exp, stats


def check_frames(out, exp):
    """Every out/frame*.ppm is black (before the first frame went on screen) or exactly one of
    exp, in order, each shown. Returns the model frame each VGA frame showed (-1: black)."""
    n = len(exp)
    shown, seq = [], []
    files = sorted(glob.glob(os.path.join(out, "frame*.ppm")))
    assert files, "no VGA frames"
    for f in files:
        img = np.asarray(Image.open(f)) // 17
        Image.open(f).save(f[:-4] + ".png")
        if not img.any():
            assert not shown, "%s: black after frame %d was shown" % (f, shown[-1])
            seq.append(-1)
            continue
        match = [k for k in range(n) if np.array_equal(img, exp[k])]
        if not match:
            best = min(range(n), key=lambda k: int((img != exp[k]).any(2).sum()))
            bad = np.argwhere((img != exp[best]).any(2))
            raise AssertionError("%s matches no model frame: %d pixels differ from frame %d, first at "
                                 "(x %d, y %d)" % (f, len(bad), best, bad[0][1], bad[0][0]))
        k = match[0]
        assert not shown or k >= shown[-1], "%s: frame %d after frame %d" % (f, k, shown[-1])
        shown.append(k)
        seq.append(k)
    assert sorted(set(shown)) == list(range(n)), "frames shown: %s" % shown
    return seq


def main():
    sim = sys.argv[1]
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 3
    out = os.path.join(HERE, "build", "soc")
    os.makedirs(out, exist_ok=True)
    for f in glob.glob(os.path.join(out, "*.p?m")) + glob.glob(os.path.join(out, "*.png")):
        os.remove(f)
    r = subprocess.run([sim, "+sw=%d" % n, "+vga=" + out, "+cycles=60000000"],
                       capture_output=True, text=True)
    print(r.stdout)
    assert r.returncode == 0, "the SoC run failed"

    exp, stats = model_frames(n, out)
    lines = [l for l in r.stdout.splitlines() if l.startswith("frame")]
    assert len(lines) == n, lines
    for k, l in enumerate(lines):
        v = dict(re.findall(r"(\w+) (\d+)", l))
        got = (int(v["tris"]), int(v["dropped"]), int(v["pix_in"]), int(v["pix_wr"]))
        assert got == stats[k], "frame %d counters %s, model %s" % (k, got, stats[k])
        assert int(v["underflow"]) == 0, l
        assert "OVERFLOW" not in l, l
    seq = check_frames(out, exp)
    print("gfx-test PASS: %d VGA frames showed model frames %s (-1 = black), all pixel-exact" % (len(seq), seq))


if __name__ == "__main__":
    main()

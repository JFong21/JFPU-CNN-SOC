"""Renders what the board's screen shows after a run (the model draws it pixel for pixel like the RTL,
dv/test_core.py checks that): 50,000 random bases, 3,000 simulated reads of 128 bases on both
strands, then one read with substitutions, an N and gaps.  python3 shot.py [out.png]"""
import os
import sys

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "dv"))
import dn_model as M  # noqa: E402
import dndv as V  # noqa: E402


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..", "..", "docs", "learn", "img", "83-screen.png")
    rng = np.random.default_rng(83)
    ref = V.random_ref(rng, 50_000)
    b = M.Board()
    for a in range(0, len(ref), 5600):
        b.apply(M.dg_write(a, M.pack(ref[a:a + 5600])))
    b.apply(M.dg_length(len(ref)))
    p = dict(M.DEF)
    for k in range(3000):
        # more reads from the middle: a made-up "amplified region" so the map has a shape
        s, _ = V.read_from(rng, ref[20_000:26_000] if k % 4 == 0 else ref, 128, sub=0.02, indel=0.005,
                           rev=bool(rng.integers(0, 2)))
        b.apply(M.dg_query(dict(qs=s, p=p, id=k, fwd=True, rev=True, align=False)))
    st = 31_337
    q = list(ref[st:st + 120])
    q[10] = (q[10] + 1) % 4
    q[40] = 4
    del q[60:63]
    q[90:90] = [0, 2]
    q[100] = (q[100] + 2) % 4
    qs = "".join(M.LET[c] for c in M.revcomp(np.array(q, np.uint8)))
    r = b.apply(M.dg_query(dict(qs=qs, p=p, id=3000, fwd=True, rev=True)))
    print(M.cigar(r, len(qs)), r["score"], r["ref_start"])
    img = b.screen(cps=int(2 * 128 * 50_000 * 100e6 / (2 * (50_000 + 256) + 1500)), clocks=2 * (50_000 + 256) + 1700)
    rgb = np.stack([(img >> 8) & 15, (img >> 4) & 15, img & 15], -1).astype(np.uint8) * 17
    Image.fromarray(rgb).resize((1280, 960), Image.NEAREST).save(out)
    print(out)


if __name__ == "__main__":
    main()

"""Arithmetic blocks on their own: the bit-serial square root and the restoring divider.

    python3 -m pytest -q rtrace/dv/test_units.py
"""
import math
import os
import random
import subprocess

import rt_sim as S


def _exe():
    srcs = [os.path.join(S.RTL, "rt_prims.sv"), os.path.join(S.HERE, "tb", "rt_unit_tb.sv")]
    return S.build("rt_unit_tb", srcs, {}, "rt_unit_tb")


def test_isqrt_and_divider():
    rng = random.Random(11)
    qs = [0, 1, 2, 3, 4, (1 << 32) - 1, 1 << 31, (1 << 30) - 1]
    qs += [v * v for v in (1, 255, 256, 65535)] + [v * v - 1 for v in (2, 256, 65535)]
    qs += [rng.getrandbits(rng.randint(1, 32)) for _ in range(20000)]
    ds = [(0, 1), (1, 1), ((1 << 19) - 1, 1), (65536 << 16, 65536), (((1 << 19) - 1) * 131071, 131071),
          (5 << 16, 3), ((1 << 36) - 1, (1 << 17) + 1)]
    for _ in range(20000):
        den = rng.choice([rng.randint(1, 65536), rng.randint(1, 131071), rng.randint(1, 300)])
        q = rng.randint(0, (1 << 19) - 1)
        ds.append((q * den + rng.randint(0, den - 1), den))   # quotient below 2^19, as rt_plane checks
    lines = ["Q %x" % v for v in qs] + ["D %x %x" % d for d in ds]
    rng.shuffle(lines)
    d, out = S.run(_exe(), lines, "units")
    nq = nd = 0
    for o in out:
        if o[0] == "Q":
            x, r = int(o[1], 16), int(o[2], 16)
            assert r == math.isqrt(x), o
            nq += 1
        else:
            n, dd, q = int(o[1], 16), int(o[2], 16), int(o[3], 16)
            assert q == n // dd, o
            nd += 1
    assert nq == len(qs) and nd == len(ds)


def test_isqrt_every_sphere_input():
    """rt_sphere only ever asks for sqrt(disc << 12) with disc below 2^20: all 1,048,576 of them."""
    lines = ["Q %x" % (v << 12) for v in range(1 << 20)]
    d, out = S.run(_exe(), lines, "units_all")
    assert len(out) == 1 << 20
    for v, o in enumerate(out):
        assert int(o[1], 16) == v << 12 and int(o[2], 16) == math.isqrt(v << 12), o

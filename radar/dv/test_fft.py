"""rd_fft alone against rd_model.fft_sdf: both sizes the board uses (512 points 18 bits, the range
scaling; 128 points 25 bits), random data from small to full scale (saturating), whole blocks back
to back with and without gaps between samples.

    python3 -m pytest -q radar/dv/test_fft.py        (make -C radar units)
"""
import os

import numpy as np
import pytest

import rddv as V
from rddv import M, RTL, TB


def run(name, log2n, w, scale, blocks, gaps):
    exe = V.build("rd_fft_tb", [os.path.join(RTL, "rd_fft.sv"), os.path.join(TB, "rd_fft_tb.sv")],
                  params=dict(LOG2N=log2n, W=w, SCALE=scale), tag="%d_%d_%d" % (log2n, w, scale))
    d = os.path.join(V.BUILD, name)
    os.makedirs(d, exist_ok=True)
    n = 1 << log2n
    with open(os.path.join(d, "in.txt"), "w") as f:
        for re, im in blocks:
            for a, b in zip(re, im):
                f.write("%d %d\n" % (a, b))
        for _ in range(n):                       # a block of zeros pushes the last one out
            f.write("0 0\n")
    V.run(exe, name, ["+in=in.txt", "+out=out.txt", "+gaps=%d" % gaps])
    out = np.loadtxt(os.path.join(d, "out.txt"), dtype=np.int64).reshape(-1, 2)
    tw = M.TW_R if log2n == 9 else M.TW_D
    bad = 0
    for i, (re, im) in enumerate(blocks):
        er, ei = M.fft_sdf(np.array(re), np.array(im), w, scale, tw)
        got = out[i * n + n - 1:(i + 1) * n + n - 1]
        if not (np.array_equal(got[:, 0], er) and np.array_equal(got[:, 1], ei)):
            bad += 1
            k = int(np.nonzero((got[:, 0] != er) | (got[:, 1] != ei))[0][0])
            print("block %d: first difference at %d: %s vs %d %d" % (i, k, got[k], er[k], ei[k]))
    return bad


def blocks(rng, n, w, k):
    out = []
    for i in range(k):
        amp = [8, 300, 1 << (w - 4), 1 << (w - 1)][i % 4]
        re = np.clip(rng.normal(0, amp, n), -(1 << (w - 1)), (1 << (w - 1)) - 1).astype(np.int64)
        im = np.clip(rng.normal(0, amp, n), -(1 << (w - 1)), (1 << (w - 1)) - 1).astype(np.int64)
        if i % 5 == 4:                            # a pure tone at full scale
            t = np.arange(n)
            re = np.rint(((1 << (w - 1)) - 1) * np.cos(2 * np.pi * 17.25 * t / n)).astype(np.int64)
            im = np.rint(((1 << (w - 1)) - 1) * np.sin(2 * np.pi * 17.25 * t / n)).astype(np.int64)
        out.append((re, im))
    return out


@pytest.mark.parametrize("gaps", [0, 40])
def test_range_size(gaps):
    rng = np.random.default_rng(1 + gaps)
    assert run("fft512_g%d" % gaps, 9, M.WR, M.RSCALE, blocks(rng, 512, M.WR, 10), gaps) == 0


@pytest.mark.parametrize("gaps", [0, 40])
def test_doppler_size(gaps):
    rng = np.random.default_rng(2 + gaps)
    assert run("fft128_g%d" % gaps, 7, M.WD, M.DSCALE, blocks(rng, 128, M.WD, 20), gaps) == 0


def test_every_stage_halves():
    rng = np.random.default_rng(3)
    assert run("fft128_scaled", 7, 20, 0x7F, blocks(rng, 128, 20, 12), 10) == 0

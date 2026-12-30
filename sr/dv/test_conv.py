"""One convolution layer (rtl/sr_conv.sv) against the model's convolution + requant, with random
weights, random frames (with the extremes 0 and 255), random stalls on its input and output, two
or three frames back to back, and the layer shapes the engine uses plus odd ones (K 2, RQ 2, tiny
frames)."""
import os

import numpy as np
import pytest

import srdv as V

M = V.M

CASES = [  # name, CIN, COUT, K, RQ, LAST, W, H, pin, pout
    ("l1", 1, 16, 1, 4, 0, 12, 9, 100, 100),
    ("l2", 16, 16, 4, 1, 0, 12, 9, 100, 100),
    ("l4", 16, 4, 4, 1, 1, 12, 9, 100, 100),
    ("l2_stall", 16, 16, 4, 1, 0, 11, 7, 30, 20),
    ("l1_stall", 1, 16, 1, 4, 0, 9, 6, 50, 10),
    ("l4_stall", 16, 4, 4, 1, 1, 10, 8, 20, 60),
    ("k2rq2", 8, 8, 2, 2, 0, 7, 5, 60, 60),
    ("tiny", 4, 4, 4, 1, 1, 3, 3, 70, 40),
    ("wide", 16, 16, 4, 1, 0, 160, 4, 100, 100),
]


def run_case(name, cin, cout, k, rq, last, w, h, pin, pout, seed=1, nf=3):
    rng = np.random.default_rng(seed)
    d = os.path.join(V.BUILD, "conv_" + name)
    os.makedirs(d, exist_ok=True)
    wt = rng.integers(-127, 128, (cout, cin, 3, 3))
    b = rng.integers(-(1 << 18), 1 << 18, cout)
    m = rng.integers(1, 1 << 16, cout)
    sh = 22 if not last else 21
    p = dict(w=wt, b=b, m=m, sh=sh)
    ob = 9 if last else 8
    with open(os.path.join(d, "w.hex"), "w") as f:
        for v in M.rom_words(p, k):
            f.write("%x\n" % v)
    with open(os.path.join(d, "b.hex"), "w") as f:
        for v in b:
            f.write("%07x\n" % (int(v) & ((1 << 26) - 1)))
    with open(os.path.join(d, "m.hex"), "w") as f:
        for v in m:
            f.write("%04x\n" % int(v))
    frames = []
    for i in range(nf):
        x = rng.integers(0, 256, (cin, h, w))
        if i == 1:
            x[:, ::2] = 255
        if i == 2:
            x[:, :, ::3] = 0
        frames.append(x)
    with open(os.path.join(d, "in.hex"), "w") as f:
        for x in frames:
            for yy in range(h):
                for xx in range(w):
                    v = 0
                    for c in range(cin):
                        v |= int(x[c, yy, xx]) << (8 * c)
                    f.write("%x\n" % v)
    exe = V.build("sr_conv_tb", [os.path.join(V.RTL, "sr_ram.sv"), os.path.join(V.RTL, "sr_conv.sv"),
                                 os.path.join(V.TB, "sr_conv_tb.sv")],
                  params=dict(CIN=cin, COUT=cout, K=k, RQ=rq, LAST=last, W=w, H=h, SH=sh,
                              WFILE=os.path.join(d, "w.hex"), BFILE=os.path.join(d, "b.hex"),
                              MFILE=os.path.join(d, "m.hex")), tag=name)
    V.run(exe, "conv_" + name, ["+in=in.hex", "+out=out.txt", "+nf=%d" % nf, "+pin=%d" % pin,
                                "+pout=%d" % pout, "+seed=%d" % seed])
    lines = open(os.path.join(d, "out.txt")).read().split()
    outs, cur = [], None
    for t in lines:
        if t == "F":
            cur = []
            outs.append(cur)
        elif t == "E":
            break
        elif cur is not None:
            cur.append(int(t, 16))
    assert len(outs) == nf
    for i, x in enumerate(frames):
        acc = M.conv3x3(x, wt, b)
        assert np.abs(acc).max() < (1 << 25)
        exp = M.requant(acc, m, sh, -256 if last else 0, 255)
        got = np.zeros_like(exp)
        assert len(outs[i]) == w * h, "frame %d: %d outputs" % (i, len(outs[i]))
        for n, v in enumerate(outs[i]):
            for c in range(cout):
                q = (v >> (ob * c)) & ((1 << ob) - 1)
                if last and q >= 256:
                    q -= 512
                got[c, n // w, n % w] = q
        diff = np.argwhere(got != exp)
        assert not len(diff), "frame %d: %d values differ, first %s hw %d model %d" % (
            i, len(diff), diff[0], got[tuple(diff[0])], exp[tuple(diff[0])])


@pytest.mark.parametrize("case", CASES, ids=[c[0] for c in CASES])
def test_conv(case):
    run_case(*case)

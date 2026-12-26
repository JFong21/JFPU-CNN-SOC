"""The firmware-only training step (fw/odl_sw.h, compiled for the PC by gcc with the address and
undefined-behaviour sanitizers) against learn/model/odl_ref.py: the same predictions, the same
probabilities every step, the same weights and biases at the end, on real features with the
shipped rates and on random corner cases (python3 -m pytest -q learn/dv/test_odl_c.py)."""
import os
import random
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(ROOT, "model"))
sys.path.insert(0, HERE)
import odl_ref as R  # noqa: E402
from test_odl import shipped, golden_feats, rand_case  # noqa: E402

EXE = os.path.join(HERE, "build", "odl_host")
SRC = [os.path.join(HERE, "odl_host.c"), os.path.join(REPO, "fw", "odl_sw.h")]


def build():
    if os.path.exists(EXE) and all(os.path.getmtime(EXE) > os.path.getmtime(s) for s in SRC):
        return
    os.makedirs(os.path.dirname(EXE), exist_ok=True)
    subprocess.run(["gcc", "-O2", "-Wall", "-Wextra", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", "-o", EXE, SRC[0]], check=True)


def run_c(W, B, X, Y, h, epochs):
    build()
    parts = [" ".join(str(v) for v in (h.KM, h.KS, h.LRM, h.LRS, h.BLRM, h.BLRS))]
    parts += [" ".join(str(int(v)) for v in W.reshape(-1)), " ".join(str(int(v)) for v in B),
              "%d %d" % (len(X), epochs)]
    for x, y in zip(X, Y):
        parts.append("%d " % int(y) + " ".join(str(int(v)) for v in x))
    out = subprocess.run([EXE], input="\n".join(parts) + "\n", capture_output=True, text=True,
                         check=True).stdout.split("\n")
    steps = [[int(v) for v in l.split()] for l in out[:len(X) * epochs]]
    rest = [int(v) for v in out[len(X) * epochs:] if v]
    return steps, np.array(rest[:4000]).reshape(10, 400), np.array(rest[4000:4010])


def check(W, B, X, Y, h, epochs):
    steps, Wc, Bc = run_c(W, B, X, Y, h, epochs)
    Wr, Br = W.copy(), B.copy()
    n = 0
    for _ in range(epochs):
        for x, y in zip(X, Y):
            acc, _ = R.forward(Wr, Br, x)
            p, _ = R.softmax_q15(acc, h)
            pred, _, _ = R.train_step(Wr, Br, x, int(y), h)
            assert steps[n] == [pred] + [int(v) for v in p], n
            n += 1
    assert (Wc == Wr).all() and (Bc == Br).all()


def test_real():
    W, B, h = shipped()
    X, Y, _ = golden_feats(10)
    Y = Y.copy()
    Y[2] = (Y[2] + 3) % 10
    check(W, B, X, Y, h, 4)


def test_random_corners():
    rnd = random.Random(11)
    for h, kw in [(R.Hyper(65535, 31, 65535, 0, 65535, 0), {}), (R.Hyper(65535, 0, 3000, 12, 3000, 12), {}),
                  (R.Hyper(0, 0, 1855, 16, 2853, 16), {}), (R.Hyper(52123, 26, 20000, 14, 40000, 10), dict(wmax=300)),
                  (R.Hyper(1, 31, 1, 31, 1, 31), dict(xmax=4))]:
        for _ in range(3):
            W, B, X, Y = rand_case(rnd, 5, **kw)
            check(W, B, X, Y, h, 2)

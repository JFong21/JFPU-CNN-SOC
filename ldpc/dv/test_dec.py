"""ld_dec on its own against the model (ldpc/dv/tb/ld_dec_tb.sv): every rate, noise from hopeless
to clean, iteration limits 1..64, codewords that converge and ones that don't.

    python3 -m pytest -q ldpc/dv/test_dec.py         (part of make -C ldpc units)
Checks every unloaded information block (decoded and channel hard decisions), the iterations
run and whether the stop rule fired, bit for bit against ld_model.decode().
"""
import os

import numpy as np
import pytest

import lddv as V
from lddv import C, M, RTL, TB

SRCS = [os.path.join(RTL, f) for f in ("ld_pkg.sv", "ld_rot.sv", "ld_dec.sv")] + [os.path.join(TB, "ld_dec_tb.sv")]


def run_jobs(name, jobs):
    """jobs: [(rate, maxit, q)] -> [(info (k,), raw (k,), iters, conv, cycles)]"""
    exe = V.build("ld_dec_tb", SRCS)
    d = os.path.join(V.BUILD, name)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "stim.txt"), "w") as f:
        for rate, maxit, q in jobs:
            f.write("%d %d\n%s\n" % (M.RATE_CODE[rate], maxit, V.hexcols(q)))
    V.run(exe, name, ["+in=stim.txt", "+out=out.txt"])
    out, blocks = [], {}
    for l in open(os.path.join(d, "out.txt")):
        t = l.split()
        if t[0] == "U":
            blocks[int(t[1])] = (V.bits_of_hex(t[2], C.Z), V.bits_of_hex(t[3], C.Z))
        else:
            kb = len(blocks)
            info = np.concatenate([blocks[c][0] for c in range(kb)])
            raw = np.concatenate([blocks[c][1] for c in range(kb)])
            out.append((info, raw, int(t[2]), int(t[3]) == 1, int(t[4])))
            blocks = {}
    assert len(out) == len(jobs)
    return out


def check(jobs, res):
    bad = []
    for i, ((rate, maxit, q), (info, raw, it, conv, cyc)) in enumerate(zip(jobs, res)):
        r = M.decode(q[None, :], rate, maxit)
        kk = C.k(rate)
        if len(info) != kk:
            bad.append("job %d: %d bits unloaded" % (i, len(info)))
            continue
        if (raw != (q[:kk] < 0)).any():
            bad.append("job %d: channel bits differ" % i)
        if (info != r["info"][0]).any() or it != r["iters"][0] or conv != r["conv"][0]:
            bad.append("job %d (%s, maxit %d): %d info bits differ, iters %d/%d conv %d/%d" % (
                i, rate, maxit, (info != r["info"][0]).sum(), it, r["iters"][0], conv, r["conv"][0]))
    assert not bad, "\n".join(bad[:10])


@pytest.mark.parametrize("rate", C.RATES)
def test_rate(rate):
    rng = np.random.default_rng(100 + M.RATE_CODE[rate])
    jobs = []
    base = {"1/2": 1.0, "2/3": 2.0, "3/4": 2.5, "5/6": 3.0}[rate]
    for eb in (base - 1.5, base, base + 0.5, base + 1.0, base + 3.0):
        _, _, q = V.noisy_codewords(rng, rate, 6, eb)
        for row in q:
            jobs.append((rate, M.MAXIT_DEF, row))
    check(jobs, run_jobs("dec_" + rate.replace("/", ""), jobs))


def test_maxit():
    """iteration limits 1, 2, 3, 7, 20, 64; a clean all-zero word (stops after one iteration);
    saturated inputs (every value +-7); random values (no codeword, never converges)"""
    rng = np.random.default_rng(7)
    jobs = []
    for maxit in (1, 2, 3, 7, 20, 64):
        rate = C.RATES[maxit % 4]
        _, _, q = V.noisy_codewords(rng, rate, 2, 1.5)
        jobs += [(rate, maxit, row) for row in q]
    jobs.append(("1/2", 12, np.full(C.N, 7)))
    jobs.append(("5/6", 12, np.full(C.N, M.LMAX)))
    _, cw, _ = V.noisy_codewords(rng, "3/4", 1, 9.0)
    jobs.append(("3/4", 5, np.where(cw[0] == 1, -M.LMAX, M.LMAX)))
    jobs.append(("2/3", 9, rng.integers(-M.LMAX, M.LMAX + 1, C.N)))
    jobs.append(("1/2", 4, np.zeros(C.N, np.int64)))
    check(jobs, run_jobs("dec_maxit", jobs))

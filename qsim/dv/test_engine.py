"""The state engine (rtl/qs_engine.sv) against the model bit for bit: random gates with controls
on every qubit count, resets, samples, the block-floating-point shift, the sums, the display bytes.

    python3 -m pytest -q qsim/dv/test_engine.py        (make -C qsim engine)
"""
import os

import numpy as np
import pytest

import qsdv as V
from qsdv import M, Q, BUILD, TB


def run_engine(name, items):
    """items: ("N", nq) ("R",) ("G", ins) ("S", thr) ("D", lo, cnt) ("V", lo, cnt)"""
    exe = V.build("qs_engine_tb", V.core_srcs() + [os.path.join(TB, "qs_engine_tb.sv")])
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "stim.txt"), "w") as f:
        for it in items:
            if it[0] == "G":
                i = it[1]
                f.write("G %d %d %d %s\n" % (i.t, i.cmask, i.cval, " ".join(str(x) for x in i.u)))
            else:
                f.write(" ".join(str(x) for x in it) + "\n")
    V.run(exe, name, ["+in=stim.txt", "+out=out.txt"])
    out = dict(X=[], M=[], P=[], A={}, V={})
    for l in open(os.path.join(d, "out.txt")):
        t = l.split()
        if t[0] == "X":
            out["X"].append(tuple(int(x) for x in t[1:]))
            out["M"].append([])
        elif t[0] == "M":
            out["M"][-1].append(int(t[2]))
        elif t[0] == "P":
            out["P"].append((int(t[1]), int(t[2])))
        elif t[0] == "A":
            out["A"][int(t[1])] = (int(t[2]), int(t[3]))
        elif t[0] == "V":
            out["V"][int(t[1])] = int(t[2])
    return out


def model_engine(items):
    sim = M.QSim(16)
    X, MM, P, A, Vd = [], [], [], {}, {}

    def rec():
        X.append((sim.T, sim.E, sim.s_pend, sim.n_sat))
        MM.append(list(sim.M))
    for it in items:
        if it[0] == "N":
            sim.nq = it[1]
        elif it[0] == "R":
            sim.reset()
            rec()
        elif it[0] == "G":
            sim.apply(it[1].t, it[1].u, it[1].cmask, it[1].cval)
            rec()
        elif it[0] == "S":
            P.append(sim.sample(it[1]))
        elif it[0] == "D":
            for i in range(it[1], it[1] + it[2]):
                A[i] = (int(sim.re[i]), int(sim.im[i]))
        elif it[0] == "V":
            for i in range(it[1], it[1] + it[2]):
                Vd[i] = int(sim.disp[i])
    return sim, X, MM, P, A, Vd


def check(name, items):
    got = run_engine(name, items)
    sim, X, MM, P, A, Vd = model_engine(items)
    assert [x[1:] for x in got["X"]] == X
    assert got["M"] == MM
    assert [p[0] for p in got["P"]] == P
    assert got["A"] == A
    assert got["V"] == Vd
    return got, sim


def random_items(rng, nq, n, samples=0):
    c = Q.random_circuit(rng, nq, n)
    items = [("N", nq), ("R",)]
    for i in c.ins:
        items.append(("G", i))
    return items


def test_engine_small():
    """2 qubits: H, CNOT (a Bell pair), a phase; every amplitude and display byte"""
    c = Q.Circuit().g(Q.H, 0).g(Q.X, 1, (0,)).g(Q.T, 1)
    items = [("N", 2), ("R",)] + [("G", i) for i in c.ins] + [("D", 0, 16), ("V", 0, 16)]
    got, sim = check("engine_small", items)
    assert abs(sim.amps()[0]) ** 2 == pytest.approx(0.5, abs=1e-4)


@pytest.mark.parametrize("nq", [1, 3, 4, 5, 8])
def test_engine_random(nq):
    """random gates; samples at every group's edge (the running sum just at and below a group's
    total: the crossing group is the next one, its first lane) and at random"""
    rng = np.random.default_rng(nq)
    items = random_items(rng, nq, 40)
    sim, *_ = model_engine(items)
    n = 1 << max(nq, 4)
    p = sim.re[:n] ** 2 + sim.im[:n] ** 2
    c = np.cumsum(p)
    thr = set()
    for g in range(min(n // 16, 16)):
        e = int(c[16 * g + 15])
        thr |= {e - 1, e}
    thr |= {int(x) for x in rng.integers(0, sim.T, 8)}
    items += [("S", x) for x in sorted(x for x in thr if 0 <= x < sim.T)]
    items += [("D", 0, n), ("V", 0, n)]
    check("engine_random_%d" % nq, items)


def test_engine_16():
    """all 16 qubits: gates on every target (t < 4 and t >= 4), samples across the range"""
    rng = np.random.default_rng(16)
    items = [("N", 16), ("R",)]
    for t in list(range(16)) + [15, 0, 7, 4, 3]:
        i = Q.random_circuit(rng, 16, 1).ins[0]
        i.t = t
        i.cmask &= ~(1 << t)
        i.cval &= i.cmask
        items.append(("G", i))
    sim, X, *_ = model_engine(items)
    T = sim.T
    for f in (0, 1, 0.25, 0.5, 0.999999):
        items.append(("S", min(T - 1, int(T * f))))
    items += [("D", 0, 300), ("D", 65536 - 300, 300), ("V", 0, 200), ("V", 40000, 200)]
    got, sim = check("engine_16", items)
    # pass time: groups + a fixed tail
    assert all(x[0] == got["X"][1][0] for x in got["X"][1:]), [x[0] for x in got["X"]]

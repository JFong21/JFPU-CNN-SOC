"""The controller + engine (rtl/qs_core.sv) against the model bit for bit, through the command
port: programs with gates, controls, measurements, resets and conditions on the classical bits,
runs, shots, the counters, the marginals.

    python3 -m pytest -q qsim/dv/test_core.py        (make -C qsim test)
"""
import os

import numpy as np
import pytest

import qsdv as V
from qsdv import M, Q, BUILD, TB


def run_core(name, items):
    exe = V.build("qs_core_tb", V.core_srcs() + [os.path.join(TB, "qs_core_tb.sv")])
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "stim.txt"), "w") as f:
        for it in items:
            if it[0] == "L":
                for k, i in enumerate(it[2]):
                    f.write("L %d %d %d %d %d %d %d %d %s\n" % (it[1] + k, i.op, i.t, i.cbit, i.cmask, i.cval,
                                                             i.ccmask, i.ccval, " ".join(str(x) for x in i.u)))
            else:
                f.write(" ".join(str(x) for x in it) + "\n")
    V.run(exe, name, ["+in=stim.txt", "+out=out.txt"])
    out = dict(Q=[], A={}, B={})
    for l in open(os.path.join(d, "out.txt")):
        t = l.split()
        if t[0] == "Q":
            out["Q"].append(dict(w=[int(x) for x in t[1:]], M=[]))
        elif t[0] == "T":
            out["Q"][-1]["T"] = int(t[1])
        elif t[0] == "M":
            out["Q"][-1]["M"].append(int(t[2]))
        elif t[0] == "A":
            out["A"][int(t[1])] = (int(t[2]), int(t[3]))
        elif t[0] == "B":
            out["B"][int(t[1])] = int(t[2])
    return out


def model_core(items):
    sim = M.QSim()
    Qs, A, B = [], {}, {}
    for it in items:
        if it[0] == "L":
            sim.load(it[1], it[2])
        elif it[0] == "N":
            sim.set_nq(it[1])
        elif it[0] == "Z":
            sim.zero()
        elif it[0] == "E":
            sim.rng = M.seed_state(it[1])
        elif it[0] == "R":
            sim.run(it[1], it[2])
        elif it[0] == "H":
            sim.shots(it[1])
        elif it[0] == "A":
            for i in range(it[1], it[1] + it[2]):
                A[i] = (int(sim.re[i]), int(sim.im[i]))
        elif it[0] == "B":
            for i in range(it[1], it[1] + it[2]):
                B[i] = sim.shotbuf[i]
        elif it[0] == "Q":
            Qs.append(dict(n_ins=sim.n_ins, n_pass=sim.n_pass, creg=sim.creg, E=sim.E, s=sim.s_pend,
                           sat=sim.n_sat, rng=sim.rng, nq=sim.nq, T=sim.T, M=list(sim.M)))
    return sim, Qs, A, B


def s32(v):
    return v - (1 << 32) if v >= 1 << 31 else v


def check(name, items):
    got = run_core(name, items)
    sim, Qs, A, B = model_core(items)
    assert len(got["Q"]) == len(Qs)
    for g, m in zip(got["Q"], Qs):
        w = g["w"]
        assert (w[0], w[1], w[4], s32(w[5]), s32(w[6]), w[13], w[15]) == \
            (m["n_ins"], m["n_pass"], m["creg"], m["E"], m["s"], m["sat"], m["rng"])
        assert (w[3] >> 8) & 31 == m["nq"] and w[3] & 1 == 0
        assert g["T"] == m["T"] and g["M"] == m["M"]
    assert got["A"] == A
    assert got["B"] == B
    return got, sim


def prog_items(c, nq, a=0, shots=0, amps=True):
    items = [("N", nq), ("L", a, c.ins), ("R", a, len(c.ins), 0), ("Q",)]
    if shots:
        items += [("H", shots), ("B", 0, shots), ("Q",)]
    if amps:
        items.append(("A", 0, 1 << max(nq, 4)))
    return items


def test_core_bell_teleport():
    """a Bell pair measured; teleportation (measurements, gates conditioned on the cbits)"""
    c = Q.parse(open(os.path.join(V.ROOT, "examples", "teleport.qasm")).read())
    items = [("E", 12345)] + prog_items(c, 3, shots=64)
    for seed in (1, 2, 3, 99):
        items += [("E", seed), ("Z",), ("R", 0, len(c.ins), 0), ("Q",), ("A", 0, 16)]
    got, sim = check("core_teleport", items)


@pytest.mark.parametrize("nq,seed", [(2, 1), (5, 2), (7, 3), (12, 4)])
def test_core_random(nq, seed):
    """random programs with measurements, resets and conditions"""
    rng = np.random.default_rng(seed)
    c = Q.random_circuit(rng, nq, 120, meas=0.08, cond=0.2)
    items = [("E", seed * 7919)] + prog_items(c, nq, a=17, shots=40)
    check("core_random_%d" % nq, items)


def test_core_grover_16():
    """16 qubits: a short Grover run (the oracle has 15 controls), shots"""
    c = Q.grover(16, 0xBEEF, iters=3)
    items = prog_items(c, 16, shots=20, amps=False) + [("A", 0xBEE0, 32)]
    got, sim = check("core_grover16", items)


def test_core_edges():
    """instructions on qubits above the run's count are skipped; a zero matrix (T = 0) then a
    measurement and shots; seeds 0..3 (fmix32 in qs_core, 68 clocks) each set the generator"""
    c = Q.Circuit()
    c.g(Q.H, 0).g(Q.X, 5).measure(6, 3).g(Q.X, 0, (7,)).resetq(9).g(Q.H, 1)
    items = [("E", 5), ("N", 3), ("L", 0, c.ins), ("R", 0, len(c.ins), 0), ("Q",), ("A", 0, 64)]
    z = Q.Circuit()
    z.g(Q.H, 0).g(np.zeros((2, 2)), 0).measure(0, 0).g(Q.H, 1)
    items += [("N", 2), ("L", 100, z.ins), ("R", 100, len(z.ins), 0), ("Q",), ("H", 8), ("B", 0, 8), ("Q",),
              ("A", 0, 16)]
    for seed in range(4):
        items += [("E", seed), ("Q",)]
    items += [("E", 0x2545F491), ("Q",)]
    check("core_edges", items)

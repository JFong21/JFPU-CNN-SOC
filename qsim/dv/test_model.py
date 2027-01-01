"""The model (model/qs_model.py, qs_qasm.py) against physics: a float64 state vector with the exact
matrices, measurement statistics, the bank layout the RTL relies on, the OpenQASM reader.

    python3 -m pytest -q qsim/dv/test_model.py        (make -C qsim model)
"""
import math
import os

import numpy as np
import pytest

from qsdv import M, Q, ROOT


def run_both(c, nq, seed=1):
    sim = M.QSim()
    sim.rng = M.seed_state(seed)
    sim.set_nq(nq)
    ref = M.Ref(nq)
    for ins in c.ins:
        o = sim.execute(ins)
        ref.execute(ins, o)
    return sim, ref


@pytest.mark.parametrize("nq,n", [(3, 2000), (8, 1000), (12, 400), (16, 150)])
def test_random_fidelity(nq, n):
    """random gates with up to 3 controls: fidelity vs float64 stays > 1 - 1e-4 (18-bit amplitudes
    in block floating point; no component ever clipped)"""
    rng = np.random.default_rng(nq)
    c = Q.random_circuit(rng, nq, n)
    sim, ref = run_both(c, nq)
    assert sim.n_sat == 0
    assert M.fidelity(sim.amps(), ref.a) > 1 - 1e-4


def test_measurement_trajectories():
    """random programs with measurements, resets, conditions: same outcomes fed to float64, the
    states stay together"""
    rng = np.random.default_rng(5)
    for k in range(10):
        c = Q.random_circuit(rng, 5, 150, meas=0.1, cond=0.3)
        sim, ref = run_both(c, 5, seed=k + 1)
        assert sim.creg == ref.creg
        assert M.fidelity(sim.amps(), ref.a) > 1 - 1e-4


def test_block_floating_point():
    """H on all 16 qubits: each amplitude 2^-8, stored with 16-17 significant bits (2^15 with E = 8,
    or just under 2^16 with E = 9 when 1/sqrt 2's coefficient rounds down)"""
    c = Q.Circuit()
    for q in range(16):
        c.g(Q.H, q)
    sim, ref = run_both(c, 16)
    sim.apply(0, M.IDENT)                  # let the shift catch up
    true = sim.re * 2.0 ** -(15 + sim.E)
    assert np.all(np.abs(true * 256 - 1) < 1e-4) and np.all(sim.im == 0)
    assert sim.re.min() >= 1 << 15 and sim.re.max() < 1 << 16


def test_qft_and_grover():
    """QFT of a basis state = flat amplitudes with a phase ramp; Grover finds its index"""
    c = Q.Circuit()
    c.g(Q.X, 0).g(Q.X, 2)                  # |5>
    Q.qft(6, c)
    sim, ref = run_both(c, 6)
    want = np.exp(2j * math.pi * 5 * np.arange(64) / 64) / 8
    assert M.fidelity(sim.amps(), want) > 1 - 1e-6
    g = Q.grover(10, 777)
    sim, ref = run_both(g, 10)
    assert abs(sim.amps()[777]) ** 2 > 0.99


def test_measurement_statistics():
    """Ry(theta) then measure, many times: P(1) = sin^2(theta/2) within 4 sigma; shots of a GHZ state
    are only 000.. and 111.., half each"""
    th = 1.2
    p1 = math.sin(th / 2) ** 2
    n = 3000
    sim = M.QSim()
    sim.rng = M.seed_state(99)
    ones = 0
    for _ in range(n):
        sim.set_nq(1)
        sim.execute(M.gate(Q.ry(th), 0))
        ones += sim.execute(M.Ins(M.OP_MEAS, 0))
    sig = math.sqrt(n * p1 * (1 - p1))
    assert abs(ones - n * p1) < 4 * sig
    c = Q.parse(open(os.path.join(ROOT, "examples", "ghz.qasm")).read())
    sim = M.QSim()
    sim.load(0, c.ins)
    sim.set_nq(c.nq)
    sim.run(0, len(c.ins))
    sim.shots(2000)
    s = sim.shotbuf[:2000]
    full = (1 << c.nq) - 1
    assert set(s) == {0, full} and abs(s.count(0) - 1000) < 4 * math.sqrt(500)


def test_teleport():
    """teleportation: qubit 2 ends in qubit 0's starting state whatever the measurements say"""
    c = Q.parse(open(os.path.join(ROOT, "examples", "teleport.qasm")).read())
    psi = Q.rz(0.7) @ Q.ry(1.1) @ np.array([1, 0])
    seen = set()
    for seed in range(1, 40):
        sim, ref = run_both(c, 3, seed)
        seen.add(sim.creg)
        a = sim.amps().reshape(2, 2, 2)    # [q2][q1][q0]
        b0, b1 = sim.creg & 1, (sim.creg >> 1) & 1
        got = a[:, b1, b0]
        assert M.fidelity(got, psi) > 1 - 1e-6
    assert seen == {0, 1, 2, 3}


def test_banks():
    """the RTL's layout: for every target and qubit count, every clock's 16 amplitudes sit in 16
    different banks, lane r and r ^ 2^tb are the pair (bit t), and the pass touches each amplitude
    once"""
    for nq in range(1, 17):
        for t in range(nq):
            tb = t % 4
            seen = np.zeros(1 << max(nq, 4), np.int64)
            ngr = M.groups(nq)
            for g in range(ngr):
                if t < 4:
                    base = g << 4
                else:
                    hi = g >> 1
                    k = t - 4
                    hx = ((hi >> k) << (k + 1)) | (hi & ((1 << k) - 1))
                    base = (hx << 4) | ((g & 1) << tb)
                idx = [base | (r & ~(1 << tb)) | (((r >> tb) & 1) << t) for r in range(16)]
                assert len({M.fold(i) for i in idx}) == 16
                assert all(M.fold(i) == M.fold(base) ^ r for r, i in enumerate(idx))
                for r in range(16):
                    if not (r >> tb) & 1:
                        assert idx[r | (1 << tb)] == idx[r] | (1 << t) and not (idx[r] >> t) & 1
                for i in idx:
                    seen[i] += 1
            assert np.all(seen == 1), (nq, t)


def test_qasm_reader():
    """the examples parse; swap is three CNOTs; errors are reported"""
    for f in os.listdir(os.path.join(ROOT, "examples")):
        if f.endswith(".qasm"):
            Q.parse(open(os.path.join(ROOT, "examples", f)).read())
    c = Q.parse('OPENQASM 2.0; include "qelib1.inc"; qreg q[2]; x q[0]; swap q[0], q[1];')
    sim, ref = run_both(c, 2)
    assert abs(sim.amps()[2]) > 0.9999
    for bad in ("qreg q[2]; foo q[0];", "qreg q[17];", "qreg q[2]; cx q[0], q[0];", "qreg q[1]; h r[0];",
                "gate g a { h a; }"):
        with pytest.raises(Q.QasmError):
            Q.parse(bad)
    # parameters: arithmetic and the OpenQASM functions only, no attribute access
    assert Q._expr("-pi/2 + 2^3 * cos(0)") == pytest.approx(8 - math.pi / 2)
    for bad in ("().__class__", "__import__", "(1).real", "open(1)", "x", "1,2", "1/0"):
        with pytest.raises(Q.QasmError):
            Q._expr(bad)


def test_seeds_independent():
    """neighbouring seeds give unrelated draws (the seed goes through fmix32: xorshift is linear, and
    stepping it 32 times left seeds 0..3 with first draws within 3 % and 70 % equal coin flips)"""
    agree = 0
    firsts = []
    for k in range(512):
        a, b = M.seed_state(k), M.seed_state(k + 1)
        for _ in range(8):
            a, b = M.xorshift(a), M.xorshift(b)
            agree += (a >> 31) == (b >> 31)
        firsts.append(M.xorshift(M.seed_state(k)) >> 28)
    assert 0.46 < agree / (512 * 8) < 0.54
    assert len(set(firsts[:16])) >= 8
    assert M.seed_state(M.SEED_DEF) == 1 and M.fmix32(0x12345678) == 0xE37CD1BC


def test_wire_records():
    """a hostile instruction record loads as qs_udp loads it: out-of-range op, qubit or cbit -> nop,
    coefficients clamped to +-CMAX; instructions on qubits the run doesn't have are skipped"""
    import struct
    rec = struct.pack(">BBBBHHHH8i", 9, 0, 0, 0, 0, 0, 0, 0, *M.quant(Q.X))
    assert M.ins_from(rec).op == M.OP_NOP
    rec = struct.pack(">BBBBHHHH8i", 1, 20, 0, 0, 0, 0, 0, 0, *M.quant(Q.X))
    assert M.ins_from(rec).op == M.OP_NOP
    rec = struct.pack(">BBBBHHHH8i", 2, 1, 17, 0, 0, 0, 0, 0, *M.IDENT)
    assert M.ins_from(rec).op == M.OP_NOP
    rec = struct.pack(">BBBBHHHH8i", 1, 3, 0, 0, 0, 0, 0, 0, 1 << 24, -(1 << 24), 2**31 - 1, -2**31, 5, -5, 0, 0)
    i = M.ins_from(rec)
    assert i.op == M.OP_GATE and i.t == 3 and i.u[:6] == (M.CMAX, -M.CMAX, M.CMAX, -M.CMAX, 5, -5)
    sim = M.QSim(3)
    sim.set_nq(3)
    creg, n = sim.creg, sim.n_pass
    for ins in (M.gate(Q.X, 5), Q.Circuit().measure(6, 2).ins[0], Q.Circuit().resetq(3).ins[0]):
        sim.execute(ins)
    assert sim.n_pass == n and sim.creg == creg and sim.re[0] == M.ONE


def test_palette_tables():
    """rtl/qs_tables.svh is what the model generates"""
    import subprocess
    import sys
    r = subprocess.run([sys.executable, os.path.join(ROOT, "model", "qs_tables.py"), "--check"])
    assert r.returncode == 0

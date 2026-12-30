"""wt_core (the solver) against wt_model, bit for bit: the lattice after every checked step and the
display words, on random states and masks, with settings changes, mask edits and restarts between
steps, on several grid sizes and on the board's 256 x 64 grid."""
import os

import numpy as np
import pytest

import wt_sim as s

m = s.m


def mask_hex(d, mask, name="mask.hex"):
    p = os.path.join(d, name)
    open(p, "w").write("\n".join(str(int(v)) for v in mask.ravel()) + "\n")
    return p


def lat_file(d, D, name="lat.hex"):
    p = os.path.join(d, name)
    open(p, "w").write("\n".join(s.lattice_hex(D)) + "\n")
    return p


def pline(p):
    return "P %x %x %x %x" % (p.j_u(), p.omega(), int(p.parab), p.gain)


def run_script(w, h, tag, D0, mask0, plan):
    """plan: list of (params, n_steps, mask_edits_before) segments. Runs the RTL with every step
    dumped and the model alongside; returns the number of steps compared."""
    exe = s.core_exe(w, h)
    d = os.path.join(s.BUILD, "run_" + tag)
    os.makedirs(d, exist_ok=True)
    L = ["L " + lat_file(d, D0), "K " + mask_hex(d, mask0)]
    total = sum(n for _, n, _ in plan)
    for k in range(total):
        L += ["D %d %s/l%d.hex" % (k, d, k), "V %d %s/v%d.hex" % (k, d, k)]
    steps = []                      # (params, mask) of every step for the model
    mask = mask0.copy()
    for p, n, edits in plan:
        for a, v in edits:
            L.append("M %x %x" % (a, v))
            mask[a // w, a % w] = bool(v)
        L.append(pline(p))
        if p.reinit:
            L.append("I")
        L.append("S %d" % n)
        for k in range(n):
            steps.append((p.copy(reinit=p.reinit and k == 0), mask.copy()))
    L.append("S 1")                 # completes the last step's pipeline tail
    _, out = s.run(exe, L, tag)
    c = [r for r in out if r[0] == "C"][0]
    assert int(c[1]) == (total + 1) * w * h, "the solver idled while running"
    D = D0.copy()
    for k, (p, mk) in enumerate(steps):
        D, disp = m.step(D, mk, p)
        R = s.read_lattice(os.path.join(d, "l%d.hex" % k), w, h)
        V = s.read_display(os.path.join(d, "v%d.hex" % k), w, h)
        assert (R == D).all(), "step %d: lattice differs at %s" % (k, np.argwhere(R != D)[:4].tolist())
        assert (V == disp).all(), "step %d: display differs at %s" % (k, np.argwhere(V != disp)[:4].tolist())
    return len(steps)


def rand_params(rng, reinit=False):
    return m.Params(uidx=int(rng.integers(0, len(m.U_TAB))), tidx=int(rng.integers(0, len(m.TAU_TAB))),
                    parab=bool(rng.integers(0, 2)), gain=int(rng.integers(0, 8)), reinit=reinit)


@pytest.mark.parametrize("w,h,seed", [(16, 8, 1), (32, 16, 2), (64, 8, 3), (16, 32, 4), (32, 16, 5)])
def test_random_states(w, h, seed):
    """random 16-bit populations (saturation everywhere), random solid cells and settings"""
    rng = np.random.default_rng(seed)
    D0 = rng.integers(-32768, 32768, size=(9, h, w))
    mask = rng.random((h, w)) < 0.2
    plan = [(rand_params(rng), 3, []) for _ in range(3)]
    assert run_script(w, h, "rand_%dx%d_%d" % (w, h, seed), D0, mask, plan) == 9


def test_small_deviations():
    """random small populations (the normal range: no saturation), long run"""
    rng = np.random.default_rng(7)
    w, h = 32, 16
    D0 = rng.integers(-3000, 3000, size=(9, h, w))
    mask = m.circle(np.zeros((h, w), dtype=bool), 9, 8, 2)
    plan = [(m.Params(uidx=24, tidx=6), 30, [])]
    run_script(w, h, "small", D0, mask, plan)


def test_settings_edits_restarts():
    """settings changed, cells drawn and erased and the flow restarted between steps"""
    rng = np.random.default_rng(11)
    w, h = 32, 16
    mask = m.circle(np.zeros((h, w), dtype=bool), 8, 8, 3)
    plan = [(m.Params(reinit=True), 8, [])]
    for seg in range(10):
        edits = [(int(rng.integers(0, w * h)), int(rng.integers(0, 2))) for _ in range(int(rng.integers(0, 12)))]
        plan.append((rand_params(rng, reinit=bool(seg % 4 == 3)), int(rng.integers(1, 5)), edits))
    run_script(w, h, "edits", m.zero_state(w, h), mask, plan)


def test_edges_and_corners():
    """solid cells on the inlet, outlet, walls and corners; parabolic and plug inflow"""
    w, h = 16, 8
    mask = np.zeros((h, w), dtype=bool)
    for y, x in [(0, 0), (h - 1, 0), (0, w - 1), (h - 1, w - 1), (3, 0), (4, w - 1), (0, 5), (h - 1, 9), (3, 1), (4, w - 2)]:
        mask[y, x] = True
    rng = np.random.default_rng(3)
    D0 = rng.integers(-2000, 2000, size=(9, h, w))
    plan = [(m.Params(uidx=40, tidx=0, parab=True), 6, []), (m.Params(uidx=10, tidx=15, gain=7), 6, []),
            (m.Params(uidx=0, tidx=3, gain=0, reinit=True), 4, [])]
    run_script(w, h, "edges", D0, mask, plan)


def test_board_grid_cylinder():
    """the board's 256 x 64 grid with its cylinder preset, from a restart: 600 steps, every 100th
    compared (and the 3 first), plus the vortex street starting"""
    w, h = 256, 64
    mask = s.tb.preset_mask(1)
    exe = s.core_exe(w, h)
    d = os.path.join(s.BUILD, "run_board_grid")
    os.makedirs(d, exist_ok=True)
    chk = [0, 1, 2, 99, 199, 299, 399, 499, 599]
    p = m.Params()
    L = ["K " + mask_hex(d, mask), pline(p), "I"]
    L += ["D %d %s/l%d.hex" % (k, d, k) for k in chk] + ["V %d %s/v%d.hex" % (k, d, k) for k in chk]
    L += ["S 601"]
    _, out = s.run(exe, L, "board_grid")
    c = [r for r in out if r[0] == "C"][0]
    assert int(c[1]) == 601 * w * h
    assert ["A", "0"] in out
    D = m.zero_state(w, h)
    for k in range(600):
        D, disp = m.step(D, mask, p.copy(reinit=(k == 0)), want_display=k in chk)
        if k in chk:
            assert (s.read_lattice(os.path.join(d, "l%d.hex" % k), w, h) == D).all(), k
            assert (s.read_display(os.path.join(d, "v%d.hex" % k), w, h) == disp).all(), k

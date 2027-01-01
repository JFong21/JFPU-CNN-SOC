"""The model on its own: the game's rules and ranges, the features and packing the RTL relies on,
the fixed-point widths (every intermediate fits the RTL's registers), the float twin, and the
hand-written players' numbers quoted in the README."""
import os
import random

import numpy as np

import rldv as D

G, M = D.G, D.M


def states(n=200_000, seed=3):
    """Game states from a mix of random and hand-written play."""
    rnd = random.Random(seed)
    g = G.Game(seed)
    out = []
    for i in range(n):
        p = (i // 5000) % 3
        a = rnd.randrange(3) if p == 0 else G.follow(g.state()) if p == 1 else G.predict(g.state())
        g.step(a)
        out.append(g.state())
    return out


def test_game_rules():
    g = G.Game(7)
    rnd = random.Random(1)
    hits = miss = 0
    for _ in range(100_000):
        bx, by, vx, vy, cx = g.state()
        r, d = g.step(rnd.randrange(3))
        nb = g.state()
        assert 0 <= nb[0] < G.W and 0 <= nb[1] <= G.PY and nb[1] % 4 == 0
        assert nb[2] != 0 and abs(nb[2]) <= 6 and nb[3] in (-4, 4)
        assert G.CX_MIN <= nb[4] <= G.CX_MAX and abs(nb[4] - cx) <= 2
        assert d == (r == -1)
        if r == -1:
            assert nb[1] == 0 and nb[3] == 4 and 8 <= nb[0] <= 151     # a serve
        if r == 1:
            assert nb[1] == G.PY and nb[3] == -4
        hits += r == 1
        miss += r == -1
    assert hits > 200 and miss > 2000


def test_pack_and_features():
    for st in states(50_000):
        p = M.pack(st)
        assert p < 1 << 28 and M.unpack(p) == st
        f = M.feats([p])[0]
        assert list(f) == G.features(st)
        assert all(-8192 < v < 8192 for v in f)          # 14-bit signed (rl_pkg::feat)


def test_seeds_never_zero():
    for s in range(65536):
        assert all(v != 0 for v in M.seeds(s))


def test_fixed_point_widths():
    """The largest values the fixed-point learner reaches over 30k decisions, against the RTL's
    widths: z 36 bits, tree sums 40, dh 17, gradient sums 36, weights 24 (saturated)."""
    M.Agent.TRACK = True
    try:
        ag = M.Agent(M.Cfg(), 1, True)
        for _ in range(30_000):
            ag.decide()
    finally:
        M.Agent.TRACK = False
    p = ag.peak
    print(p)
    assert p["z"] < 2 ** 35 and p["tree"] < 2 ** 39 and p["dh"] <= 2 ** 16 and p["g"] < 2 ** 35
    # and the bounds the RTL's widths are sized from (README): |dh| <= 2^15, |g| < 2^33
    assert p["dh"] <= 2 ** 15 and p["g"] < 2 ** 33


def test_float_twin_starts_the_same():
    """Same first weights, same first Q values (to rounding), same random streams."""
    a, b = M.Agent(M.Cfg(), 9, True), M.Agent(M.Cfg(), 9, False)
    assert np.allclose(a.W1 / 2 ** 20, b.W1) and np.allclose(a.W2 / 2 ** 20, b.W2)
    for st in states(500):
        qa = a.fwd(a.quant(), M.feats([M.pack(st)]))[1][0] / 4096
        qb = b.fwd(b.quant(), M.feats([M.pack(st)]))[1][0]
        assert np.abs(qa - qb).max() < 0.01
    # the exploration decisions before any learning are the same
    for _ in range(300):
        assert a.decide() == b.decide() or a.t > 200      # greedy ones may differ by a rounding tie


def test_hand_written_players():
    import compare
    rnd = random.Random(1)
    assert 10 < compare.eval_policy(lambda st: rnd.randrange(3), 1)[0] < 14
    assert 70 < compare.eval_policy(G.follow, 1)[0] < 77
    assert compare.eval_policy(G.predict, 1)[0] > 99


def test_pct_matches_divider():
    for h in range(0, 300, 7):
        for m in range(0, 300, 11):
            assert M.pct(h, m) == (100 * h // (h + m) if h + m else 0)


def test_tables_current():
    """rtl/rl_tables.svh is what model/gen.py writes today."""
    import subprocess
    import sys
    here = os.path.dirname(os.path.abspath(__file__))
    r = subprocess.run([sys.executable, "gen.py", "--check"], cwd=os.path.join(here, "..", "model"))
    assert r.returncode == 0

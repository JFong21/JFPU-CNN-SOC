"""The N-body engine (gx/rtl/gx_engine.sv) against the model (gx/model/gx_model.py), bit for bit:
every star's position and velocity after the steps, read back through the engine's own request port.

    python3 -m pytest -q gx/dv/test_core.py            (make -C gx test)

Runs gx_engine_tb (tb/gx_engine_tb.sv) with 8 pipelines (pass logic the same as 32, quicker to
build) and with the board's 32.
"""
import numpy as np
import pytest

import gxdv as V
from gxdv import M, S


def check(name, items, p=8, rs=False):
    out = V.run_engine(name, items, p=p, rs=rs)
    sim, reads = V.model_engine(items)
    assert set(out["R"]) == set(reads)
    bad = [i for i in reads if out["R"][i] != reads[i]]
    assert not bad, (len(bad), bad[:4], out["R"][bad[0]], reads[bad[0]])
    return out, sim


def test_star_counts_around_pass_sizes():
    """n = 1, P-1, P, P+1, 2P, MINP-1, MINP, MINP+1 and an odd large count: three steps each; step clocks
    == gx_model.step_time (passes x max(n, MINP) + the first stars + the last pass's update)"""
    rng = np.random.default_rng(11)
    p = 8
    items = []
    counts = [1, p - 1, p, p + 1, 2 * p, M.MINP - 1, M.MINP, M.MINP + 1, 133]
    for n in counts:
        recs = V.random_recs(rng, n, span=30000)
        items += [("C", dict(eps2=1 << 16, ks=14, ds=3)), ("L", 0, recs), ("N", n), ("S", 3), ("D", 0, n)]
    out, _ = check("counts", items, p=p)
    for n, (steps, clk) in zip(counts, out["T"]):
        assert steps == 3
        assert clk == M.step_time(n, p), (n, clk, M.step_time(n, p))


def test_saturation_and_extremes():
    """stars at the world's corners and on top of each other (d saturates, r2 at its largest and
    smallest), heavy masses at the softening length, velocities that saturate, test stars (m = 0)"""
    rng = np.random.default_rng(12)
    lim = (1 << 31) - 1
    recs = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                recs.append(dict(x=(sx * lim, sy * lim, sz * lim), v=(sx * lim, 0, -sz * lim), m=65535, c=3))
    for k in range(10):                    # a cluster within a few units: r2 ~ eps2
        recs.append(dict(x=tuple(int(v) for v in rng.integers(-5 << 14, 5 << 14, 3)), v=(0, 0, 0),
                         m=65535, c=1))
    recs.append(dict(x=(0, 0, 0), v=(0, 0, 0), m=0, c=2))   # a test star at the centre
    recs.append(dict(x=(0, 0, 0), v=(lim, -lim, lim), m=0, c=2))
    recs += V.random_recs(rng, 12, span=131000, vmax=lim, mmax=65535)
    n = len(recs)
    pos18 = np.array([r["x"] for r in recs]) >> M.XF
    M.chk_ranges(pos18, np.array([r["m"] for r in recs]), 1 << 16)
    items = [("C", dict(eps2=1 << 16, ks=0, ds=0)), ("L", 0, recs), ("N", n), ("S", 2), ("D", 0, n),
             ("C", dict(eps2=1, ks=40, ds=20, k=7)), ("S", 2), ("D", 0, n),
             ("C", dict(eps2=0xFFFFFFFF, ks=63, ds=63, k=7)), ("S", 1), ("D", 0, n)]
    check("extremes", items)


@pytest.mark.parametrize("p", [8, 32])
def test_galaxy_steps(p):
    """a disc galaxy (300 stars) for 20 steps at the scene's settings"""
    cfg = dict(eps2=1 << 17, ks=10, ds=4)
    pos, vel, m, col = S.scene("disc", 300, 3, cfg)
    recs = S.to_recs(pos, vel, m, col, cfg)
    items = [("C", cfg), ("L", 0, recs), ("N", 300), ("S", 20), ("D", 0, 300)]
    check("disc_p%d" % p, items, p=p)


def test_full_memory():
    """8,192 stars, every one the memories hold, with the board's 32 pipelines: a collision at the
    default settings, two steps, every star read back; step clocks == gx_model.step_time"""
    n = M.NMAX
    cfg = dict(M.CFG_DEF)
    pos, vel, m, col = S.scene("collision", n, 3, cfg)
    recs = S.to_recs(pos, vel, m, col, cfg)
    out, _ = check("full", [("C", cfg), ("L", 0, recs), ("N", n), ("S", 2), ("D", 0, n)], p=32)
    assert [t[1] for t in out["T"]] == [M.step_time(n, 32)]


def test_loads_and_counts_between_steps():
    """stars reloaded, the count lowered and raised, settings changed between steps; stars past n
    keep their state; a dump of stars beyond n"""
    rng = np.random.default_rng(13)
    a = V.random_recs(rng, 90, span=40000)
    b = V.random_recs(rng, 30, span=40000)
    items = [("C", dict(eps2=1 << 18, ks=12, ds=4)), ("L", 0, a), ("N", 90), ("S", 2),
             ("L", 10, b), ("S", 1), ("N", 41), ("S", 3), ("D", 0, 90),
             ("C", dict(eps2=1 << 16, ks=11, ds=2, k=3)), ("N", 90), ("S", 2), ("D", 0, 90),
             ("N", 0), ("S", 2), ("D", 85, 5)]
    check("reloads", items)


def test_render_stream():
    """after steps, the stream's next whole pass carries every star's 18-bit position and colour, in
    order, from the current bank"""
    rng = np.random.default_rng(14)
    n = 37
    recs = V.random_recs(rng, n, span=50000)
    items = [("C", dict(eps2=1 << 16, ks=13, ds=3)), ("L", 0, recs), ("N", n), ("S", 4), ("D", 0, n), ("S", 1)]
    out, sim = check("rstream", items, rs=True)
    j = out["J"]
    assert j is not None and len(j) >= 2 * n
    # the first pass after the first S (4 steps) and after the second (5 steps)
    s4 = V.model_engine(items[:4])[0]
    assert np.array_equal(j[:n, :3], s4.pos18()) and np.array_equal(j[:n, 3], s4.c[:n])
    assert np.array_equal(j[n:2 * n, :3], sim.pos18())

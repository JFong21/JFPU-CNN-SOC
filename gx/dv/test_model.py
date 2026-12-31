"""The galaxy simulator's model (gx/model/gx_model.py), checked against double precision and physics.

    python3 -m pytest -q gx/dv/test_model.py            (make -C gx model)
"""
import numpy as np

import gxdv  # noqa: F401  (puts gx/model on the path)
import gx_model as M
import gx_scene as S
import gx_tables


def test_table():
    """2^17 r2^-1.5 at the middle of each table cell, every entry below 2^17; the table's worst error
    over the whole cell (both ends) under 0.08 %"""
    assert M.TAB.max() < 1 << 17 and M.TAB.min() > (1 << 17) // 9
    f = np.arange(1024)
    for par in (0, 1):
        for edge in (0.0, 1.0):
            g = (1 + (f + edge) / 1024.0) ** -1.5 * (2 ** -1.5 if par else 1.0) * (1 << 17)
            err = np.abs(M.TAB[par * 1024 + f] - g) / g
            assert err.max() < 8e-4, err.max()


def test_tables_file():
    assert open(gx_tables.OUT).read() == gx_tables.text()


def test_forces_vs_double():
    """random clusters, softening 256..4096: every acceleration within 0.05 % of the double-precision
    sum (relative to the largest), the median within 0.02 % of its own value"""
    rng = np.random.default_rng(1)
    for eps2 in (1 << 16, 1 << 18, 1 << 24):
        n = 400
        p = rng.normal(0, 20000, (n, 3)).astype(np.int64).clip(-131072, 131071)
        m = rng.integers(1, 65536, n)
        M.chk_ranges(p, m, eps2)
        a = M.accel(p, m, eps2)
        af = S.accel_float(p, m, eps2, 2.0 ** 32)
        big = np.abs(af).max()
        assert np.abs(a - af).max() / big < 5e-4
        rel = np.abs(a - af) / np.maximum(np.abs(af), 1)
        assert np.median(rel) < 2e-4


def test_close_pairs_weaker_below_eps_256():
    """EPS2 under 2^16: the pipeline's shift stops at 0, so a close pair pulls weaker than the
    softened law (never stronger)"""
    p = np.array([[0, 0, 0], [3, 4, 0]], np.int64)
    m = np.array([1000, 1000])
    for eps2 in (16, 4096, 60000):
        a = M.accel(p, m, eps2)
        af = S.accel_float(p, m, eps2, 2.0 ** 32)
        assert np.all(np.abs(a[0]) <= np.abs(af[0]) + 1)


def test_widths_worst_cases():
    """the world's corners, coincident heavy stars, the largest masses: nothing leaves its width"""
    lim = 131071
    p = np.array([[sx * lim, sy * lim, sz * lim] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)] +
                 [[0, 0, 0]] * 8, np.int64)
    m = np.full(len(p), 65535)
    M.chk_ranges(p, m, 1 << 16)
    M.chk_ranges(p, m, 0xFFFFFFFF)


def test_two_body_orbit():
    """two equal stars on a circular orbit: after a whole orbit the separation is within 0.5 % and
    the phase within 2 degrees of the exact orbit; momentum stays zero (to rounding)"""
    cfg = dict(eps2=1 << 16, ks=12, ds=2, k=0)
    G = S.g_const(cfg)
    r, mm = 20000.0, 30000
    v = np.sqrt(G * mm / (4 * r) * (2 * r) ** 2 / ((2 * r) ** 2 + cfg["eps2"]) ** 1.5 * 2 * r)
    pos = np.array([[r, 0, 0], [-r, 0, 0]])
    vel = np.array([[0, v, 0], [0, -v, 0]])
    m = np.array([mm, mm])
    vel = S.half_kick_back(pos, vel, m, cfg)
    period = 2 * np.pi * r / v
    sim = M.Sim()
    sim.cfg = dict(M.CFG_DEF, **cfg)
    sim.load(0, S.to_recs(pos, vel, m, [0, 1], cfg))
    sim.set_n(2)
    steps = int(round(period))
    sim.step(steps)
    x, vv = S.from_state(sim.x[:2], sim.v[:2], cfg)
    d = x[0] - x[1]
    assert abs(np.linalg.norm(d) / (2 * r) - 1) < 5e-3
    phase = np.degrees(np.arctan2(d[1], d[0])) - 360 * (steps / period - 1)
    assert abs((phase + 180) % 360 - 180) < 2.0, phase
    assert np.abs(sim.v[0] + sim.v[1]).max() <= 64      # rounding: a few quanta a step at most


def test_cluster_energy_and_vs_double():
    """a 256-star Plummer cluster for 300 steps: total energy drifts < 1 % (leapfrog), the integer
    run stays within 1 % of the cluster's size of the double-precision run (rms position)"""
    cfg = dict(eps2=1 << 18, ks=10, ds=4)
    n = 256
    pos, vel, m, col = S.scene("plummer", n, 4, cfg)
    recs = S.to_recs(pos, vel, m, col, cfg)
    sim = M.Sim()
    sim.cfg = dict(M.CFG_DEF, **cfg)
    sim.load(0, recs)
    sim.set_n(n)
    x0, v0 = S.from_state(sim.x[:n], sim.v[:n], cfg)
    ref = S.Ref(x0, v0, m, cfg)
    G = S.g_const(cfg)
    e0 = S.energy(x0, v0, m, cfg["eps2"], G)
    for _ in range(3):
        sim.step(100)
        ref.step(100)
    x, v = S.from_state(sim.x[:n], sim.v[:n], cfg)
    e1 = S.energy(x, v, m, cfg["eps2"], G)
    assert abs(e1 / e0 - 1) < 0.01, (e0, e1)
    size = np.sqrt((x0 ** 2).sum(axis=1).mean())
    assert np.sqrt(((x - ref.x) ** 2).sum(axis=1).mean()) < 0.01 * size
    mom = (m[:, None] * sim.v[:n]).sum(axis=0)        # integer velocity units
    assert np.abs(mom).max() < 3 * 64 * np.sqrt(n * 300)    # a random walk of half-quantum roundings


def test_disc_rotates_and_stays():
    """the disc scene: 1024 stars for 200 steps, most stay bound (within 2x the disc's radius) and it
    turns the way it was started"""
    cfg = dict(M.CFG_DEF)
    pos, vel, m, col = S.scene("disc", 1024, 2, cfg)
    sim = M.Sim()
    sim.load(0, S.to_recs(pos, vel, m, col, cfg))
    sim.set_n(1024)
    sim.step(200)
    x, v = S.from_state(sim.x[:1024], sim.v[:1024], cfg)
    r = np.linalg.norm(x[:, :2], axis=1)
    assert (r < 60000).mean() > 0.97
    lz = (x[:, 0] * v[:, 1] - x[:, 1] * v[:, 0])
    assert (lz > 0).mean() > 0.9


def test_projection_vs_float():
    """the integer projection agrees with a double-precision rotation to within a pixel on screen"""
    rng = np.random.default_rng(3)
    for v in (dict(yaw=0, pitch=0, zoom=8), dict(yaw=37, pitch=200, zoom=30, pu=-3000, pv=1200),
              dict(yaw=255, pitch=64, zoom=63, pu=100, pv=-50)):
        view = dict(M.VIEW_DEF, **v)
        span = int(min(60000, 400 * 2.0 ** (10 - view["zoom"] / 8)))
        p = rng.integers(-span, span, (500, 3))
        sx, sy = M.project(p, view)
        z = 2.0 ** (-10 + view["zoom"] / 8)
        a, b = 2 * np.pi * view["yaw"] / 256, 2 * np.pi * view["pitch"] / 256
        u = np.cos(a) * p[:, 0] - np.sin(a) * p[:, 1] - view["pu"]
        w = np.sin(a) * p[:, 0] + np.cos(a) * p[:, 1]
        vv = np.cos(b) * w - np.sin(b) * p[:, 2] - view["pv"]
        fx, fy = 160 + z * u, 119 - z * vv
        on = (fx > -2) & (fx < M.W + 2) & (fy > -2) & (fy < M.H + 2)
        assert on.sum() > 5
        assert np.abs(sx - fx)[on].max() <= 1.05 and np.abs(sy - fy)[on].max() <= 1.05


def test_render_last_star_wins_and_decay():
    fb = np.zeros(M.W * M.H, np.int64)
    p = np.array([[0, 0, 0], [0, 0, 0], [131071, 0, 0]])
    M.render(fb, p, np.array([1, 2, 3]), dict(M.VIEW_DEF, pitch=0))
    on = np.flatnonzero(fb)
    assert len(on) == 1 and fb[on[0]] == (2 << 4) | 15          # the off-screen star is dropped
    assert M.decay(fb, 1)[on[0]] == (2 << 4) | 11 and M.decay(fb, 0)[on[0]] == 2 << 4


def test_keys_once_a_frame():
    v = dict(M.VIEW_DEF)
    for f in range(8):
        v = M.view_frame(v, dict(yaw_r=1, zoom_i=1, pan_r=1), f)
    assert v["yaw"] == 8 and v["zoom"] == M.VIEW_DEF["zoom"] + 2
    assert v["pu"] == 8 * (1 << (11 - (M.VIEW_DEF["zoom"] + 2 >> 3))) or v["pu"] > 0


def test_step_rates():
    """steps a second at 100 MHz with 32 pipelines (gx_model.step_time): the numbers the guide quotes"""
    rate = {n: 1e8 / M.step_time(n) for n in (1024, 2048, 4096, 8192)}
    assert 2900 < rate[1024] < 3100 and 740 < rate[2048] < 770
    assert 188 < rate[4096] < 192 and 47 < rate[8192] < 48.0

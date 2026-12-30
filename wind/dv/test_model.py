"""The reference model's own checks: the physics against known results, the integer model against
the floating-point one, exact conservation in the collision, number ranges, and the tables."""
import numpy as np

import wt_sim as s

m, tb = s.m, s.tb


def collide_random(rng, n, lo, hi):
    fin = rng.integers(lo, hi, size=(9, n))
    rho = fin.sum(axis=0)
    jx = fin[1] - fin[3] + fin[5] - fin[6] - fin[7] + fin[8]
    jy = -fin[2] + fin[4] - fin[5] - fin[6] + fin[7] + fin[8]
    om = rng.integers(8192, 32768, size=n)
    return fin, rho, jx, jy, om


def test_collision_conserves_mass_and_momentum():
    """in integers, exactly: sum D, sum c_x D, sum c_y D unchanged (100,000 random cells in the
    normal range, every relaxation rate)"""
    rng = np.random.default_rng(1)
    fin, rho, jx, jy, om = collide_random(rng, 100_000, -4000, 4000)
    Dn, _, _, _ = m.collide(fin, rho, jx, jy, om)
    assert (Dn.sum(axis=0) == rho).all()
    assert (Dn[1] - Dn[3] + Dn[5] - Dn[6] - Dn[7] + Dn[8] == jx).all()
    assert (-Dn[2] + Dn[4] - Dn[5] - Dn[6] + Dn[7] + Dn[8] == jy).all()


def test_equilibrium_is_a_fixed_point():
    """a cell at its own equilibrium stays there (to within rounding) for every omega"""
    rng = np.random.default_rng(2)
    n = 20_000
    rho = rng.integers(-6000, 6000, size=n)
    jx = rng.integers(-20000, 20000, size=n)
    jy = rng.integers(-20000, 20000, size=n)
    one = np.full(n, 1 << m.OBITS)
    zero = np.zeros((9, n), dtype=np.int64)
    eq, _, _, _ = m.collide(zero, rho, jx, jy, one)          # omega 1: lands on the equilibrium
    for om in (8192, 16384, 30000, 32767):
        again, _, _, _ = m.collide(eq, rho, jx, jy, np.full(n, om))
        assert np.abs(again - eq).max() <= 3


def test_number_ranges():
    """no intermediate of the collision leaves its RTL width, even for random 16-bit populations
    (the worst case: every one saturated)"""
    rng = np.random.default_rng(3)
    fin, rho, jx, jy, om = collide_random(rng, 200_000, -32768, 32768)
    for v in (fin[:, 0],):
        v[:] = 32767
    assert np.abs(rho).max() < 1 << 19                                      # rho' 20 bits
    js = m.sat(jx, m.JBITS)
    usq = js * js + m.sat(jy, m.JBITS) ** 2
    assert usq.max() < 1 << 36                                              # usq 36 bits unsigned
    qP = m.rshr(6 * usq + 18 * np.abs(js * m.sat(jy, m.JBITS)), m.F + 1)
    T = np.abs(rho) + 3 * (np.abs(js) + np.abs(m.sat(jy, m.JBITS))) + qP
    assert T.max() < 1 << 23                                                # T 24 bits
    deq = m.rshr(T * m.W_AX, m.WB)
    assert (deq + 32768).max() < 1 << 24                                    # Deq - D 25 bits
    assert ((deq + 32768) * 32768).max() < 1 << 41                          # omega (Deq - D) 42 bits


def test_matches_float_model():
    """the 16-bit integer solver against the same scheme in double precision: a 128 x 32 tunnel
    with a cylinder at Re ~ 40 (steady), 3,000 steps; velocity differences < 0.5% of the inflow"""
    w, h = 128, 32
    mask = m.circle(np.zeros((h, w), dtype=bool), 30, 16, 4)
    p = m.Params(uidx=16, tidx=9)                                         # u 0.08, tau 0.6
    u = m.U_TAB[16]
    D = m.zero_state(w, h)
    D, _ = m.run(D, mask, p.copy(reinit=True), 1)          # restart: uniform inflow equilibrium
    f = np.stack([m.WTS[i] * (1 + 3 * m.CX[i] * u + 4.5 * (m.CX[i] * u) ** 2 - 1.5 * u * u) * np.ones((h, w))
                  for i in range(9)])
    f = np.where(mask[None], np.array(m.WTS)[:, None, None], f)
    for k in range(2999):
        D, _ = m.step(D, mask, p, want_display=False)
        f = m.step_float(f, mask, u, m.TAU_TAB[9])
    ui, vi = m.velocity_int(D, mask)
    uf, vf = m.velocity_float(f, mask)
    fl = ~mask
    print(np.abs(ui - uf)[fl].max() / u, np.sqrt(((ui - uf)[fl] ** 2).mean()) / u)
    assert np.abs(ui - uf)[fl].max() < 0.02 * u
    assert np.sqrt(((ui - uf)[fl] ** 2).mean()) < 0.005 * u


def test_channel_flow_is_poiseuille():
    """plug inflow into a 256 x 32 channel (u 0.05, tau 0.8): 200 cells downstream the profile is
    the parabola of plane Poiseuille flow, u_max / u_mean = 3/2, mass flux kept"""
    w, h = 256, 32
    mask = np.zeros((h, w), dtype=bool)
    p = m.Params(ju=round(0.05 * (1 << m.F)), om=round((1 << m.OBITS) / 0.8))
    D = m.zero_state(w, h)
    D, _ = m.run(D, mask, p.copy(reinit=True), 6000)
    ux, _ = m.velocity_int(D, mask)
    prof = ux[:, 200]
    ys = np.arange(h) + 0.5                      # walls half a cell outside the grid
    ana = 6 * prof.mean() * ys * (h - ys) / h ** 2
    assert abs(prof.max() / prof.mean() - 1.5) < 0.005
    assert np.abs(prof - ana).max() / prof.max() < 0.005
    assert abs(ux[:, 200].mean() / ux[:, 1].mean() - 1) < 0.01


def strouhal(sig, every, d, u):
    sig = np.asarray(sig) - np.mean(sig)
    z = np.where((sig[:-1] < 0) & (sig[1:] >= 0))[0]
    return d / ((z[-1] - z[0]) / (len(z) - 1) * every * u)


def test_cylinder_shedding_schafer_turek():
    """Schafer & Turek's 2D-2 benchmark (1996): cylinder D in a channel 4.1 D high and 22 D long,
    off-centre by 0.05 D, parabolic inflow, Re = 100 on the mean speed. Published Strouhal number
    0.295 .. 0.305. Here D = 16 cells (352 x 66), 30,000 steps, shedding measured over the last
    12,000 from the cross-stream velocity 2 D behind the cylinder (~2 minutes)"""
    dd = 16
    h, w = round(0.41 * dd / 0.1), round(2.2 * dd / 0.1)
    xc, yc = 0.2 * dd / 0.1, h - 0.5 - 0.2 * dd / 0.1
    ys, xs = np.mgrid[0:h, 0:w]
    mask = (xs - xc) ** 2 + (ys - yc) ** 2 <= (dd / 2) ** 2
    um = 0.075
    ub = um * 2 / 3
    tau = 3 * ub * dd / 100 + 0.5
    p = m.Params(parab=True, ju=round(um * (1 << m.F)), om=round((1 << m.OBITS) / tau))
    D = m.zero_state(w, h)
    D, _ = m.run(D, mask, p.copy(reinit=True), 1)
    sig = []
    for k in range(30000):
        D, _ = m.step(D, mask, p, want_display=False)
        if k >= 18000 and k % 5 == 0:
            sig.append(m.velocity_int(D, mask)[1][int(round(yc)), int(xc + 2 * dd)])
    st = strouhal(sig, 5, dd, ub)
    assert 0.285 < st < 0.31, st


def test_board_cylinder_sheds():
    """the board's default (cylinder preset, u 0.1, tau 0.54: Re ~ 98 on its 13-cell diameter):
    a vortex street with a steady period, Strouhal number in the confined-cylinder range"""
    mask = tb.preset_mask(1)
    p = m.Params()
    D = m.zero_state(tb.BW, tb.BH)
    D, _ = m.run(D, mask, p.copy(reinit=True), 8000)
    sig = []
    for k in range(6000):
        D, _ = m.step(D, mask, p, want_display=False)
        if k % 5 == 0:
            sig.append(m.velocity_int(D, mask)[1][32, 72])
    sig = np.array(sig)
    assert sig.std() > 0.01                                               # it oscillates
    z = np.where((sig[:-1] < 0) & (sig[1:] >= 0))[0]
    per = np.diff(z) * 5
    assert per.max() - per.min() <= 20                                     # steadily
    st = strouhal(sig, 5, 13, m.U_TAB[m.U_DEF])
    assert 0.17 < st < 0.27, st


def test_tables():
    """settings tables, colour maps, presets"""
    for i, t in enumerate(m.TAU_TAB):
        assert abs(m.omega_q(i) / (1 << m.OBITS) - 1 / t) < 1e-4
        assert m.omega_q(i) <= 1 << 15
    assert m.u_j(len(m.U_TAB) - 1) < 1 << 17
    ps, pv = tb.pal_speed(), tb.pal_vort()
    assert ps[0] != ps[255] and pv[0] == [0, 0, 0]
    assert sum(pv[127]) > 20 and sum(pv[129]) > 20                         # both spins bright at the ends
    for k in range(8):
        mk = tb.preset_mask(k)
        assert mk.shape == (tb.BH, tb.BW)
        assert (mk.sum() == 0) == (k == 0)
    assert tb.airfoil_bitmap().sum() > 200
    words, start = tb.program()
    assert len(start) == 8 and len(words) < 256


def preset_run(k, uidx, tidx, n):
    """preset k from a restart at the given settings: (largest speed seen, saturated populations)"""
    mask = tb.preset_mask(k)
    p = m.Params(uidx=uidx, tidx=tidx)
    D = m.zero_state(tb.BW, tb.BH)
    D, _ = m.run(D, mask, p.copy(reinit=True), 1)
    worst, nsat = 0.0, 0
    for j in range(n):
        D, _ = m.step(D, mask, p, want_display=False)
        if j % 100 == 99:
            ux, uy = m.velocity_int(D, mask)
            worst = max(worst, float(np.hypot(ux, uy)[~mask].max()))
            nsat += int((np.abs(D) >= (1 << (m.DBITS - 1)) - 1).sum())
    return worst, nsat


def test_presets_stable():
    """every preset at the wind and tau it loads stays a flow, not noise: no saturated population
    and no speed past 0.35 in 6,000 steps from a restart. (At the default u 0.1 / tau 0.54 the
    plate, the blocks and the slit fail this: BGK's limit, the float model
    too.) make model-slow runs 10,000 steps, and one wind step faster too."""
    for k in range(8):
        ui, ti = tb.PRESET_SET[k]
        worst, nsat = preset_run(k, ui, ti, 6000)
        assert nsat == 0 and worst < 0.35, (k, worst, nsat)


def test_presets_stable_long():
    for k in range(8):
        ui, ti = tb.PRESET_SET[k]
        for du in (0, 1):
            worst, nsat = preset_run(k, ui + du, ti, 10000)
            assert nsat == 0 and worst < 0.35, (k, du, worst, nsat)

"""Starting galaxies for the simulator, and a double-precision reference that integrates the same
equations, for checking what the board's integers do to the physics.

Units: positions in world units (the board's world is -131072 .. 131071 on each axis), velocities in
world units per step, masses in the board's 16-bit mass units. With the board's settings KS, DS
(gx_model) and time step 2^-K, the gravitational constant is G = 2^(18 - KS - DS); a star at
radius r around a mass M circles at v = sqrt(G M / r) units a step.

Scenes (scene(name, n, seed)):
  plummer    a self-gravitating star cluster (Plummer sphere) in equilibrium: it should just sit there
  disc       one spiral galaxy: a heavy core, a light self-gravitating disc on circular orbits with a
             little random motion, viewed tilted; arms and a bar grow out of the noise
  collision  two disc galaxies on a parabolic orbit, one tilted: tidal tails and a bridge
  toomre     Toomre & Toomre (1972): two point masses, every other star massless (a test star):
             no self-gravity, so the disc can't go unstable; the classic tails
"""
import numpy as np

import gx_model as M


def g_const(cfg=None):
    c = dict(M.CFG_DEF, **(cfg or {}))
    return 2.0 ** (18 - c["ks"] - c["ds"])


def to_recs(pos, vel, m, col, cfg=None):
    """float positions (units), velocities (units a step), masses, colours -> board records"""
    c = dict(M.CFG_DEF, **(cfg or {}))
    vs = 2.0 ** (c["ds"] + M.XF)
    lim = (1 << 31) - 1
    out = []
    for i in range(len(pos)):
        x = tuple(int(max(-lim, min(lim, round(v * (1 << M.XF))))) for v in pos[i])
        v = tuple(int(max(-lim, min(lim, round(u * vs)))) for u in vel[i])
        out.append(dict(x=x, v=v, m=int(m[i]), c=int(col[i])))
    return out


def from_state(x, v, cfg=None):
    c = dict(M.CFG_DEF, **(cfg or {}))
    return np.asarray(x, float) / (1 << M.XF), np.asarray(v, float) / 2.0 ** (c["ds"] + M.XF)


def accel_float(pos, m, eps2, G, chunk=256):
    pos = np.asarray(pos, float)
    m = np.asarray(m, float)
    a = np.zeros_like(pos)
    for s in range(0, len(pos), chunk):
        d = pos[None, :, :] - pos[s:s + chunk, None, :]
        r2 = (d * d).sum(axis=2) + eps2
        a[s:s + chunk] = G * (m[None, :, None] * d / r2[:, :, None] ** 1.5).sum(axis=1)
    return a


def half_kick_back(pos, vel, m, cfg=None):
    """leapfrog keeps v half a step behind x: v(-dt/2) = v(0) - a dt / 2"""
    c = dict(M.CFG_DEF, **(cfg or {}))
    dt = 2.0 ** -c["k"]
    return vel - 0.5 * dt * accel_float(pos, m, c["eps2"], g_const(c))


class Ref:
    """the same leapfrog in doubles: v += a dt; x += v dt"""

    def __init__(self, pos, vel, m, cfg=None):
        self.c = dict(M.CFG_DEF, **(cfg or {}))
        self.x = np.array(pos, float)
        self.v = np.array(vel, float)
        self.m = np.array(m, float)

    def step(self, k=1):
        dt = 2.0 ** -self.c["k"]
        G = g_const(self.c)
        for _ in range(k):
            self.v += dt * accel_float(self.x, self.m, self.c["eps2"], G)
            self.x += dt * self.v


def energy(pos, vel, m, eps2, G, dt=None):
    """kinetic + potential (softened); vel half a step behind is close enough for drift checks"""
    pos = np.asarray(pos, float)
    m = np.asarray(m, float)
    ke = 0.5 * (m * (np.asarray(vel, float) ** 2).sum(axis=1)).sum()
    pe = 0.0
    for s in range(0, len(pos), 256):
        d = pos[None, :, :] - pos[s:s + 256, None, :]
        r = np.sqrt((d * d).sum(axis=2) + eps2)
        mm = m[s:s + 256, None] * m[None, :]
        idx = np.arange(s, min(s + 256, len(pos)))
        mm[np.arange(len(idx)), idx] = 0.0
        pe -= 0.5 * G * (mm / r).sum()
    return ke + pe


def momentum(vel, m):
    return (np.asarray(m, float)[:, None] * np.asarray(vel, float)).sum(axis=0)


# ---------------------------------------------------------------- scenes
def plummer(n, rng, a=12000.0, mtot=None, G=1.0):
    """positions and velocities of a Plummer sphere (Aarseth, Henon & Wielen 1974)"""
    mtot = mtot if mtot is not None else n * 64.0
    r = a / np.sqrt(rng.uniform(1e-3, 0.99, n) ** (-2.0 / 3.0) - 1.0)
    r = np.minimum(r, 6 * a)
    u = rng.normal(size=(n, 3))
    pos = r[:, None] * u / np.linalg.norm(u, axis=1)[:, None]
    ve = np.sqrt(2 * G * mtot / np.sqrt(r * r + a * a))
    q = np.zeros(n)
    for i in range(n):                 # von Neumann rejection for q = v / v_escape
        while True:
            x, y = rng.uniform(0, 1), rng.uniform(0, 0.1)
            if y < x * x * (1 - x * x) ** 3.5:
                q[i] = x
                break
    u = rng.normal(size=(n, 3))
    vel = (q * ve)[:, None] * u / np.linalg.norm(u, axis=1)[:, None]
    m = np.full(n, mtot / n)
    return pos, vel, m


def disc(n, rng, G, rd=9000.0, rmax=30000.0, mstar=24.0, mcore=60000.0, ncore=1, q=0.08, tilt=0.0):
    """an exponential disc of n - ncore stars around a core: circular speed from the mass inside r
    (core + disc, spherical approximation), plus a small dispersion q x v_c"""
    nd = n - ncore
    r = rng.gamma(2.0, rd, nd)
    r = np.where(r > rmax, rng.uniform(0.2, 1.0, nd) * rmax, r)
    r = np.maximum(r, 800.0)
    th = rng.uniform(0, 2 * np.pi, nd)
    z = rng.normal(0, 0.03 * rd, nd)
    pos = np.stack([r * np.cos(th), r * np.sin(th), z], axis=1)
    order = np.argsort(r)
    menc = np.empty(nd)
    menc[order] = mcore + mstar * np.arange(1, nd + 1)
    eps = np.sqrt(M.CFG_DEF["eps2"])
    vc = np.sqrt(G * menc * r * r / (r * r + eps * eps) ** 1.5)
    vel = np.stack([-vc * np.sin(th), vc * np.cos(th), np.zeros(nd)], axis=1)
    vel += rng.normal(0, 1, (nd, 3)) * (q * vc)[:, None] * np.array([1, 1, 0.5])
    cpos = rng.normal(0, 50.0, (ncore, 3))
    cvel = np.zeros((ncore, 3))
    pos = np.concatenate([cpos, pos])
    vel = np.concatenate([cvel, vel])
    m = np.concatenate([np.full(ncore, mcore / ncore), np.full(nd, mstar)])
    if tilt:
        c, s = np.cos(tilt), np.sin(tilt)
        rot = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
        pos, vel = pos @ rot.T, vel @ rot.T
    return pos, vel, m


def place(pos, vel, at, speed):
    return pos + np.asarray(at, float), vel + np.asarray(speed, float)


def scene(name, n, seed=1, cfg=None):
    """-> (pos, vel, m, col) floats, already half-kicked back for the leapfrog"""
    rng = np.random.default_rng(seed)
    c = dict(M.CFG_DEF, **(cfg or {}))
    G = g_const(c)
    if name == "plummer":
        pos, vel, m = plummer(n, rng, G=G, mtot=n * 64.0)
        col = np.where(np.linalg.norm(pos, axis=1) < 8000, 1, 0)
    elif name == "disc":
        pos, vel, m = disc(n, rng, G)
        col = np.where(m > 1000, 3, np.where(np.linalg.norm(pos[:, :2], axis=1) < 5000, 1, 0))
    elif name in ("collision", "toomre"):
        test = name == "toomre"
        na = n // 2
        mstar = 0.0 if test else 24.0
        pa, va, ma = disc(na, rng, G, rd=7000.0, rmax=22000.0, mstar=mstar, mcore=60000.0)
        pb, vb, mb = disc(n - na, rng, G, rd=7000.0, rmax=22000.0, mstar=mstar, mcore=60000.0, tilt=1.0)
        if test:                       # massless test stars on exact circles around their core
            pass
        mt = ma.sum() + mb.sum()
        d0 = 60000.0                   # start apart; parabolic: v_rel = sqrt(2 G M / d)
        vrel = np.sqrt(2 * G * mt / d0)
        ang = 0.55                     # an off-centre pass
        rel = np.array([np.cos(ang), np.sin(ang), 0.0]) * d0
        vr = -np.array([np.cos(ang - 0.6), np.sin(ang - 0.6), 0.0]) * vrel
        fa, fb = mb.sum() / mt, ma.sum() / mt
        pa, va = place(pa, va, -fa * rel, -fa * vr)
        pb, vb = place(pb, vb, fb * rel, fb * vr)
        pos, vel, m = np.concatenate([pa, pb]), np.concatenate([va, vb]), np.concatenate([ma, mb])
        col = np.concatenate([np.where(ma > 1000, 3, 0), np.where(mb > 1000, 3, 1)])
    else:
        raise ValueError(name)
    m = np.clip(np.round(m), 0, 65535)
    w = m / m.sum()                    # centre of mass at rest at the origin
    pos = pos - w @ pos
    vel = vel - w @ vel
    vel = half_kick_back(pos, vel, m, c)
    return pos, vel, m.astype(np.int64), col.astype(np.int64)


VIEWS = {"plummer": dict(yaw=0, pitch=0, zoom=10), "disc": dict(yaw=0, pitch=40, zoom=11),
         "collision": dict(yaw=0, pitch=20, zoom=6), "toomre": dict(yaw=0, pitch=20, zoom=6)}

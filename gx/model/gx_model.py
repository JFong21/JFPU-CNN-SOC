"""The galaxy simulator's specification: every number the RTL computes, as integers of the RTL's
widths. gx/rtl must give the same star states, framebuffer and VGA pixels bit for bit.

Stars (up to NMAX):
  x, y, z    32-bit signed, 18 integer bits . 14 fraction bits (world units; the force pipelines see
             the top 18 bits, x >> 14, so the world is -131072 .. 131071 units on each axis)
  vx, vy, vz 32-bit signed: x grows by v >> (DS + K) each step
  m          16-bit mass (0: a test star that feels the others but pulls nothing)
  c          2-bit colour class (palette below)

One step (leapfrog, kick then drift):
  a_i = sum_j m_j (p_j - p_i) / (|p_j - p_i|^2 + EPS2)^(3/2)     in 18-bit positions p = x >> 14,
        accumulated as acc (48 bits, 32 fraction bits) through the force pipeline below
  v_i += rnd(acc_i >> (KS + K))        saturating at 32 bits
  x_i += rnd(v_i >> (DS + K))          saturating at 32 bits (the world's edge)
K is the time step exponent (dt = 2^-K): the keyboard's [ and ] change it without touching v.

The force pipeline, for one pair (i, j) (gx/rtl/gx_pipe.sv):
  d   = sat18(p_j - p_i) per axis                           (18-bit signed)
  r2  = dx^2 + dy^2 + dz^2 + EPS2                           (36 bits)
  e   = floor(log2 r2), h = e >> 1, f = the 10 bits after r2's leading one
  T   = TAB[{e & 1, f}] ~ 2^17 r2^-1.5 2^3h                 (17 bits; 2048-entry table)
  F   = (m_j T + 256) >> 9                                   (24 bits)
  P   = F d                                                  (43 bits signed)
  sh  = max(3h - 24, 0)
  acc += (P >> sh) + P[sh - 1]                               (round half up)
so acc = sum m d r^-3 2^32, i.e. 32 fraction bits, exact while EPS2 >= 2^16 (eps >= 256 units:
below that the pipeline's shift would be negative; it stops at 0, so closer pairs pull weaker
than 1/r^2, as if softened more). With K = 0 the gravitational constant in these units is
G = 2^(18 - KS - DS) world units^3 / (mass unit step^2).
"""
import struct

import numpy as np

P = 32                     # force pipelines
NMAX = 8192
MINP = 48                  # shortest pass (clocks): the update of the last pass must be out of the way
PB = 18                    # pipeline position bits
XF = 14                    # fraction bits of x
AF = 32                    # fraction bits of acc
TB = 17                    # table value bits
FSH = 9                    # F = (m T + 256) >> FSH
SH0 = 24                   # sh = max(3h - SH0, 0)  (exact while EPS2 >= 2^16)
ACCW = 48
PORT = 28940

# screen
W, H = 320, 240
TRAILS = [15, 4, 2, 1]     # the level lost per frame by trail setting
ZMAX = 63
BASE_COL = [(150, 190, 255), (255, 200, 110), (255, 110, 150), (255, 255, 255)]

CFG_DEF = dict(eps2=1 << 18, ks=8, ds=2, k=0, spf=0)   # (a disc keeps its energy to 1e-4 over 800 steps)
VIEW_DEF = dict(yaw=0, pitch=40, zoom=8, trails=0, pu=0, pv=0)


def s(v, w):
    """v as a w-bit two's complement number (numpy or int)"""
    m = 1 << w
    if isinstance(v, np.ndarray):
        v = v.astype(np.int64) & (m - 1)
        return np.where(v >= m >> 1, v - m, v)
    v &= m - 1
    return v - m if v >= m >> 1 else v


def sat(v, w):
    lo, hi = -(1 << (w - 1)), (1 << (w - 1)) - 1
    return np.clip(v, lo, hi) if isinstance(v, np.ndarray) else max(lo, min(hi, v))


def rshr(v, sh):
    """round half up of v / 2^sh: (v >> sh) + bit sh-1 (sh = 0: v); works on numpy arrays"""
    v = np.asarray(v, np.int64)
    sh = np.asarray(sh, np.int64)
    q = v >> sh
    r = np.where(sh > 0, (v >> np.maximum(sh - 1, 0)) & 1, 0)
    return q + r


def make_table():
    t = np.zeros(2048, np.int64)
    for par in (0, 1):
        for f in range(1024):
            g = (1.0 + (f + 0.5) / 1024.0) ** -1.5 * (2.0 ** -1.5 if par else 1.0)
            t[par * 1024 + f] = min(int(round(g * (1 << TB))), (1 << TB) - 1)
    return t


TAB = make_table()


def ilog2(r2):
    """floor(log2 r2) for r2 >= 1, 0 for r2 = 0 (numpy int64 arrays)"""
    r2 = np.asarray(r2, np.int64)
    e = np.zeros(r2.shape, np.int64)
    v = r2.copy()
    for b in (32, 16, 8, 4, 2, 1):
        big = v >= (1 << b)
        e = np.where(big, e + b, e)
        v = np.where(big, v >> b, v)
    return e


def pair_terms(pi, pj, mj, eps2):
    """the force pipeline for every pair: pi (ni, 3), pj (nj, 3) 18-bit positions, mj (nj,)
    -> contributions (ni, nj, 3) as the accumulator adds them, plus the intermediates for checks"""
    d = sat(pj[None, :, :].astype(np.int64) - pi[:, None, :].astype(np.int64), PB)
    r2 = (d * d).sum(axis=2) + eps2
    e = ilog2(r2)
    f = ((r2 << (35 - e)) >> 25) & 1023
    idx = ((e & 1) << 10) | f
    h = e >> 1
    T = TAB[idx]
    F = (mj[None, :].astype(np.int64) * T + 256) >> FSH
    sh = np.maximum(3 * h - SH0, 0)
    Pm = F[:, :, None] * d
    c = rshr(Pm, sh[:, :, None])
    return c, dict(d=d, r2=r2, e=e, idx=idx, T=T, F=F, sh=sh, P=Pm)


def accel(pos18, m, eps2, ni_chunk=64):
    """acc (n, 3) for all stars, exactly as the pipelines accumulate it"""
    n = len(pos18)
    acc = np.zeros((n, 3), np.int64)
    for a in range(0, n, ni_chunk):
        c, _ = pair_terms(pos18[a:a + ni_chunk], pos18, m, eps2)
        acc[a:a + ni_chunk] = c.sum(axis=1)
    return s(acc, ACCW)


def chk_ranges(pos18, m, eps2):
    """every intermediate fits the width the RTL gives it (raises AssertionError if not)"""
    c, t = pair_terms(pos18, pos18, m, eps2)
    assert t["r2"].max() < 1 << 36 and t["r2"].min() >= 0
    assert t["e"].max() <= 35
    assert t["T"].max() < 1 << TB and t["T"].min() > 0
    assert t["F"].max() < 1 << 24
    assert np.abs(t["P"]).max() < 1 << 42
    assert t["sh"].max() <= 63
    tot = c.sum(axis=1)
    assert np.abs(tot).max() < 1 << (ACCW - 1)


class Sim:
    """the engine's state and its steps"""

    def __init__(self, n=0):
        self.x = np.zeros((NMAX, 3), np.int64)
        self.v = np.zeros((NMAX, 3), np.int64)
        self.m = np.zeros(NMAX, np.int64)
        self.c = np.zeros(NMAX, np.int64)
        self.n = n
        self.cfg = dict(CFG_DEF)
        self.steps = 0

    def load(self, i, recs):
        for k, r in enumerate(recs):
            self.x[i + k] = r["x"]
            self.v[i + k] = r["v"]
            self.m[i + k] = r["m"]
            self.c[i + k] = r["c"]

    def set_n(self, n):
        self.n = n
        self.steps = 0

    def pos18(self):
        return self.x[:self.n] >> XF

    def step(self, nsteps=1):
        c = self.cfg
        for _ in range(nsteps):
            n = self.n
            a = accel(self.pos18(), self.m[:n], c["eps2"])
            ks = min(c["ks"] + c["k"], 63)
            ds = min(c["ds"] + c["k"], 63)
            v = sat(self.v[:n] + rshr(a, ks), 32)
            x = sat(self.x[:n] + rshr(v, ds), 32)
            self.v[:n] = v
            self.x[:n] = x
            self.steps += 1

    def recs(self, i, cnt):
        return [dict(x=tuple(int(t) for t in self.x[i + k]), v=tuple(int(t) for t in self.v[i + k]),
                     m=int(self.m[i + k]), c=int(self.c[i + k])) for k in range(cnt)]


def step_clocks(n, p=P):
    """clocks the pipelines stream in one step (passes x max(n, MINP)), without the per-step overhead"""
    return -(-n // p) * max(n, MINP)


LAT = 31                   # last star of a step's last pass -> its update written: 24 to the sums, P + 7


def step_time(n, p=P):
    """a step's clocks as the engine counts them (step_clk): the first stars to the pipelines (PRE),
    the passes, and the last pass's sums shifted out and written (when longer than the pass's padding)"""
    if n == 0:
        return 2
    ln = max(n, MINP)
    return min(n, p) + step_clocks(n, p) + max(1, LAT + p - (ln - n))


# ---------------------------------------------------------------- view and picture
SIN = np.array([int(round(np.sin(2 * np.pi * a / 256) * 65536)) for a in range(256)], np.int64)
COS = np.array([SIN[(a + 64) & 255] for a in range(256)], np.int64)
ZM = np.array([int(round(65536 * 2 ** (i / 8))) for i in range(8)], np.int64)


def zoom_z(z):
    """Z = zoom x 2^26 (zoom 2^-10 at z = 0, x 2^(1/8) a step)"""
    return int(ZM[z & 7]) << (z >> 3)


def matrix(view):
    """the projection rows (r00, r01, r10, r11, r12) and the pan offsets (ou, ov), as gx_view
    computes them (exact integer products, floor shifts)"""
    Z = zoom_z(view["zoom"])
    sy, cy = int(SIN[view["yaw"]]), int(COS[view["yaw"]])
    sp, cp = int(SIN[view["pitch"]]), int(COS[view["pitch"]])
    r00 = (Z * cy) >> 16
    r01 = -((Z * sy) >> 16)
    r10 = (Z * ((cp * sy) >> 16)) >> 16
    r11 = (Z * ((cp * cy) >> 16)) >> 16
    r12 = -((Z * sp) >> 16)
    ou = Z * view["pu"]
    ov = Z * view["pv"]
    return (r00, r01, r10, r11, r12, ou, ov)


def project(pos18, view):
    """screen x, y of each star (any value; on screen when 0 <= x < W, 0 <= y < H)"""
    r00, r01, r10, r11, r12, ou, ov = matrix(view)
    p = np.asarray(pos18, np.int64)
    u = (r00 * p[:, 0] + r01 * p[:, 1] - ou) >> 26
    v = (r10 * p[:, 0] + r11 * p[:, 1] + r12 * p[:, 2] - ov) >> 26
    return W // 2 + u, H // 2 - 1 - v


def render(fb, pos18, col, view):
    """write each on-screen star (in index order) into the framebuffer as {c, 15}"""
    sx, sy = project(pos18, view)
    on = (sx >= 0) & (sx < W) & (sy >= 0) & (sy < H)
    a = (sy[on] * W + sx[on])[::-1]
    c = np.asarray(col, np.int64)[on][::-1]
    a, first = np.unique(a, return_index=True)                 # the last star on a pixel wins
    fb[a] = (c[first] << 4) | 15
    return fb


def decay(fb, trails):
    d = TRAILS[trails]
    lv = np.maximum((fb & 15) - d, 0)
    return (fb & 0x30) | lv


def palette():
    """64 entries: {c, level} -> 12-bit RGB444"""
    out = []
    for c in range(4):
        for lv in range(16):
            r, g, b = (int(v * lv / 15.0 + 0.5) >> 4 for v in BASE_COL[c])
            out.append((r << 8) | (g << 4) | b)
    return np.array(out, np.int64)


PAL = palette()


def screen(fb):
    """the 640 x 480 picture the VGA port shows of a framebuffer: 12-bit pixels, each 2 x 2"""
    img = PAL[fb.reshape(H, W)]
    return np.repeat(np.repeat(img, 2, axis=0), 2, axis=1)


def to_rgb(img12):
    r = ((img12 >> 8) & 15) * 17
    g = ((img12 >> 4) & 15) * 17
    b = (img12 & 15) * 17
    return np.stack([r, g, b], axis=-1).astype(np.uint8)


# ---------------------------------------------------------------- keyboard (once a frame)
KEYS = ["yaw_l", "yaw_r", "pit_u", "pit_d", "pan_l", "pan_r", "pan_u", "pan_d", "zoom_i", "zoom_o"]


def view_frame(view, held, frame):
    """apply the held keys at a frame's start (gx_view): yaw/pitch a step a frame, zoom a step
    every 4th frame, pan by 2 pixels' worth of world"""
    v = dict(view)
    v["yaw"] = (v["yaw"] + held.get("yaw_r", 0) - held.get("yaw_l", 0)) & 255
    v["pitch"] = (v["pitch"] + held.get("pit_u", 0) - held.get("pit_d", 0)) & 255
    if frame & 3 == 0:
        v["zoom"] = max(0, min(ZMAX, v["zoom"] + held.get("zoom_i", 0) - held.get("zoom_o", 0)))
    st = 1 << (11 - (v["zoom"] >> 3))
    lim = (1 << 17) - 1
    v["pu"] = max(-lim, min(lim, v["pu"] + st * (held.get("pan_r", 0) - held.get("pan_l", 0))))
    v["pv"] = max(-lim, min(lim, v["pv"] + st * (held.get("pan_u", 0) - held.get("pan_d", 0))))
    return v


# ---------------------------------------------------------------- the network protocol
REC = 28
LMAX = 52
STATS = ["steps", "n", "flags", "step_clk", "sps", "frames", "loaded", "dgrams", "bad", "replies",
         "eps2", "cfg", "view", "pu", "pv", "stack"]


def rec_bytes(r):
    return struct.pack(">iiiiiiHBB", *r["x"], *r["v"], r["m"], r["c"], 0)


def parse_rec(b):
    t = struct.unpack(">iiiiiiHBB", b)
    return dict(x=t[0:3], v=t[3:6], m=t[6], c=t[7] & 3)


def load_dgram(i, recs):
    assert 1 <= len(recs) <= LMAX
    return b"L\0" + struct.pack(">HB", i, len(recs)) + b"\0" + b"".join(rec_bytes(r) for r in recs)


def dump_dgram(i, cnt):
    return b"D\0" + struct.pack(">HB", i, cnt)


def parse_dump(pl):
    assert pl[:3] == b"GXD"
    cnt = pl[3]
    i = struct.unpack(">H", pl[4:6])[0]
    assert len(pl) == 6 + REC * cnt, (len(pl), cnt)
    return i, [parse_rec(pl[6 + REC * k:6 + REC * (k + 1)]) for k in range(cnt)]


def n_dgram(n):
    return b"N\0" + struct.pack(">H", n)


def cfg_dgram(cfg):
    c = dict(CFG_DEF, **cfg)
    return b"C\0" + struct.pack(">IBBBB", c["eps2"], c["ks"], c["ds"], c["k"], c["spf"])


def view_dgram(view):
    v = dict(VIEW_DEF, **view)
    return b"V\0" + struct.pack(">BBBBii", v["yaw"], v["pitch"], v["zoom"], v["trails"], v["pu"], v["pv"])


def step_dgram(n):
    return b"S\0" + struct.pack(">H", n)


def parse_stats(pl):
    assert pl[:3] == b"GXS" and len(pl) == 3 + 4 * len(STATS), (pl[:3], len(pl))
    vals = struct.unpack(">%dI" % len(STATS), pl[3:])
    d = dict(zip(STATS, vals))
    f = d["flags"]
    d["run"] = f & 1
    d["idle"] = (f >> 1) & 1
    d["stepping"] = (f >> 2) & 1
    c = d["cfg"]
    d["ks"], d["ds"], d["k"], d["spf"] = (c >> 24) & 63, (c >> 16) & 63, (c >> 8) & 7, c & 255
    vw = d["view"]
    d["yaw"], d["pitch"], d["zoom"], d["trails"] = (vw >> 24) & 255, (vw >> 16) & 255, (vw >> 8) & 63, vw & 3
    d["pu"] = s(d["pu"], 32)
    d["pv"] = s(d["pv"], 32)
    return d


def view_of(st):
    return dict(yaw=st["yaw"], pitch=st["pitch"], zoom=st["zoom"], trails=st["trails"], pu=st["pu"], pv=st["pv"])

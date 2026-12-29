"""Bit-exact reference model of the hardware ray tracer (rtrace/).

Every number is an integer with a fixed binary point, exactly as the RTL holds it, and every
shift is the RTL's arithmetic shift (Python >> on negative numbers floors, like Verilog >>>).
The model renders whole frames with numpy (one array element per pixel) so a 320x240 frame
takes seconds; the RTL must produce the same pixels bit for bit.

Number formats (Qm.n = n fraction bits):
    positions, distances t      signed, 12 fraction bits (1/4096 m), 24 bits
    directions, normals, dots   signed, 16 fraction bits, 18 bits (1.0 = 65536)
    camera-plane vectors        signed, 24 fraction bits (per-pixel steps are tiny)
    colours                     8 bits per channel; accumulated with 4 extra fraction bits
    weights, reflectivity       0..256 (8 fraction bits)

One pixel: a primary ray, tested against every sphere and the floor; at the nearest hit a
shadow ray towards the sun (skipped when the surface faces away), then a reflected ray if the
material is reflective (up to max_bounce times); a ray that hits nothing shows the sky.

    python3 rt_model.py            self-checks + writes ../build/model_default.png
"""
import math
import os

import numpy as np

FP = 12                       # position / distance fraction bits
FD = 16                       # direction fraction bits
ONE_D = 1 << FD
TMAX = (1 << 23) - 1          # "no hit yet"
TMAX_PLANE = 1 << 19          # the floor is drawn out to 128 m (beyond: sky)
EPS_T = 4                     # a hit must be further than ~1 mm from the ray origin
HMAX = 1 << 16                # |h| components of 16 m or more: a miss (radius < 16 m)
N_SPH = 8                     # sphere slots
WORLD = 60 << FP              # the camera stays within +-60 m in x and z
CAM_YMIN, CAM_YMAX = 1 << (FP - 2), 30 << FP
PITCH_MAX = 160               # angles: 1024 per turn

AMB = 11796                   # ambient light, 0.18 (Q.16)
SUN_COS = 65514               # sun disc radius ~1.5 degrees
SKY_HOR = (170, 200, 235)
SKY_ZEN = (40, 90, 200)
SUN_C = (255, 250, 230)
FOG_T0 = 1 << 18              # 64 m: the floor fades into the horizon colour from here
BAYER = [[0, 8, 2, 10], [12, 4, 14, 6], [3, 11, 1, 9], [15, 7, 13, 5]]

YAW_STEP, PITCH_STEP = 3, 2   # per vsync while a key is held
SPEED = 205                   # 0.05 m per vsync

# --- tables ---------------------------------------------------------------------------------
SIN = [int(round(math.sin(2 * math.pi * a / 1024) * ONE_D)) for a in range(1024)]
RSQ = [int(round(ONE_D / math.sqrt(1 + (i + 0.5) / 256))) for i in range(256)]


def sin_q(a):
    return SIN[a & 1023]


def cos_q(a):
    return SIN[(a + 256) & 1023]


def isqrt(x):
    """floor(sqrt(x)) for non-negative int64 arrays (exact)."""
    x = np.asarray(x, dtype=np.int64)
    r = np.floor(np.sqrt(x.astype(np.float64))).astype(np.int64)
    r = np.where(r * r > x, r - 1, r)
    r = np.where(r * r > x, r - 1, r)
    r = np.where((r + 1) * (r + 1) <= x, r + 1, r)
    return r


def chk(v, bits, signed=True, what=""):
    """The RTL holds v in this many bits: fail if the model ever needs more."""
    v = np.asarray(v)
    lo, hi = (-(1 << (bits - 1)), (1 << (bits - 1)) - 1) if signed else (0, (1 << bits) - 1)
    if v.size and (v.min() < lo or v.max() > hi):
        raise OverflowError("%s out of %d-bit range: %d..%d" % (what, bits, v.min(), v.max()))
    return v


# --- the scene ------------------------------------------------------------------------------
def fx(m):
    """metres -> Q.12"""
    return int(round(m * (1 << FP)))


def unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(int(round(c / n * ONE_D)) for c in v)


LIGHT = unit((-0.5, 1.0, -0.4))


class Sphere:
    def __init__(self, c, r, col, refl, spec):
        assert 0.5 < r < 15.9
        self.c = [fx(v) for v in c]
        self.r = r
        self.col, self.refl, self.spec = col, refl, spec

    @property
    def r2(self):
        return int(round(self.r * self.r * (1 << FP)))

    @property
    def inv_r(self):
        return int(round(ONE_D / self.r))


# the default scene: slot, centre (m), radius, colour, reflectivity 0..256, specular 0..255
DEFAULT_SPHERES = [
    Sphere((0.0, 2.0, 4.0), 2.0, (235, 235, 235), 192, 255),     # big mirror
    Sphere((-3.5, 1.0, 2.0), 1.0, (220, 40, 40), 38, 200),       # red
    Sphere((3.5, 1.0, 2.0), 1.0, (40, 200, 60), 38, 200),        # green
    Sphere((-1.8, 0.6, 0.0), 0.6, (50, 80, 230), 77, 230),       # blue
    Sphere((2.0, 0.7, 0.0), 0.7, (240, 200, 40), 26, 120),       # yellow, bounces
    Sphere((4.5, 1.0, 4.0), 0.6, (255, 160, 60), 128, 255),      # orange, orbits the mirror
    Sphere((-6.0, 3.0, 9.0), 3.0, (150, 70, 200), 26, 80),       # purple, far
    Sphere((5.0, 0.8, 7.0), 0.8, (200, 220, 255), 218, 255),     # chrome
]
PLANE_C0, PLANE_C1, PLANE_REFL = (40, 40, 48), (210, 210, 200), 51
ORB_C, ORB_R, ORB_Y = (fx(0.0), fx(4.0)), fx(4.5), fx(1.0)      # orbit of slot 5
BOUNCE_Y0, BOUNCE_H = fx(0.7), fx(1.5)                          # bounce of slot 4


class Scene:
    """What the RTL's scene registers hold for one frame."""

    def __init__(self, spheres=None, n=None, plane=(PLANE_C0, PLANE_C1, PLANE_REFL), light=LIGHT):
        sp = DEFAULT_SPHERES if spheres is None else spheres
        self.n = len(sp) if n is None else n
        self.c = [list(s.c) for s in sp] + [[0, 0, 0]] * (N_SPH - len(sp))
        self.r2 = [s.r2 for s in sp] + [0] * (N_SPH - len(sp))
        self.inv_r = [s.inv_r for s in sp] + [0] * (N_SPH - len(sp))
        self.col = [s.col for s in sp] + [(0, 0, 0)] * (N_SPH - len(sp))
        self.refl = [s.refl for s in sp] + [0] * (N_SPH - len(sp))
        self.spec = [s.spec for s in sp] + [0] * (N_SPH - len(sp))
        self.plane = plane
        self.light = light


def animate(scene, phase):
    """The animated spheres at a vsync count (rt_scene.sv does the same once per frame)."""
    a = (phase * 3) & 1023
    scene.c[5] = [ORB_C[0] + ((ORB_R * cos_q(a)) >> 16), ORB_Y, ORB_C[1] + ((ORB_R * sin_q(a)) >> 16)]
    b = (phase * 5) & 511                     # |sin| repeats every half turn
    scene.c[4][1] = BOUNCE_Y0 + ((BOUNCE_H * sin_q(b)) >> 16)
    return scene


def default_scene(phase=0):
    return animate(Scene(), phase)


# --- the camera -----------------------------------------------------------------------------
class Camera:
    def __init__(self, pos=(fx(0.0), fx(1.6), fx(-6.0)), yaw=0, pitch=0):
        self.pos = list(pos)
        self.yaw, self.pitch = yaw, pitch

    def copy(self):
        return Camera(self.pos, self.yaw, self.pitch)

    def __repr__(self):
        return "Camera(%r, %d, %d)" % (self.pos, self.yaw, self.pitch)


def pixh(w):
    """Half-pixel step on the image plane (Q.24) for a 60-degree horizontal field of view."""
    return int(round(math.tan(math.radians(30)) / w * (1 << 24)))


def basis(cam, ph):
    """Per-frame camera vectors: forward (Q.16) and the right/up half-pixel steps (Q.24)."""
    sy, cy = sin_q(cam.yaw), cos_q(cam.yaw)
    sp, cp = sin_q(cam.pitch), cos_q(cam.pitch)
    fwd = ((sy * cp) >> 16, sp, (cy * cp) >> 16)
    right = (cy, 0, -sy)
    up = ((-sy * sp) >> 16, cp, (-cy * sp) >> 16)
    rs = tuple((r * ph) >> 16 for r in right)
    us = tuple((u * ph) >> 16 for u in up)
    return fwd, rs, us


def update_camera(cam, keys, n):
    """Keys held this frame -> new camera after n vsyncs (rt_scene.sv's frame-start step).
    keys: dict of booleans fwd back left right (strafe) yl yr (turn) pu pd (pitch) up down."""
    k = lambda nm: 1 if keys.get(nm) else 0            # noqa: E731
    sy, cy = sin_q(cam.yaw), cos_q(cam.yaw)
    fxs, fzs = (sy * SPEED) >> 16, (cy * SPEED) >> 16
    mvf, mvs, mvy = k("fwd") - k("back"), k("right") - k("left"), k("up") - k("down")
    c = cam.copy()
    c.pos[0] = min(WORLD, max(-WORLD, c.pos[0] + n * (mvf * fxs + mvs * fzs)))
    c.pos[2] = min(WORLD, max(-WORLD, c.pos[2] + n * (mvf * fzs - mvs * fxs)))
    c.pos[1] = min(CAM_YMAX, max(CAM_YMIN, c.pos[1] + n * mvy * SPEED))
    c.yaw = (c.yaw + n * YAW_STEP * (k("yr") - k("yl"))) & 1023
    c.pitch = min(PITCH_MAX, max(-PITCH_MAX, c.pitch + n * PITCH_STEP * (k("pu") - k("pd"))))
    if keys.get("home"):
        c = Camera()
    return c


# --- the per-pixel pipeline (vectorized over pixels) ----------------------------------------
def primary(cam, w, h, ph):
    """GEN pass: one unit direction per pixel (Q.16), origin = camera."""
    fwd, rs, us = basis(cam, ph)
    y, x = np.mgrid[0:h, 0:w].astype(np.int64)
    px = 2 * x - (w - 1)
    py = (h - 1) - 2 * y
    vs = []
    for k in range(3):
        v = (fwd[k] << 8) + px * rs[k] + py * us[k]           # Q.24
        chk(v, 27, what="v")
        vs.append(v >> 8)                                     # Q.16
    for v in vs:
        chk(v, 18, what="vs")
    q = (vs[0] * vs[0] + vs[1] * vs[1] + vs[2] * vs[2]) >> 16
    i = np.clip((q - ONE_D) >> 8, 0, 255)
    y0 = np.asarray(RSQ, dtype=np.int64)[i]
    e = (y0 * y0) >> 16
    hh = (q * e) >> 16
    y1 = (y0 * (3 * ONE_D - hh)) >> 17
    chk(y1, 18, False, "y1")
    d = [(v * y1) >> 16 for v in vs]
    o = [np.full(x.shape, cam.pos[k], dtype=np.int64) for k in range(3)]
    return o, d


def sphere_t(o, d, c, r2, inside=False):
    """t of the nearest intersection beyond EPS_T, or TMAX for a miss (rt_sphere.sv).
    With inside=True also returns whether that hit is the far root t1 (the origin is inside the
    sphere: the surface is seen from within, so the normal must point at the centre).

    b = oc.d is where the ray passes closest to the centre; h = oc - b d is the vector from
    the centre to that closest point, so r^2 - |h|^2 is the (half chord)^2. This form never
    subtracts two big squares (b^2 - |oc|^2 loses ~1 cm at 7 m in this number format)."""
    oc = [o[k] - c[k] for k in range(3)]
    for v in oc:
        chk(v, 22, what="oc")
    b = (oc[0] * d[0] + oc[1] * d[1] + oc[2] * d[2]) >> 16
    chk(b, 23, what="b")
    h = [oc[k] - ((b * d[k]) >> 16) for k in range(3)]
    far = (np.abs(h[0]) >= HMAX) | (np.abs(h[1]) >= HMAX) | (np.abs(h[2]) >= HMAX)
    h = [np.where(far, 0, v) for v in h]
    hh = (h[0] * h[0] + h[1] * h[1] + h[2] * h[2]) >> 12
    disc = r2 - hh
    s = isqrt(np.maximum(disc, 0) << 12)
    t0, t1 = -b - s, -b + s
    t = np.where(t0 > EPS_T, t0, np.where(t1 > EPS_T, t1, TMAX))
    miss = (disc < 0) | far
    t = np.where(miss, TMAX, t)
    t = np.minimum(t, TMAX)
    if inside:
        return t, ~miss & (t0 <= EPS_T) & (t1 > EPS_T) & (t < TMAX)
    return t


def plane_t(o, d):
    """t where the ray meets the floor y = 0, or TMAX (rt_plane.sv: restoring divider)."""
    oy, dy = o[1], d[1]
    num = oy << 16
    den = -dy
    ok = (dy < 0) & (oy > 0)
    chk(np.where(ok, num, 0), 37, False, "plane num")
    safe = np.where(ok, den, 1)
    ok &= num < (safe << 19)
    t = np.where(ok, num // safe, TMAX)
    return np.where(ok & (t > EPS_T), t, TMAX)


def test_all(scene, o, d, shadow, active, spp=2):
    """The TEST passes, spp spheres (and the floor) per pass: nearest hit (camera rays) or any
    hit (shadow rays, which stop at the end of the pass that found one). Returns best t, hit id
    (0 none, 1 floor, 2+k sphere k) and passes used per pixel. Candidates are taken in the
    order floor, sphere 0, 1, 2 ... with a strict <, so spp changes only the pass count.
    Camera rays also return, per pixel, whether the nearest hit is seen from inside its sphere."""
    shp = o[0].shape
    best = np.full(shp, TMAX, dtype=np.int64)
    bid = np.zeros(shp, dtype=np.int64)
    bin_ = np.zeros(shp, dtype=bool)
    passes = np.zeros(shp, dtype=np.int64)
    live = active.copy()
    pt = plane_t(o, d)
    for k0 in range(0, max(1, scene.n), spp):
        passes += live
        if shadow:
            hit = pt < TMAX
            for k in range(k0, min(k0 + spp, scene.n)):
                hit = hit | (sphere_t(o, d, scene.c[k], scene.r2[k]) < TMAX)
            bid = np.where(live & hit, 1, bid)
            live = live & ~hit
        else:
            sel = live & (pt < best)
            best = np.where(sel, pt, best)
            bid = np.where(sel, 1, bid)
            bin_ = np.where(sel, False, bin_)
            for k in range(k0, min(k0 + spp, scene.n)):
                st, si = sphere_t(o, d, scene.c[k], scene.r2[k], inside=True)
                sel = live & (st < best)
                best = np.where(sel, st, best)
                bid = np.where(sel, 2 + k, bid)
                bin_ = np.where(sel, si, bin_)
    if shadow:
        return best, bid, passes
    return best, bid, passes, bin_


def lut(table, idx):
    return np.asarray(table, dtype=np.int64)[idx]


def shade(scene, o, d, t, bid, inside=None):
    """SHADE pass at a hit: point, normal, base colour, light terms, reflected direction and
    the origin of the next rays (nudged 1/64 m off the surface along the normal). A sphere seen
    from inside (camera or bounce origin within it) gets the inward normal: 1/r negated."""
    p = [o[k] + ((t * d[k]) >> 16) for k in range(3)]
    for v in p:
        chk(v, 24, what="p")
    k = np.clip(bid - 2, 0, N_SPH - 1)
    sph = bid >= 2
    n = []
    for a in range(3):
        rel = p[a] - lut([c[a] for c in scene.c], k)
        rel = np.where(sph, rel, 0)
        chk(rel, 20, what="p-c")
        ir = lut(scene.inv_r, k)
        if inside is not None:
            ir = np.where(inside, -ir, ir)
        na = (rel * ir) >> 12
        n.append(np.where(sph, chk(na, 18, what="n"), ONE_D if a == 1 else 0))
    L = scene.light
    diff = np.maximum((n[0] * L[0] + n[1] * L[1] + n[2] * L[2]) >> 16, 0)
    dn = (d[0] * n[0] + d[1] * n[1] + d[2] * n[2]) >> 16
    rr = [d[a] - ((dn * n[a]) >> 15) for a in range(3)]
    for v in rr:
        chk(v, 18, what="r")
    # the mirror ray's length drifts from 1 by ~1e-3 (n is only that exact); left alone the
    # error grows with every bounce (the sphere test assumes |d| = 1), so one Newton step
    # from 1 pulls it back: r * (3 - |r|^2) / 2
    q = (rr[0] * rr[0] + rr[1] * rr[1] + rr[2] * rr[2]) >> 16
    g = 3 * ONE_D - q
    r = [(v * g) >> 17 for v in rr]
    for v in r:
        chk(v, 18, what="r unit")
    sr = np.clip((rr[0] * L[0] + rr[1] * L[1] + rr[2] * L[2]) >> 16, 0, ONE_D)   # rr is not quite unit
    sp = sr
    for _ in range(5):                       # (r.L)^32
        sp = (sp * sp) >> 16
    chk(sp, 17, False, "sp")
    # floor: checker of 1 m squares, contrast fading to the average by 64 m
    chkr = ((p[0] >> 12) ^ (p[2] >> 12)) & 1
    fw = np.maximum(256 - (t >> 10), 0)
    c0, c1, prefl = scene.plane
    base = []
    for a in range(3):
        avg, hd = (c0[a] + c1[a]) >> 1, (c1[a] - c0[a]) >> 1
        off = (hd * fw) >> 8
        fl = np.where(chkr == 1, avg + off, avg - off)
        base.append(np.where(sph, lut([c[a] for c in scene.col], k), fl))
    refl = np.where(sph, lut(scene.refl, k), prefl)
    spec = np.where(sph, lut(scene.spec, k), 0)
    fog = np.where(sph, 0, np.clip((t - FOG_T0) >> 10, 0, 256))
    o2 = [p[a] + (n[a] >> 10) for a in range(3)]
    return dict(o2=o2, r=r, diff=diff, sp=sp, base=base, refl=refl, spec=spec, fog=fog)


def sky(scene, d):
    L = scene.light
    up = np.maximum(d[1], 0)
    dl = (d[0] * L[0] + d[1] * L[1] + d[2] * L[2]) >> 16
    out = []
    for a in range(3):
        c = SKY_HOR[a] + (((SKY_ZEN[a] - SKY_HOR[a]) * up) >> 16)
        out.append(np.where(dl >= SUN_COS, SUN_C[a], c))
    return out


def render(scene, cam, w=320, h=240, ph=None, max_bounce=2, shadows=True, stats=False, spp=2):
    """The frame the RTL writes: (h, w, 3) array of 4-bit colour values (after dithering)."""
    ph = pixh(w) if ph is None else ph
    o, d = primary(cam, w, h, ph)
    shp = o[0].shape
    acc = [np.zeros(shp, dtype=np.int64) for _ in range(3)]
    wgt = np.full(shp, 256, dtype=np.int64)
    live = np.ones(shp, dtype=bool)
    passes = np.ones(shp, dtype=np.int64)                 # GEN
    bounce = 0
    while live.any():
        t, bid, np_, ins = test_all(scene, o, d, False, live, spp)
        passes += np_ + live                              # tests + SHADE
        miss = live & (bid == 0)
        sk = sky(scene, d)
        for a in range(3):
            acc[a] = acc[a] + np.where(miss, (wgt * sk[a]) >> 4, 0)
        hit = live & (bid != 0)
        if not hit.any():
            break
        s = shade(scene, o, d, np.where(hit, t, 0), bid, ins & hit)
        need = hit & (s["diff"] > 0) & shadows
        L = scene.light
        dl = [np.full(shp, L[a], dtype=np.int64) for a in range(3)]
        _, sbid, sp_ = test_all(scene, s["o2"], dl, True, need, spp)
        passes += sp_ + hit                               # shadow tests + SHADE2
        occ = (sbid != 0) | (s["diff"] == 0)
        lit = np.where(occ, 0, s["diff"])
        inten = AMB + (((ONE_D - AMB) * lit) >> 16)
        more = hit & (s["refl"] > 0) & (bounce < max_bounce)
        keff = np.where(more, s["refl"], 0)
        for a in range(3):
            loc = ((s["base"][a] * inten) >> 16) + np.where(occ, 0, (s["spec"] * s["sp"]) >> 16)
            loc = loc + (((SKY_HOR[a] - loc) * s["fog"]) >> 8)
            chk(np.where(hit, loc, 0), 11, what="loc")
            acc[a] = acc[a] + np.where(hit, (wgt * (256 - keff) * loc) >> 12, 0)
        wgt = np.where(more, (wgt * keff) >> 8, wgt)
        more &= wgt > 0
        o = [np.where(more, s["o2"][a], o[a]) for a in range(3)]
        d = [np.where(more, s["r"][a], d[a]) for a in range(3)]
        live = more
        bounce += 1
    y, x = np.mgrid[0:h, 0:w]
    bay = np.asarray(BAYER)[y & 3, x & 3]
    img = np.zeros((h, w, 3), dtype=np.uint8)
    for a in range(3):
        chk(acc[a], 14, False, "acc")
        c8 = np.minimum(acc[a] >> 4, 255)
        img[..., a] = np.minimum((c8 + bay) >> 4, 15)
    if stats:
        return img, passes
    return img


def to_png(img4, path, scale=1):
    from PIL import Image
    im = Image.fromarray((img4.astype(np.uint8) * 17))
    if scale != 1:
        im = im.resize((im.width * scale, im.height * scale), Image.NEAREST)
    im.save(path)


# --- a floating-point renderer of the same scene (accuracy reference) -----------------------
def render_float(scene, cam, w=320, h=240, max_bounce=2, shadows=True):
    """Same scene and rules in double precision, no dithering: 8-bit colours (h, w, 3)."""
    S = 1.0 / (1 << FP)
    L = np.array(scene.light, dtype=float) / ONE_D
    L /= np.linalg.norm(L)
    yaw, pitch = 2 * math.pi * cam.yaw / 1024, 2 * math.pi * cam.pitch / 1024
    fwd = np.array([math.sin(yaw) * math.cos(pitch), math.sin(pitch), math.cos(yaw) * math.cos(pitch)])
    right = np.array([math.cos(yaw), 0, -math.sin(yaw)])
    up = np.cross(fwd, right)
    tn = math.tan(math.radians(30)) / w
    y, x = np.mgrid[0:h, 0:w].astype(float)
    px, py = 2 * x - (w - 1), (h - 1) - 2 * y
    d = fwd[None, None, :] + (px * tn)[..., None] * right + (py * tn)[..., None] * up
    d /= np.linalg.norm(d, axis=-1, keepdims=True)
    o = np.broadcast_to(np.array(cam.pos, dtype=float) * S, d.shape).copy()
    cs = [np.array(c, dtype=float) * S for c in scene.c[:scene.n]]
    rs = [math.sqrt(r2 * S) for r2 in scene.r2[:scene.n]]

    def hits(o, d, any_hit):
        best = np.full(o.shape[:2], np.inf)
        bid = np.zeros(o.shape[:2], dtype=int)
        ins = np.zeros(o.shape[:2], dtype=bool)
        with np.errstate(divide="ignore", invalid="ignore"):
            tp = np.where((d[..., 1] < 0) & (o[..., 1] > 0), -o[..., 1] / d[..., 1], np.inf)
        tp = np.where((tp > EPS_T * S) & (tp < TMAX_PLANE * S), tp, np.inf)
        sel = tp < best
        best, bid = np.where(sel, tp, best), np.where(sel, 1, bid)
        ins = np.where(sel, False, ins)
        for k, (c, r) in enumerate(zip(cs, rs)):
            oc = o - c
            b = (oc * d).sum(-1)
            disc = b * b - (oc * oc).sum(-1) + r * r
            s = np.sqrt(np.maximum(disc, 0))
            t0, t1 = -b - s, -b + s
            t = np.where(t0 > EPS_T * S, t0, np.where(t1 > EPS_T * S, t1, np.inf))
            t = np.where(disc < 0, np.inf, t)
            sel = t < best
            best, bid = np.where(sel, t, best), np.where(sel, 2 + k, bid)
            ins = np.where(sel, t0 <= EPS_T * S, ins)
        return best, bid, ins

    acc = np.zeros(d.shape)
    wgt = np.ones(d.shape[:2])
    live = np.ones(d.shape[:2], dtype=bool)
    hor, zen, sun = (np.array(c, dtype=float) for c in (SKY_HOR, SKY_ZEN, SUN_C))
    c0, c1, prefl = (np.array(scene.plane[0], float), np.array(scene.plane[1], float), scene.plane[2])
    for bounce in range(max_bounce + 1):
        t, bid, ins = hits(o, d, False)
        miss = live & (bid == 0)
        skyc = hor + (zen - hor) * np.maximum(d[..., 1], 0)[..., None]
        skyc = np.where(((d * L).sum(-1) >= SUN_COS / ONE_D)[..., None], sun, skyc)
        acc += np.where(miss[..., None], wgt[..., None] * skyc, 0)
        hit = live & (bid != 0)
        tt = np.where(hit, t, 0)
        p = o + tt[..., None] * d
        n = np.zeros(d.shape)
        n[..., 1] = 1
        base = np.zeros(d.shape)
        refl = np.full(d.shape[:2], prefl / 256)
        spec = np.zeros(d.shape[:2])
        fw = np.maximum(1 - tt / 64, 0)
        chkr = (np.floor(p[..., 0]).astype(int) ^ np.floor(p[..., 2]).astype(int)) & 1
        avg, hd = (c0 + c1) / 2, (c1 - c0) / 2
        base[:] = avg + np.where(chkr[..., None] == 1, 1, -1) * hd * fw[..., None]
        fog = np.where(bid == 1, np.clip((tt - 64) / 64, 0, 1), 0)
        for k in range(scene.n):
            m = bid == 2 + k
            n[m] = (p[m] - cs[k]) / rs[k] * np.where(ins[m], -1.0, 1.0)[:, None]
            base[m] = scene.col[k]
            refl[m] = scene.refl[k] / 256
            spec[m] = scene.spec[k] / 256
        diff = np.maximum((n * L).sum(-1), 0)
        r = d - 2 * (d * n).sum(-1, keepdims=True) * n
        sp = np.maximum((r * L).sum(-1), 0) ** 32
        o2 = p + n / 64
        if shadows:
            _, sb, _ = hits(o2, np.broadcast_to(L, d.shape), True)
            occ = (sb != 0) | (diff <= 0)
        else:
            occ = diff <= 0
        lit = np.where(occ, 0, diff)
        inten = AMB / ONE_D + (1 - AMB / ONE_D) * lit
        loc = base * inten[..., None] + np.where(occ, 0, spec * sp * 255)[..., None]
        loc = loc + (hor - loc) * fog[..., None]
        more = hit & (refl > 0) & (bounce < max_bounce)
        keff = np.where(more, refl, 0)
        acc += np.where(hit[..., None], (wgt * (1 - keff))[..., None] * loc, 0)
        wgt = np.where(more, wgt * keff, wgt)
        o = np.where(more[..., None], o2, o)
        d = np.where(more[..., None], r, d)
        live = more
        if not live.any():
            break
    return np.clip(acc, 0, 255)


def psnr8(img4, ref8):
    """PSNR of the 4-bit dithered frame (box-filtered 4x4, as an eye sees it) vs the float frame."""
    a = img4.astype(float) * 17
    h, w = (a.shape[0] // 4) * 4, (a.shape[1] // 4) * 4
    box = lambda z: z[:h, :w].reshape(h // 4, 4, w // 4, 4, 3).mean((1, 3))   # noqa: E731
    mse = ((box(a) - box(ref8)) ** 2).mean()
    return 10 * math.log10(255 * 255 / max(mse, 1e-9))


if __name__ == "__main__":
    assert all(int(isqrt(np.int64(v))) == math.isqrt(v) for v in list(range(5000)) + [(1 << 34) - 1, 1 << 33])
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build")
    os.makedirs(out, exist_ok=True)
    sc, cam = default_scene(0), Camera()
    img, passes = render(sc, cam, stats=True)
    to_png(img, os.path.join(out, "model_default.png"), 2)
    ref = render_float(sc, cam)
    from PIL import Image
    Image.fromarray(ref.astype(np.uint8)).resize((640, 480), Image.NEAREST).save(os.path.join(out, "float_default.png"))
    print("passes/pixel %.2f  (max %d)  -> %d clocks/frame, %.1f fps at 100 MHz"
          % (passes.mean(), passes.max(), passes.sum(), 100e6 / passes.sum()))
    print("PSNR vs float (4x4 box) %.1f dB" % psnr8(img, ref))

"""The bit-exact model of the hardware video stabilizer (stab/rtl): the specification the RTL is
tested against, integer arithmetic only. Written from the algorithm (stab/README.md and guide 75),
not from the RTL.

A frame is 320x240: Y (240x320 uint8) and C (120x160x2: Cb, Cr per 2x2 luma pixels, 4:2:0).
For every frame the hardware does, in this order:

  1. DOWN     a half-size luma picture H (160x120), each pixel the rounded mean of 2x2
  2. MATCH    each feature of the last frame (a corner, with an 8x8 template from its H and a
              16x16 one from its Y) is searched for in this frame: SAD over +-R1 pixels in H
              (so +-2*R1 full pixels), then +-2 in Y around the best, then a parabola through
              the SADs on each side of the best gives 1/16-pixel precision
  3. DETECT   Harris corners in H: the strongest in each of 8x6 cells of 20x20 (if strong enough)
  4. GRAB     those corners' templates (for the next frame's MATCH)
  5. FIT      RANSAC over the matches: K random pairs, each gives a similarity (rotation, scale,
              shift); the one most matches agree with (within 2 pixels) wins, then a least-
              squares fit over its inliers gives the frame's motion
  6. SMOOTH   an alpha-beta filter per motion parameter (shift x, y, rotation, zoom) follows the
              camera's intended path; the correction is the gap between the smoothed and the
              real path, clamped to the crop margin
  7. WARP     (while the frame is on the screen) each output pixel samples the frame at the
              corrected position, bilinear, in 1/16 pixels; YCbCr -> RGB; 2x2 ordered dither

Coordinates in MATCH/FIT are full-size pixels in Q4 (16ths) relative to the picture centre
(160, 120). Rotation r and zoom z are Q16 (65536 = 1.0): the similarity is
    x' = (1+z) x - r y + tx,   y' = r x + (1+z) y + ty
"""
import numpy as np

W, H = 320, 240
HW, HH = 160, 120
CW, CH = 160, 120
CELL = 20
GX, GY = HW // CELL, HH // CELL            # 8 x 6 cells
NF = GX * GY                               # 48 features at most
HMIN_X, HMAX_X = 4, 155                    # where a corner may be (its templates fit)
HMIN_Y, HMAX_Y = 4, 115
R1 = 12                                    # MATCH search, half-size pixels each way
R2 = 2                                     # refine, full-size pixels each way
RTHR = 1 << 9                              # a corner's Harris response must pass this (2^14 found
                                           # no corners at all in the low-contrast 'lowcon' clip)
SAD2MAX = 16 * 16 * 32                     # a match whose best 16x16 SAD passes this is dropped
K = 64                                     # RANSAC hypotheses
DMIN = (24 * 16) ** 2                      # a pair's points at least 24 pixels apart (Q8)
THR2 = (2 * 16) ** 2                       # inlier: within 2 pixels (Q8)
MININL = 6                                 # fewer inliers than this: no motion found
ASAT = 1 << 19                             # the fitted a, b saturate at +-2^19
MCLAMP = 8192                              # |r|, |z| of a frame's motion at most 1/8
F = 8                                      # extra fraction bits in the smoothing filter
MARGIN = (24 * 16, 18 * 16, 3277, 3277)    # correction limits: tx, ty (Q4), r, z (Q16)
VMAX = 1 << 24
ZOOM_IN = 57344                            # crop zoom: the output shows 7/8 of the frame (1.14x)
SEED = 0x2545F491
ALPHA_SHIFTS = (4, 3, 5, 2)                # SW[9:8] -> alpha = 2^-a, beta = 2^-(2a+1)
DITHER = np.array([[0, 8], [12, 4]])


# ---- helpers ------------------------------------------------------------------------------------
def fdiv(a, b):
    """floor division of Python ints (b > 0): the RTL's dividers round toward -infinity"""
    return a // b


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def xorshift(x):
    """one step of the 32-bit xorshift generator (13, 17, 5)"""
    x ^= (x << 13) & 0xFFFFFFFF
    x ^= x >> 17
    x ^= (x << 5) & 0xFFFFFFFF
    return x


# ---- 1. DOWN --------------------------------------------------------------------------------------
def down(Y):
    y = Y.astype(np.int64)
    return ((y[0::2, 0::2] + y[0::2, 1::2] + y[1::2, 0::2] + y[1::2, 1::2] + 2) >> 2)


# ---- 3. DETECT ------------------------------------------------------------------------------------
def harris(Hh):
    """Harris response R for every half-size pixel (0 where it can't be computed): Sobel / 4,
    5x5 box sums of the gradient products / 16, R = det - trace^2 / 16"""
    p = Hh.astype(np.int64)
    gx = np.zeros_like(p)
    gy = np.zeros_like(p)
    gx[1:-1, 1:-1] = ((p[:-2, 2:] + 2 * p[1:-1, 2:] + p[2:, 2:]) - (p[:-2, :-2] + 2 * p[1:-1, :-2] + p[2:, :-2])) >> 2
    gy[1:-1, 1:-1] = ((p[2:, :-2] + 2 * p[2:, 1:-1] + p[2:, 2:]) - (p[:-2, :-2] + 2 * p[:-2, 1:-1] + p[:-2, 2:])) >> 2
    prods = [gx * gx, gy * gy, gx * gy]
    sums = []
    for q in prods:
        s = np.zeros_like(q)
        for dy in range(-2, 3):
            for dx in range(-2, 3):
                s[3:-3, 3:-3] += q[3 + dy:HH - 3 + dy, 3 + dx:HW - 3 + dx]
        sums.append(s >> 4)
    a, b, c = sums
    R = a * b - c * c - (((a + b) * (a + b)) >> 4)
    out = np.zeros_like(R)
    out[HMIN_Y:HMAX_Y + 1, HMIN_X:HMAX_X + 1] = R[HMIN_Y:HMAX_Y + 1, HMIN_X:HMAX_X + 1]
    return out, R


def detect(Hh):
    """the strongest corner of each 20x20 cell (raster order wins a tie), in cell order: a list
    of NF entries, (fx, fy) or None (no pixel of the cell passes RTHR)"""
    Rv, _ = harris(Hh)
    feats = []
    for cy in range(GY):
        for cx in range(GX):
            best, bp = RTHR, None
            for y in range(max(cy * CELL, HMIN_Y), min(cy * CELL + CELL - 1, HMAX_Y) + 1):
                row = Rv[y]
                for x in range(max(cx * CELL, HMIN_X), min(cx * CELL + CELL - 1, HMAX_X) + 1):
                    if row[x] > best:
                        best, bp = row[x], (x, y)
            feats.append(bp)
    return feats


def detect_fast(Hh):
    """detect(), vectorised (same answer)"""
    Rv, _ = harris(Hh)
    feats = []
    for cy in range(GY):
        for cx in range(GX):
            y0, y1 = max(cy * CELL, HMIN_Y), min(cy * CELL + CELL - 1, HMAX_Y)
            x0, x1 = max(cx * CELL, HMIN_X), min(cx * CELL + CELL - 1, HMAX_X)
            blk = Rv[y0:y1 + 1, x0:x1 + 1]
            k = int(np.argmax(blk))            # first maximum in raster order
            yy, xx = divmod(k, blk.shape[1])
            feats.append((x0 + xx, y0 + yy) if blk[yy, xx] > RTHR else None)
    return feats


# ---- 4. GRAB --------------------------------------------------------------------------------------
def grab(feats, Hh, Y):
    """templates: (fx, fy, T8 (8x8 from H at fx-4, fy-4), T16 (16x16 from Y at 2fx-8, 2fy-8))"""
    out = []
    for f in feats:
        if f is None:
            out.append(None)
            continue
        fx, fy = f
        out.append((fx, fy, Hh[fy - 4:fy + 4, fx - 4:fx + 4].astype(np.int64),
                    Y[2 * fy - 8:2 * fy + 8, 2 * fx - 8:2 * fx + 8].astype(np.int64)))
    return out


# ---- 2. MATCH -------------------------------------------------------------------------------------
def parabola(sm, s0, sp):
    """the best's offset in 1/16 pixels from the SADs one step before, at and after it"""
    num = sm - sp
    den = sm - 2 * s0 + sp
    if den <= 0:
        return 0
    q = (abs(num) * 16 + den) // (2 * den)
    q = min(q, 8)
    return q if num >= 0 else -q


def match_one(t, Hh, Y):
    """one template against this frame: (p, q, sad1, sad2) in Q4 centred coordinates, or None"""
    fx, fy, T8, T16 = t
    best, b1 = None, None
    for dy in range(-R1, R1 + 1):
        Y0 = fy - 4 + dy
        if Y0 < 0 or Y0 > HH - 8:
            continue
        for dx in range(-R1, R1 + 1):
            X0 = fx - 4 + dx
            if X0 < 0 or X0 > HW - 8:
                continue
            s = int(np.abs(Hh[Y0:Y0 + 8, X0:X0 + 8] - T8).sum())
            if best is None or s < best:
                best, b1 = s, (dx, dy)
    if b1 is None:
        return None
    cx, cy = 2 * (fx + b1[0]), 2 * (fy + b1[1])
    S = {}
    best2, b2 = None, None
    for ey in range(-R2, R2 + 1):
        Y0 = cy - 8 + ey
        for ex in range(-R2, R2 + 1):
            X0 = cx - 8 + ex
            if Y0 < 0 or Y0 > H - 16 or X0 < 0 or X0 > W - 16:
                continue
            s = int(np.abs(Y[Y0:Y0 + 16, X0:X0 + 16] - T16).sum())
            S[(ex, ey)] = s
            if best2 is None or s < best2:
                best2, b2 = s, (ex, ey)
    if best2 > SAD2MAX:
        return None
    ex, ey = b2
    sx = sy = 0
    if abs(ex) < R2 and (ex - 1, ey) in S and (ex + 1, ey) in S:
        sx = parabola(S[(ex - 1, ey)], best2, S[(ex + 1, ey)])
    if abs(ey) < R2 and (ex, ey - 1) in S and (ex, ey + 1) in S:
        sy = parabola(S[(ex, ey - 1)], best2, S[(ex, ey + 1)])
    px, py = (2 * fx - W // 2) * 16, (2 * fy - H // 2) * 16
    qx = px + (2 * b1[0] + ex) * 16 + sx
    qy = py + (2 * b1[1] + ey) * 16 + sy
    return (px, py, qx, qy, best, best2)


# ---- 5. FIT ---------------------------------------------------------------------------------------
def apply(a, b, tx, ty, x, y):
    return (((a * x - b * y) >> 16) + tx, ((b * x + a * y) >> 16) + ty)


def ransac(m, rng):
    """m: list of (px, py, qx, qy); rng: generator state. Returns (best (a, b, tx, ty) or None,
    its inlier count, rng). Always draws 2K numbers."""
    n = len(m)
    best, bcnt = None, 0
    for _ in range(K):
        rng = xorshift(rng)
        i = ((rng >> 16) * n) >> 16
        rng = xorshift(rng)
        j = ((rng >> 16) * n) >> 16
        if n < 2 or i == j:
            continue
        pix, piy, qix, qiy = m[i][:4]
        pjx, pjy, qjx, qjy = m[j][:4]
        dpx, dpy, dqx, dqy = pjx - pix, pjy - piy, qjx - qix, qjy - qiy
        d2 = dpx * dpx + dpy * dpy
        if d2 < DMIN:
            continue
        inv = (1 << 40) // d2
        a = ((dqx * dpx + dqy * dpy) * inv) >> 24
        b = ((dqy * dpx - dqx * dpy) * inv) >> 24
        tx = qix - ((a * pix - b * piy) >> 16)
        ty = qiy - ((b * pix + a * piy) >> 16)
        cnt = 0
        for (px, py, qx, qy) in (e[:4] for e in m):
            ex = qx - ((a * px - b * py) >> 16) - tx
            ey = qy - ((b * px + a * py) >> 16) - ty
            if ex * ex + ey * ey <= THR2:
                cnt += 1
        if cnt > bcnt:
            best, bcnt = (a, b, tx, ty), cnt
    return best, bcnt, rng


def lsq(m, hyp):
    """least-squares similarity over the hypothesis's inliers: (a, b, tx, ty, n) or None"""
    a0, b0, tx0, ty0 = hyp
    n = spx = spy = sqx = sqy = spp = sa = sb = 0
    for (px, py, qx, qy) in (e[:4] for e in m):
        ex = qx - ((a0 * px - b0 * py) >> 16) - tx0
        ey = qy - ((b0 * px + a0 * py) >> 16) - ty0
        if ex * ex + ey * ey <= THR2:
            n += 1
            spx += px; spy += py; sqx += qx; sqy += qy
            spp += px * px + py * py
            sa += px * qx + py * qy
            sb += px * qy - py * qx
    D = n * spp - (spx * spx + spy * spy)
    if n < MININL or D <= 0:
        return None
    Na = n * sa - (spx * sqx + spy * sqy)
    Nb = n * sb - (spx * sqy - spy * sqx)
    a = clamp(fdiv(Na << 16, D), -ASAT, ASAT - 1)
    b = clamp(fdiv(Nb << 16, D), -ASAT, ASAT - 1)
    tx = fdiv(sqx - ((a * spx - b * spy) >> 16), n)
    ty = fdiv(sqy - ((b * spx + a * spy) >> 16), n)
    return a, b, tx, ty, n


# ---- 6. SMOOTH ------------------------------------------------------------------------------------
def smooth_step(Dv, Vv, mv, ash):
    """one frame of the alpha-beta filter, written as offsets (D = smoothed - real path, V =
    velocity), all four channels. Returns (D, V, correction)."""
    bsh = 2 * ash + 1
    nD, nV, corr = [], [], []
    for c in range(4):
        lim = MARGIN[c] << F
        e = (mv[c] << F) - Dv[c] - Vv[c]
        d = clamp((e >> ash) - e, -lim, lim)
        v = clamp(Vv[c] + (e >> bsh), -VMAX, VMAX)
        nD.append(d)
        nV.append(v)
        corr.append((-d) >> F)
    return nD, nV, corr


# ---- 7. WARP --------------------------------------------------------------------------------------
def warp_coeffs(corr, zoom):
    """(A00, A10, tx16, ty16): the sampling map is sx = A00 u' - A10 v' + tx16 + 160<<16,
    sy = A10 u' + A00 v' + ty16 + 120<<16, with u' = u - 160, v' = v - 120"""
    tx, ty, r, z = corr
    zf = ZOOM_IN if zoom else 65536
    a00 = (zf * (65536 + z)) >> 16
    a10 = (zf * r) >> 16
    return a00, a10, tx << 12, ty << 12


def rgb8(y, cb, cr):
    """JFIF (full-range) YCbCr -> RGB, 8-bit integer coefficients (359, 88, 183, 454 / 256)"""
    y = np.asarray(y, np.int64)
    cb = np.asarray(cb, np.int64) - 128
    cr = np.asarray(cr, np.int64) - 128
    r = y + ((359 * cr + 128) >> 8)
    g = y + ((-88 * cb - 183 * cr + 128) >> 8)
    b = y + ((454 * cb + 128) >> 8)
    return [np.clip(c, 0, 255) for c in (r, g, b)]


def warp(Y, C, coeffs):
    """the 240x320x3 RGB8 picture of frame (Y, C) through the sampling map (0 outside)"""
    a00, a10, tx16, ty16 = coeffs
    v, u = np.mgrid[0:H, 0:W]
    u = u.astype(np.int64) - W // 2
    v = v.astype(np.int64) - H // 2
    sx = a00 * u - a10 * v + tx16 + ((W // 2) << 16)
    sy = a10 * u + a00 * v + ty16 + ((H // 2) << 16)
    ix, iy = sx >> 16, sy >> 16
    fx, fy = (sx >> 12) & 15, (sy >> 12) & 15
    ok = (ix >= 0) & (ix < W) & (iy >= 0) & (iy < H)
    x0 = np.clip(ix, 0, W - 1); y0 = np.clip(iy, 0, H - 1)
    x1 = np.minimum(x0 + 1, W - 1); y1 = np.minimum(y0 + 1, H - 1)
    Yi = Y.astype(np.int64)

    def bil(P, X0, X1, Y0, Y1, FX, FY):
        h0 = P[Y0, X0] * (16 - FX) + P[Y0, X1] * FX
        h1 = P[Y1, X0] * (16 - FX) + P[Y1, X1] * FX
        return (h0 * (16 - FY) + h1 * FY + 128) >> 8

    yv = bil(Yi, x0, x1, y0, y1, fx, fy)
    cx0 = np.clip(sx >> 17, 0, CW - 1); cy0 = np.clip(sy >> 17, 0, CH - 1)
    cx1 = np.minimum(cx0 + 1, CW - 1); cy1 = np.minimum(cy0 + 1, CH - 1)
    cfx, cfy = (sx >> 13) & 15, (sy >> 13) & 15
    Ci = C.astype(np.int64)
    cb = bil(Ci[..., 0], cx0, cx1, cy0, cy1, cfx, cfy)
    cr = bil(Ci[..., 1], cx0, cx1, cy0, cy1, cfx, cfy)
    rgb = rgb8(yv, cb, cr)
    return np.stack([np.where(ok, c, 0) for c in rgb], -1)


IDENT = (65536, 0, 0, 0)


def screen(stab_rgb, orig_rgb, layout):
    """the 480x640x3 4-bit colours on the VGA pins: layout 0 = stabilised 2x, 1 = original 2x,
    2/3 = side by side at 1x (original left, stabilised right) on rows 120..359"""
    vy, hx = np.mgrid[0:480, 0:640]
    out = np.zeros((480, 640, 3), np.int64)
    if layout in (0, 1):
        src = stab_rgb if layout == 0 else orig_rgb
        pix = src[vy // 2, hx // 2]
        inside = np.ones((480, 640), bool)
    else:
        row = np.clip(vy - 120, 0, H - 1)
        left = hx < 320
        col = np.where(left, hx, hx - 320)
        pix = np.where(left[..., None], orig_rgb[row, col], stab_rgb[row, col])
        inside = (vy >= 120) & (vy < 360)
    d = DITHER[vy & 1, hx & 1]
    for k in range(3):
        c = pix[..., k] + d
        out[..., k] = np.where(inside, np.where(c > 255, 15, c >> 4), 0)
    return out


# ---- the camera input (vs_cam.sv) -----------------------------------------------------------------
def cam_pixels(px):
    """an OV7670 RGB565 frame (240x320 uint16) -> (Y, C) as vs_cam makes them: 8-bit widening by
    repeating the top bits, JFIF weights /256, chroma from each 2x2 block's sums /1024"""
    px = np.asarray(px, np.int64)
    r5, g6, b5 = px >> 11, (px >> 5) & 63, px & 31
    r = (r5 << 3) | (r5 >> 2)
    g = (g6 << 2) | (g6 >> 4)
    b = (b5 << 3) | (b5 >> 2)
    Y = (77 * r + 150 * g + 29 * b + 128) >> 8
    blk = lambda c: c[0::2, 0::2] + c[0::2, 1::2] + c[1::2, 0::2] + c[1::2, 1::2]
    sr, sg, sb = blk(r), blk(g), blk(b)
    cb = np.clip(128 + ((-43 * sr - 85 * sg + 128 * sb + 512) >> 10), 0, 255)
    cr = np.clip(128 + ((128 * sr - 107 * sg - 21 * sb + 512) >> 10), 0, 255)
    return Y.astype(np.uint8), np.stack([cb, cr], -1).astype(np.uint8)


def rgb565(rgb):
    """an RGB8 picture as the camera's RGB565 words"""
    rgb = np.asarray(rgb, np.int64)
    return ((rgb[..., 0] >> 3) << 11) | ((rgb[..., 1] >> 2) << 5) | (rgb[..., 2] >> 3)


# ---- the whole frame step -----------------------------------------------------------------------------
class Stabilizer:
    """the hardware's state across frames. process() is one frame's DOWN .. SMOOTH."""

    def __init__(self):
        self.reset()

    def reset(self):
        """a new stream: no templates, filter at rest (the generator keeps going)"""
        self.tmpl = None
        self.D = [0, 0, 0, 0]
        self.V = [0, 0, 0, 0]
        if not hasattr(self, "rng"):
            self.rng = SEED

    def process(self, Y, C=None, ash=4, bypass=False, zoom=True):
        Hh = down(Y)
        matches = []
        if self.tmpl is not None:
            for t in self.tmpl:
                if t is None:
                    continue
                r = match_one(t, Hh, Y.astype(np.int64))
                if r is not None:
                    matches.append(r)
        feats = detect_fast(Hh)
        self.tmpl = grab(feats, Hh, Y)
        hyp, cnt, self.rng = ransac(matches, self.rng)
        fit = lsq(matches, hyp) if hyp is not None and cnt >= MININL else None
        if fit is None:
            mv = [0, 0, 0, 0]
            ok, ninl = False, 0
            a = b = tx = ty = None
        else:
            a, b, tx, ty, ninl = fit
            mv = [tx, ty, clamp(b, -MCLAMP, MCLAMP), clamp(a - 65536, -MCLAMP, MCLAMP)]
            ok = True
        self.D, self.V, corr = smooth_step(self.D, self.V, mv, ash)
        if bypass:
            corr = [0, 0, 0, 0]
        return dict(feats=feats, matches=matches, hyp=hyp, hyp_cnt=cnt, fit=fit, ok=ok,
                    ninl=ninl, motion=mv, corr=corr, coeffs=warp_coeffs(corr, zoom),
                    D=list(self.D), V=list(self.V))

"""Bit-exact model of the stereo depth engine (stereo/rtl/). It is the specification: the RTL does
exactly this, integer for integer, and stereo/dv compares the two.

A frame is a rectified pair of 8-bit grey pictures, left and right, W x H (the board: 320 x 240).
For every left pixel the engine finds the disparity d (0..D-1, D = 64): how many pixels to the
left the same point sits in the right picture. Depth = focal length x baseline / d.

  census    each pixel becomes a 62-bit word: for each of the other pixels of the 9 x 7 window
            around it (row by row, top left first, the centre left out), bit = neighbour < centre.
            Outside the picture the nearest edge pixel stands in (coordinates clamped).
  cost      C(x, y, d) = number of differing bits between left census (x, y) and right census
            (x - d, y): 0..62. Where x - d < 0 there is no right pixel: C = CB = 62.
  paths     semi-global matching along 4 directions that a raster scan can follow (from the left,
            top left, top and top right):
              L(p, d) = C(p, d) + min(L(q, d), L(q, d-1) + P1, L(q, d+1) + P1, Lmin(q) + P2) - Lmin(q)
            q = p - r is the previous pixel on the path, Lmin(q) the smallest L(q, .). Where q is
            outside the picture, L(p, d) = C(p, d). L stays in 0..CMAX + P2 (8 bits).
  sum       S(p, d) = sum of the 4 paths' L (10 bits)
  winner    dL = the smallest d with the smallest S (the left picture's disparity)
  check     the right picture's disparity from the same sums: for right pixel xr,
            dR(xr) = the smallest d with the smallest S(xr + d, d) (over xr + d < W). The left
            pixel is valid if x - dL >= 0 and |dL - dR(x - dL)| <= 1 (left-right consistency):
            occluded pixels and bad matches fail it.
  sub-pixel a parabola through S(dL - 1), S(dL), S(dL + 1), rounded to a quarter pixel with
            comparisons only (no divider): q = 0, +-1, +-2 quarters (none at d = 0 or D - 1).
  median    a 3 x 3 median over keys (0 = invalid, else disp4 + 1), edge pixels repeated: a valid
            pixel takes the median's disparity when the median is a valid key, else keeps its own;
            validity is unchanged. Removes single-pixel spikes (switchable).
  output    disp4 = 4 dL + q (0..252) and valid, per pixel.

Settings (latched per frame from the board's switches): P1/P2 preset, left-right check off
(valid = only x - dL >= 0), median off.
"""
import numpy as np

W, H = 320, 240
D = 64
CW, CH = 9, 7                  # census window
NB = CW * CH - 1               # 62 bits
CMAX = NB
CB = CMAX                      # cost where the right pixel would be off the picture
PRESETS = ((4, 32), (8, 48), (16, 120), (2, 24))  # (P1, P2) by SW[12:11]; evaluate.py --tune
P1, P2 = PRESETS[0]
LBITS = 8
PATHS = ((1, 0), (1, 1), (0, 1), (-1, 1))    # (dx, dy): from the left, top left, top, top right
INVALID = 255


def census(img, cw=CW, ch=CH):
    """img (h, w) uint8 -> (h, w) uint64 census words, bit order as the docstring (MSB first:
    the window's first pixel is the top bit)"""
    img = np.asarray(img, np.int32)
    h, w = img.shape
    rx, ry = cw // 2, ch // 2
    pad = np.pad(img, ((ry, ry), (rx, rx)), mode="edge")
    out = np.zeros((h, w), np.uint64)
    for j in range(ch):
        for i in range(cw):
            if i == rx and j == ry:
                continue
            nb = pad[j:j + h, i:i + w]
            out = (out << np.uint64(1)) | (nb < img).astype(np.uint64)
    return out


def costs(left, right, dmax=D, cw=CW, ch=CH):
    """(h, w, D) matching costs C"""
    cl, cr = census(left, cw, ch), census(right, cw, ch)
    h, w = cl.shape
    nb = cw * ch - 1
    c = np.full((h, w, dmax), nb, np.int32)
    for d in range(dmax):
        if d < w:
            c[:, d:, d] = np.bitwise_count(cl[:, d:] ^ cr[:, :w - d])
    return c


def _step(prev, c, p1, p2):
    """one path step: prev (..., D) L of the previous pixels, c (..., D) costs -> new L"""
    m = prev.min(-1, keepdims=True)
    big = np.iinfo(np.int32).max // 4
    lo = np.concatenate([np.full(prev.shape[:-1] + (1,), big, np.int32), prev[..., :-1]], -1)
    hi = np.concatenate([prev[..., 1:], np.full(prev.shape[:-1] + (1,), big, np.int32)], -1)
    best = np.minimum(np.minimum(prev, m + p2), np.minimum(lo, hi) + p1)
    return c + best - m


def paths(c, p1=P1, p2=P2):
    """the 4 paths' L, each (h, w, D) int32"""
    h, w, dm = c.shape
    out = []
    for dx, dy in PATHS:
        L = np.empty_like(c)
        if dy == 0:                          # from the left
            L[:, 0] = c[:, 0]
            for x in range(1, w):
                L[:, x] = _step(L[:, x - 1], c[:, x], p1, p2)
        else:
            L[0] = c[0]
            for y in range(1, h):
                prev = L[y - 1]
                if dx == 0:
                    L[y] = _step(prev, c[y], p1, p2)
                elif dx == 1:                # q = (x - 1, y - 1)
                    L[y, 0] = c[y, 0]
                    L[y, 1:] = _step(prev[:-1], c[y, 1:], p1, p2)
                else:                        # q = (x + 1, y - 1)
                    L[y, w - 1] = c[y, w - 1]
                    L[y, :-1] = _step(prev[1:], c[y, :-1], p1, p2)
        out.append(L)
    return out


def subpix(s, d):
    """quarter-pixel offset from the sums s (..., D) at the winners d (...): -2..2"""
    dm = s.shape[-1]
    dc = np.clip(d, 1, dm - 2)
    a = np.take_along_axis(s, (dc - 1)[..., None], -1)[..., 0]
    b = np.take_along_axis(s, dc[..., None], -1)[..., 0]
    e = np.take_along_axis(s, (dc + 1)[..., None], -1)[..., 0]
    num = a - e                              # offset = num / den, |offset| <= 1/2
    den = 2 * (a + e - 2 * b)
    an = np.abs(num)
    k = (8 * an >= den).astype(np.int32) + (8 * an >= 3 * den).astype(np.int32)
    k = np.where(den == 0, 0, k)             # flat: no offset
    q = np.where(num > 0, k, -k)
    return np.where((d == 0) | (d == dm - 1), 0, q)


def median3(disp4, valid):
    """the 3 x 3 median stage"""
    h, w = disp4.shape
    key = np.where(valid, disp4 + 1, 0).astype(np.int32)
    pad = np.pad(key, 1, mode="edge")
    stack = np.stack([pad[j:j + h, i:i + w] for j in range(3) for i in range(3)], -1)
    m = np.sort(stack, -1)[..., 4]
    return np.where(valid & (m > 0), m - 1, disp4), valid


def match(left, right, p1=P1, p2=P2, dmax=D, cw=CW, ch=CH, lr=1, med=True, lr_on=True, detail=False):
    """the engine: -> disp4 (h, w) int (0..4(D-1)), valid (h, w) bool
    (detail: also a dict of the steps' results, before the median)"""
    c = costs(left, right, dmax, cw, ch)
    Ls = paths(c, p1, p2)
    s = Ls[0] + Ls[1] + Ls[2] + Ls[3]
    h, w, dm = s.shape
    dl = s.argmin(-1)
    # right picture's disparity: T[y, xr, d] = S[y, xr + d, d]
    big = np.iinfo(np.int32).max
    t = np.full_like(s, big)
    for d in range(dm):
        if d < w:
            t[:, :w - d, d] = s[:, d:, d]
    dr = t.argmin(-1)
    xs = np.arange(w)[None, :] - dl
    ok = xs >= 0
    drl = np.take_along_axis(dr, np.clip(xs, 0, w - 1), 1)
    valid = ok & (np.abs(dl - drl) <= lr) if lr_on else ok
    q = subpix(s, dl)
    disp4 = 4 * dl + q
    raw = (disp4.copy(), valid.copy())
    if med:
        disp4, valid = median3(disp4, valid)
    if detail:
        return disp4, valid, dict(c=c, L=Ls, s=s, dl=dl, dr=dr, q=q, raw=raw)
    return disp4, valid


def frame(left, right, preset=0, med=True, lr_on=True):
    """one board frame with the switches' settings"""
    p1, p2 = PRESETS[preset]
    return match(left, right, p1, p2, med=med, lr_on=lr_on)


def check_widths(p1=P1, p2=P2):  # noqa: E302
    """the RTL's widths hold: L in LBITS, S in 10 bits"""
    assert CMAX + p2 < (1 << LBITS), "P2 too big for 8-bit path costs"
    assert 4 * (CMAX + p2) < 1024
    assert 0 < p1 <= p2


# ---- the screen ---------------------------------------------------------------------------------
def turbo_lut():
    """256-entry colour map (Google's Turbo polynomial), 4 bits a colour: near = red, far = blue"""
    x = np.arange(256) / 255.0
    r = 0.13572138 + x * (4.61539260 + x * (-42.66032258 + x * (132.13108234 + x * (-152.94239396 + x * 59.28637943))))
    g = 0.09140261 + x * (2.19418839 + x * (4.84296658 + x * (-14.18503333 + x * (4.27729857 + x * 2.82956604))))
    b = 0.10667330 + x * (12.64194608 + x * (-60.58204836 + x * (110.36276771 + x * (-89.90310912 + x * 27.34824973))))
    rgb = np.clip(np.stack([r, g, b], -1), 0, 1)
    return np.round(rgb * 15).astype(np.int64)


def screen(disp4, valid, grey, view=0, scale=False, on=True):
    """the 480 x 640 x 3 4-bit colours on the VGA pins (sd_disp).
       view 0: depth doubled (invalid black)   1: grey doubled
            2: side by side at 1x on rows 120..359: grey left, depth right
            3: depth over grey, half each (invalid: dim grey)
       scale: colour index 2 x disp4 (clamped to 255) instead of disp4
       on: a depth frame is on the screen (else the depth is black)"""
    lut = turbo_lut()
    ix = np.minimum(disp4 * (2 if scale else 1), 255)
    col = lut[ix]                                       # (H, W, 3)
    ok = (valid & on)[..., None]
    g4 = (grey.astype(np.int64) >> 4)[..., None].repeat(3, -1)
    vy, hx = np.mgrid[0:480, 0:640]
    out = np.zeros((480, 640, 3), np.int64)
    if view == 2:
        inside = (vy >= 120) & (vy < 360)
        r = np.clip(vy - 120, 0, H - 1)
        left = hx < 320
        c = np.where(left, hx, hx - 320)
        g = g4[r, c]
        dcol = np.where(ok[r, c], col[r, c], 0)
        out = np.where(left[..., None], g, dcol)
        out = np.where(inside[..., None], out, 0)
        return out
    r, c = vy // 2, hx // 2
    g, dc, k = g4[r, c], col[r, c], ok[r, c]
    if view == 0:
        return np.where(k, dc, 0)
    if view == 1:
        return g
    return np.where(k, (dc + g) >> 1, g >> 1)

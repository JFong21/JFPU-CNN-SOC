"""Bit-exact model of the 3D graphics unit (gfx/rtl, docs/learn/39-3d-graphics.md).

The RTL draws triangles into 32x32 tiles in block RAM and writes each finished tile to a
320x240 RGB565 framebuffer in DDR2; the scanout reads it back, doubles every pixel to 640x480
and dithers RGB565 down to the board's 4-bit-per-colour VGA DAC. This module does the same
arithmetic on whole numbers, so every pixel the RTL writes and every pixel on the VGA pins can
be compared with it exactly.

Triangle words (what the CPU pushes, 9 per triangle, 3 per vertex):
  word 0  {Y[15:0], X[15:0]}   screen position, signed, 1/16 pixel (12.4 fixed point); the centre
                               of pixel (px, py) is at X = 16*px + 8, Y = 16*py + 8
  word 1  {16'b0, Z[15:0]}     depth, 0 = near, 0xFFFF = far (never drawn: the buffer clears to it)
  word 2  {8'b0, R, G, B}      colour, 8 bits each

Setup (once per triangle, gfx_setup.sv):
  guard band  every X and Y within [-16384, 16383] (+-1024 pixels), or the triangle is dropped
  area        (X1-X0)(Y2-Y0) - (X2-X0)(Y1-Y0); 0 drops it; < 0 is a back face: dropped when
              CONFIG.CULL is set, otherwise v1 and v2 swap so the area is positive
  bbox        pixels whose centres can be inside, clipped to the screen; none drops it
  edges       E_k(P) for the edge opposite vertex k, positive inside, with the top-left rule
              (a pixel centre exactly on an edge belongs to the triangle only if the edge is a
              top or a left edge), so triangles sharing an edge never both draw a pixel and never
              leave a gap
  attributes  Z, R, G, B as planes a(P) = a0 + gX (X - X0) + gY (Y - Y0): the gradients are
              divided once per triangle (F = 20 fraction bits, truncated) and the value at
              screen pixel (0, 0) is extrapolated, all modulo 2^40 (see below)
Raster (per pixel, gfx_raster.sv): E_k and the four planes step by additions only; inside if
every E_k >= 0; a = clamp(V >> F); written if z < the depth already there (strictly).

Why modulo 2^40 is exact: every plane value is P + SX*px + SY*py, a ring expression, so the
RTL's wrapped 40-bit sums equal the true sums modulo 2^40. At a pixel inside the triangle the
true value is the interpolated attribute (at most 16 bits plus F fraction bits plus a little
truncation error), well inside +-2^39, so the low 40 bits give it back exactly. Pixels outside
the triangle may wrap freely: they are never drawn.
"""
import numpy as np

W, H = 320, 240            # framebuffer pixels
TILE = 32                  # tile edge, pixels
TILES_X, TILES_Y = W // TILE, (H + TILE - 1) // TILE
F = 20                     # plane fraction bits
VW = 40                    # plane width, bits (modular)
GUARD = 16384              # |X|, |Y| < GUARD (1/16 pixel) or the triangle is dropped
PITCH = W * 2              # framebuffer bytes per row
WORDS_PER_TRI = 9
ZFAR = 0xFFFF

MASK = (1 << VW) - 1
HALF = 1 << (VW - 1)

# setup's verdicts
OK, DROP_GUARD, DROP_AREA, DROP_BACK, DROP_BBOX = range(5)


def wrap(v):
    """v as a signed VW-bit number (Python int)."""
    return ((v + HALF) & MASK) - HALF


def s16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def tdiv(n, d):
    """n / d truncated toward zero (d > 0), as the RTL's divider does it."""
    q = abs(n) // d
    return -q if n < 0 else q


def pack_vertex(x, y, z, rgb):
    """The three words of one vertex; x, y in 1/16 pixel, z 16 bits, rgb = (r, g, b)."""
    r, g, b = rgb
    return [((y & 0xFFFF) << 16) | (x & 0xFFFF), z & 0xFFFF, (r << 16) | (g << 8) | b]


def unpack(words):
    """9 words -> list of 3 vertices (X, Y, Z, (R, G, B))."""
    vs = []
    for i in range(3):
        w0, w1, w2 = words[3 * i:3 * i + 3]
        vs.append((s16(w0), s16(w0 >> 16), w1 & 0xFFFF,
                   ((w2 >> 16) & 0xFF, (w2 >> 8) & 0xFF, w2 & 0xFF)))
    return vs


class Tri:
    """One setup record: what gfx_setup.sv writes into the triangle RAM."""
    __slots__ = ("bx0", "bx1", "by0", "by1", "e0", "ex", "ey", "p", "gx", "gy")

    def __repr__(self):
        return "Tri(bbox x %d..%d y %d..%d)" % (self.bx0, self.bx1, self.by0, self.by1)


def setup(words, cull=True):
    """(verdict, Tri or None) for one triangle's 9 words."""
    vs = unpack(words)
    for x, y, _, _ in vs:
        if not (-GUARD <= x < GUARD and -GUARD <= y < GUARD):
            return DROP_GUARD, None
    (x0, y0, _, _), (x1, y1, _, _), (x2, y2, _, _) = vs
    area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
    if area == 0:
        return DROP_AREA, None
    if area < 0:
        if cull:
            return DROP_BACK, None
        vs = [vs[0], vs[2], vs[1]]
        area = -area
    (x0, y0, z0, c0), (x1, y1, z1, c1), (x2, y2, z2, c2) = vs
    xs, ys = (x0, x1, x2), (y0, y1, y2)
    t = Tri()
    t.bx0 = max(0, (min(xs) + 7) >> 4)
    t.bx1 = min(W - 1, (max(xs) - 8) >> 4)
    t.by0 = max(0, (min(ys) + 7) >> 4)
    t.by1 = min(H - 1, (max(ys) - 8) >> 4)
    if t.bx0 > t.bx1 or t.by0 > t.by1:
        return DROP_BBOX, None
    # edge k runs from vertex k+1 to vertex k+2: E(P) = ey (Py - Ya) + ex (Px - Xa)
    t.e0, t.ex, t.ey = [], [], []
    for a, b in ((1, 2), (2, 0), (0, 1)):
        xa, ya, xb, yb = vs[a][0], vs[a][1], vs[b][0], vs[b][1]
        ex, ey = ya - yb, xb - xa
        top_left = ex > 0 or (ex == 0 and ey > 0)
        e = ey * (8 - ya) + ex * (8 - xa) - (0 if top_left else 1)
        assert -(1 << 31) <= e < (1 << 31)
        t.e0.append(e)
        t.ex.append(ex)
        t.ey.append(ey)
    dx1, dy1, dx2, dy2 = x1 - x0, y1 - y0, x2 - x0, y2 - y0
    t.p, t.gx, t.gy = [], [], []
    for a0, a1, a2 in ((z0, z1, z2), (c0[0], c1[0], c2[0]), (c0[1], c1[1], c2[1]),
                       (c0[2], c1[2], c2[2])):
        d1, d2 = a1 - a0, a2 - a0
        gx = tdiv((d1 * dy2 - d2 * dy1) << F, area)
        gy = tdiv((d2 * dx1 - d1 * dx2) << F, area)
        p = (a0 << F) + (1 << (F - 1)) + gx * (8 - x0) + gy * (8 - y0)
        t.p.append(wrap(p))
        t.gx.append(wrap(gx))
        t.gy.append(wrap(gy))
    return OK, t


AMAX = (ZFAR, 255, 255, 255)


def _plane(t, j, px, py):
    """Attribute j at pixel arrays px, py: clamp(wrap(P + 16 gX px + 16 gY py) >> F)."""
    v = np.int64(t.p[j]) + np.int64(t.gx[j] << 4) * px + np.int64(t.gy[j] << 4) * py
    v = ((v + HALF) & MASK) - HALF
    return np.clip(v >> F, 0, AMAX[j])


def raster_tri(t, fb, zb, stats=None):
    """Draw one setup record into fb (uint16 RGB565, HxW) and zb (uint16 depth)."""
    py, px = np.mgrid[t.by0:t.by1 + 1, t.bx0:t.bx1 + 1].astype(np.int64)
    inside = np.ones(px.shape, bool)
    for k in range(3):
        e = t.e0[k] + (t.ex[k] << 4) * px + (t.ey[k] << 4) * py
        inside &= e >= 0
    if not inside.any():
        return
    z = _plane(t, 0, px, py)
    r, g, b = (_plane(t, j, px, py) for j in (1, 2, 3))
    c = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
    win_z = zb[t.by0:t.by1 + 1, t.bx0:t.bx1 + 1]
    win_c = fb[t.by0:t.by1 + 1, t.bx0:t.bx1 + 1]
    wr = inside & (z < win_z)
    win_z[wr] = z[wr]
    win_c[wr] = c[wr]
    if stats is not None:
        stats["pix_in"] += int(inside.sum())
        stats["pix_wr"] += int(wr.sum())


def render(tris, bg=0x0000, stats=None):
    """Every record in list order -> (fb, zb). The RTL goes tile by tile, but within a tile it
    keeps list order, and tiles don't overlap, so the result is the same."""
    fb = np.full((H, W), bg, np.uint16)
    zb = np.full((H, W), ZFAR, np.uint16)
    for t in tris:
        raster_tri(t, fb, zb, stats)
    return fb, zb


def setup_all(words, cull=True, max_tris=512, counts=None):
    """A flat word list -> the records the triangle RAM ends up holding."""
    tris = []
    for i in range(0, len(words) - WORDS_PER_TRI + 1, WORDS_PER_TRI):
        v, t = setup(words[i:i + WORDS_PER_TRI], cull)
        if counts is not None:
            counts[v] = counts.get(v, 0) + 1
        if t is not None and len(tris) < max_tris:
            tris.append(t)
    return tris


# ---- scanout -------------------------------------------------------------------------------
BAYER = np.array([[0, 2], [3, 1]], np.int32)      # [vc & 1][hc & 1]


def scanout(fb):
    """The VGA frame for framebuffer fb: 480x640x3 array of 4-bit R, G, B (gfx_scan.sv).
    Each framebuffer pixel covers 2x2 VGA pixels; RGB565 -> RGB444 with a 2x2 ordered dither
    on the VGA coordinates, so the 2x2 block averages to the 5- and 6-bit values."""
    big = np.repeat(np.repeat(fb.astype(np.int32), 2, 0), 2, 1)
    d = np.tile(BAYER, (H, W))
    r5, g6, b5 = (big >> 11) & 31, (big >> 5) & 63, big & 31
    out = np.empty((2 * H, 2 * W, 3), np.uint8)
    out[..., 0] = np.minimum(15, (r5 + (d >> 1)) >> 1)
    out[..., 1] = np.minimum(15, (g6 + d) >> 2)
    out[..., 2] = np.minimum(15, (b5 + (d >> 1)) >> 1)
    return out


def ddr_words(fb):
    """The framebuffer as 128-bit DDR2 words (Python ints), row after row: pixel x of a word at
    bits [16x+15:16x] (byte address base + 640 y + 2 x, little-endian)."""
    flat = fb.reshape(-1).astype(np.uint64)
    out = []
    for i in range(0, flat.size, 8):
        w = 0
        for k in range(8):
            w |= int(flat[i + k]) << (16 * k)
        out.append(w)
    return out


def rgb444_to_png(frame, path):
    from PIL import Image
    Image.fromarray((frame * 17).astype(np.uint8), "RGB").save(path)


def rgb565_to_rgb888(fb):
    out = np.empty(fb.shape + (3,), np.uint8)
    out[..., 0] = ((fb >> 11) & 31) * 255 // 31
    out[..., 1] = ((fb >> 5) & 63) * 255 // 63
    out[..., 2] = (fb & 31) * 255 // 31
    return out

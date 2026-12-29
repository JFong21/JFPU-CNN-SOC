"""The display's arithmetic (rtl/mp_disp.sv): which picture pixel each 640x480 VGA pixel shows,
BT.601 studio-range YUV -> RGB with 8-bit integer coefficients, and the 2x2 ordered dither to the
board's 4 bits a colour. Written from the BT.601 equations, not from the RTL:

    R = 1.164 (Y-16) + 1.596 (V-128)                 298/256 = 1.164   409/256 = 1.598
    G = 1.164 (Y-16) - 0.392 (U-128) - 0.813 (V-128)  100/256 = 0.391   208/256 = 0.8125
    B = 1.164 (Y-16) + 2.017 (U-128)                 516/256 = 2.016

rounded (+128 >> 8), clipped to 0..255, then the dither offset for the pixel's place in its 2x2
block (0, 8 / 12, 4: a quarter, a half, three quarters of a 4-bit step) is added and the top 4
bits kept (15 if it passes 255).
"""
import numpy as np

DITHER = np.array([[0, 8], [12, 4]])


def rgb8(y, u, v):
    """BT.601 YUV -> RGB, 8 bits, exactly as the display computes it (int arrays in, out)"""
    y = y.astype(np.int64) - 16
    u = u.astype(np.int64) - 128
    v = v.astype(np.int64) - 128
    r = (298 * y + 409 * v + 128) >> 8
    g = (298 * y - 100 * u - 208 * v + 128) >> 8
    b = (298 * y + 516 * u + 128) >> 8
    return [np.clip(c, 0, 255) for c in (r, g, b)]


def screen(planes, w, h):
    """The 480x640x3 array of 4-bit colours the VGA pins show for a picture: planes = (Y, Cb, Cr)
    of the picture (at least h x w, h/2 x w/2), w x h at most 320x240, each pixel doubled, the
    picture centred, black around it. None = nothing decoded yet (all black)."""
    out = np.zeros((480, 640, 3), np.int64)
    if planes is None:
        return out
    Y, U, V = (np.asarray(p, np.int64) for p in planes)
    offx, offy = (320 - w) // 2, (240 - h) // 2
    vy, hx = np.mgrid[0:480, 0:640]
    row, col = vy // 2 - offy, hx // 2 - offx
    inside = (row >= 0) & (row < h) & (col >= 0) & (col < w)
    rr, cc = np.clip(row, 0, h - 1), np.clip(col, 0, w - 1)
    rgb = rgb8(Y[rr, cc], U[rr // 2, cc // 2], V[rr // 2, cc // 2])
    d = DITHER[vy & 1, hx & 1]
    for k in range(3):
        c = rgb[k] + d
        out[..., k] = np.where(inside, np.where(c > 255, 15, c >> 4), 0)
    return out

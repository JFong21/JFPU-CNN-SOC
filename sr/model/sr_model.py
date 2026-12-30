"""Bit-exact model of the neural-network video upscaler (sr/rtl/). It is the specification: the RTL
does exactly this, integer for integer, and sr/dv compares the two.

A frame comes in as 160 x 120 YCbCr 4:2:0 (luma 160 x 120, chroma 80 x 60 (Cb, Cr) pairs).
  network   4 layers of 3x3 convolutions on the luma, zero padding at the edges:
              1 -> 16 (ReLU), 16 -> 16 (ReLU), 16 -> 16 (ReLU), 16 -> 4
            int8 weights, uint8 activations; each layer's 32-bit sums are scaled back to 8 bits
            by (acc * M[c] + 2^(SH-1)) >> SH per output channel c, clamped to 0..255 (the ReLU).
            The last layer's 4 outputs are clamped to -256..255 instead: the residuals of the 2x2
            HR pixels that the LR pixel becomes (channel 2 dy + dx), in pixel units.
  bicubic   x2, MATLAB's imresize kernel (a = -0.5) as exact integers: taps (-3, 29, 111, -9)/128
            and (-9, 111, 29, -3)/128, mirrored edges; vertical then horizontal, one rounding.
  edges     the residual of the outer EDGE = 2 LR pixels on every side (4 HR pixels) is 0: there
            the network sees mostly zero padding and was never trained (train.py leaves patch
            edges out of the loss), and it was worse than bicubic (up to 6 dB on Set5's outer
            ring), so the picture is plain bicubic there.
  output    network = clamp(bicubic + residual, 0, 255): the network only learns what bicubic
            misses. The display makes bicubic on the fly from the LR frame (it shows it beside
            the network's picture), so the engine stores only the residual.
  chroma    x4 bilinear from 80 x 60 (both pictures use it)
  screen    640 x 480: JFIF colour, 2x2 ordered dither to 4 bits a colour; layouts in screen().
"""
import os

import numpy as np

W, H = 160, 120                 # LR frame
CW, CH = W // 2, H // 2         # its chroma
HW, HH = 2 * W, 2 * H           # HR frame
NPAIR = H // 2                  # line pairs a frame (protocol)
PAIR_BYTES = 2 * W + CW * 2     # 480
LAYERS = 4
C = 16
CHANS = [1, C, C, C, 4]
K = [1, 4, 4, 4]                # products per output channel per clock in each layer (RTL)
ACC_BITS = 26
EDGE = 2                        # LR pixels a side where the residual is 0 (bicubic only)
M_BITS = 16

HERE = os.path.dirname(os.path.abspath(__file__))
PARAMS = os.path.join(os.path.dirname(HERE), "mem", "sr_params.npz")

# bicubic taps for HR column u = 2k + phase, over LR columns k-2 .. k+2
TAPS = {
    "bicubic": (np.array([-3, 29, 111, -9, 0]), np.array([0, -9, 111, 29, -3])),
    "nearest": (np.array([0, 0, 128, 0, 0]), np.array([0, 0, 128, 0, 0])),
}


def load_params(path=PARAMS):
    z = np.load(path)
    return [dict(w=z["w%d" % l].astype(np.int64), b=z["b%d" % l].astype(np.int64),
                 m=z["m%d" % l].astype(np.int64), sh=int(z["sh%d" % l])) for l in range(LAYERS)]


def mirror(i, n):
    """MATLAB imresize's edge rule: -1 -> 0, -2 -> 1, n -> n-1, n+1 -> n-2"""
    i = np.asarray(i)
    i = np.where(i < 0, -1 - i, i)
    return np.where(i >= n, 2 * n - 1 - i, i)


def bicubic_sum(lr, kind="bicubic"):
    """the x2 bicubic as an exact integer, times 2^14 (before rounding)"""
    y = lr.astype(np.int64)
    h, w = y.shape
    t0, t1 = TAPS[kind]

    def one_axis(a, n_out, axis):
        n = a.shape[axis]
        out = []
        for u in range(n_out):
            k, ph = u >> 1, u & 1
            t = t1 if ph else t0
            idx = mirror(np.arange(k - 2, k + 3), n)
            out.append(np.tensordot(t, np.take(a, idx, axis=axis), axes=([0], [axis])))
        return np.stack(out, axis=axis)

    v = one_axis(y, 2 * h, 0)          # vertical first (the RTL's line pass)
    return one_axis(v, 2 * w, 1)


def bicubic(lr, kind="bicubic"):
    return np.clip((bicubic_sum(lr, kind) + 8192) >> 14, 0, 255)


def conv3x3(x, w, b):
    """x (cin, h, w) int, w (cout, cin, 3, 3) int, b (cout) -> acc (cout, h, w), zero padding.
    float64 matrix products are exact here (every partial sum is far below 2^53)."""
    cin, h, wd = x.shape
    xp = np.zeros((cin, h + 2, wd + 2), np.float64)
    xp[:, 1:-1, 1:-1] = x
    cols = np.stack([xp[:, dy:dy + h, dx:dx + wd] for dy in range(3) for dx in range(3)], 1)  # cin,9,h,w
    cols = cols.reshape(cin * 9, h * wd)
    wm = w.reshape(w.shape[0], cin * 9).astype(np.float64)
    acc = wm @ cols + b[:, None].astype(np.float64)
    return acc.reshape(w.shape[0], h, wd).astype(np.int64)


def requant(acc, m, sh, lo, hi):
    return np.clip((acc * m[:, None, None] + (1 << (sh - 1))) >> sh, lo, hi)


def residual(lr, params, trace=None):
    """the network: uint8 LR luma (h, w) -> residual (2h, 2w), int in -256..255"""
    x = lr.astype(np.int64)[None]
    for l, p in enumerate(params):
        acc = conv3x3(x, p["w"], p["b"])
        last = l == len(params) - 1
        assert np.abs(acc).max() < (1 << (ACC_BITS - 1)), "accumulator overflow in layer %d" % l
        x = requant(acc, p["m"], p["sh"], -256 if last else 0, 255 if last else 255)
        if trace is not None:
            trace.append(x.copy())
    h, w = lr.shape
    r = np.zeros((2 * h, 2 * w), np.int64)
    for c in range(4):
        r[c >> 1::2, c & 1::2] = x[c]
    e = 2 * EDGE
    r[:e] = 0
    r[-e:] = 0
    r[:, :e] = 0
    r[:, -e:] = 0
    return r


def upscale(lr, params, kind="bicubic"):
    """the network's HR luma: clamp(bicubic + residual)"""
    return np.clip(bicubic(lr, kind) + residual(lr, params), 0, 255)


# ---- the screen -------------------------------------------------------------------------------
DITHER = np.array([[0, 8], [12, 4]])


def rgb8(y, cb, cr):
    """JFIF (full-range) YCbCr -> RGB, 8-bit integer coefficients (359, 88, 183, 454 / 256)"""
    y = np.asarray(y, np.int64)
    cb = np.asarray(cb, np.int64) - 128
    cr = np.asarray(cr, np.int64) - 128
    r = y + ((359 * cr + 128) >> 8)
    g = y + ((-88 * cb - 183 * cr + 128) >> 8)
    b = y + ((454 * cb + 128) >> 8)
    return [np.clip(c, 0, 255) for c in (r, g, b)]


def chroma_up(cc):
    """x4 bilinear of one chroma plane (60 x 80 -> 240 x 320): sample point (2u - 3) / 8"""
    c = cc.astype(np.int64)
    h, w = c.shape

    def axis(n_out, n):
        t = 2 * np.arange(n_out) - 3
        i0 = t >> 3
        f = t & 7
        return np.clip(i0, 0, n - 1), np.clip(i0 + 1, 0, n - 1), f

    y0, y1, fy = axis(4 * h, h)
    x0, x1, fx = axis(4 * w, w)
    v = c[y0] * (8 - fy)[:, None] + c[y1] * fy[:, None]
    return (v[:, x0] * (8 - fx)[None] + v[:, x1] * fx[None] + 32) >> 6


def hr_rgb(luma, chroma):
    """240 x 320 x 3 RGB8 from an HR luma and the LR chroma (60 x 80 x 2)"""
    cb, cr = chroma_up(chroma[..., 0]), chroma_up(chroma[..., 1])
    return np.stack(rgb8(luma, cb, cr), -1)


def res_view(res):
    """the residual as a grey picture: 128 + 4 r"""
    return np.clip(128 + 4 * res, 0, 255)


def screen(lr, chroma, res, layout, nearest=False, resview=False, div=160, on=True):
    """the 480 x 640 x 3 4-bit colours on the VGA pins.
       layout 0: the network's picture, doubled          1: the comparison picture, doubled
              2: split, doubled: comparison left of HR column div, network from div on, a white
                 divider line on HR column div (div in 0..320; 320 = no network)
              3: side by side at 1x on rows 120..359: comparison left, network right
       nearest: the comparison is the LR picture doubled (pixel repeat) instead of bicubic
       resview: the network's side shows its residual, grey 128 + 4 r (no colour)"""
    kind = "nearest" if nearest else "bicubic"
    cmp_y = bicubic(lr, kind)
    net_y = res_view(res) if resview else np.clip(bicubic(lr, "bicubic") + res, 0, 255)
    neutral = np.full_like(chroma, 128)
    cmp_rgb = hr_rgb(cmp_y, chroma)
    net_rgb = hr_rgb(net_y, neutral if resview else chroma)
    vy, hx = np.mgrid[0:480, 0:640]
    if layout in (0, 1, 2):
        row, col = vy // 2, hx // 2
        if layout == 0:
            pix = net_rgb[row, col]
        elif layout == 1:
            pix = cmp_rgb[row, col]
        else:
            pix = np.where((col < div)[..., None], cmp_rgb[row, col], net_rgb[row, col])
            pix = np.where((col == div)[..., None], 255, pix)
        inside = np.ones((480, 640), bool)
    else:
        row = np.clip(vy - 120, 0, HH - 1)
        left = hx < 320
        col = np.where(left, hx, hx - 320)
        pix = np.where(left[..., None], cmp_rgb[row, col], net_rgb[row, col])
        inside = (vy >= 120) & (vy < 360)
    inside = inside & on
    d = DITHER[vy & 1, hx & 1]
    out = np.zeros((480, 640, 3), np.int64)
    for k in range(3):
        c = pix[..., k] + d
        out[..., k] = np.where(inside, np.where(c > 255, 15, c >> 4), 0)
    return out


# ---- the weight memories of the RTL -----------------------------------------------------------
def rom_words(p, k):
    """layer weights as the RTL's ROM: step s = position (ky*3+kx) * G + group, G = cin / k;
    a word holds, for every output channel o, the k weights of channels g*k .. g*k+k-1
    at bits ((o*k + e) * 8)"""
    w = p["w"]
    cout, cin = w.shape[:2]
    g = cin // k
    words = []
    for s in range(9 * g):
        pos, grp = divmod(s, g)
        ky, kx = divmod(pos, 3)
        v = 0
        for o in range(cout):
            for e in range(k):
                v |= (int(w[o, grp * k + e, ky, kx]) & 0xFF) << ((o * k + e) * 8)
        words.append(v)
    return words


def write_hex(params, outdir):
    """mem/sr_w<l>.hex (weights), sr_b<l>.hex (bias, 26 bits), sr_m<l>.hex (M, 16 bits) for
    $readmemh, and sr_shifts.svh (the 4 shifts, included by rtl/sr_pkg.sv)"""
    for l, p in enumerate(params):
        cout = p["w"].shape[0]
        nd = (cout * K[l] * 8 + 3) // 4
        with open(os.path.join(outdir, "sr_w%d.hex" % l), "w") as f:
            for v in rom_words(p, K[l]):
                f.write("%0*x\n" % (nd, v))
        with open(os.path.join(outdir, "sr_b%d.hex" % l), "w") as f:
            for v in p["b"]:
                f.write("%07x\n" % (int(v) & ((1 << ACC_BITS) - 1)))
        with open(os.path.join(outdir, "sr_m%d.hex" % l), "w") as f:
            for v in p["m"]:
                f.write("%04x\n" % int(v))
    with open(os.path.join(outdir, "sr_shifts.svh"), "w") as f:
        f.write("// written by sr/model/sr_model.py write_hex(): the layers' requant shifts\n")
        for l, p in enumerate(params):
            f.write("localparam int SH%d = %d;\n" % (l, p["sh"]))

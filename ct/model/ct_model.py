"""CT scanner: the specification of what the board computes, bit for bit (ct/rtl/ follows it).

The PC simulates a parallel-beam CT scanner (ct_scene.py: X-ray photons through a phantom, a row of
256 detectors, Poisson noise) and sends each view, the photon counts of the 256 detectors at one
gantry angle, as a UDP datagram. The board turns each view into line integrals (the log of the air
count over the count), filters pairs of views with the ramp filter in the frequency domain (one
512-point FFT carries two views: one in the real part, one in the imaginary), backprojects them into
a 256 x 256 image as they come, and shows the sinogram and the image building up on VGA.

Names used here and in the RTL:
  ND = 256    detectors (index d, centre at d - 127.5 detector widths from the axis)
  NI = 256    image pixels a side (pixel x, y; pixel size = detector width; centre (127.5, 127.5))
  NF = 512    FFT points (the views zero-padded, so the circular convolution is a linear one)
  L(I)        log2 of a 16-bit count in Q4.12: 4096 e + LT[the 12 bits below the leading one]
  p           a line integral: L(air count of the detector) - L(count), Q4.12 log2 units (17 bits)
  q           the filtered view (18 bits): q = 2^QS (p * h), h the ramp filter's kernel
  t           where a pixel's ray hits the detector row, in detector units, Q.20 (32 bits)
  acc         a pixel's sum of interpolated q over the views so far (27 bits, saturating)
  k           views backprojected in this scan so far

The geometry: pixel (x, y) sits at X = x - 127.5 (right), Y = 127.5 - y (up). A view at angle th
measures along s = X cos th + Y sin th; detector d's centre is at s = d - 127.5, so the pixel
projects to t = X cos th + Y sin th + 127.5 detector units. The host sends cos th and sin th as
Q.20 integers (cs, sn), so t = t00 + x cs - y sn with t00 = (255 (sn - cs) + (255 << 20)) >> 1.
The image: mu (per pixel) = acc pi ln2 / (4096 2^QS k), the filtered backprojection formula
f = (pi / K) sum_k q_k(t) with q in log2 units.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "radar", "model"))
import rd_model as R   # noqa: E402  (the streaming FFT's arithmetic: radar/rtl/rd_fft.sv)

ND = 256
NI = 256
NF = 512
WF = 25                         # FFT data bits
F1SCALE = 0b000000111           # forward FFT: stages 0..2 halve (/8)
QS = 3                          # q carries QS more fraction bits than p (q = 2^QS p * h)
F2SCALE = (1 << (8 - QS)) - 1   # inverse FFT: stages 0..7-QS halve; 512 x 4 / 2^(3 + 8 - QS) = 2^QS
HB = 18                         # H table bits (unsigned value < 2^17, x 4 x 65536)
WQ = 18                         # filtered view bits
WA = 27                         # accumulator bits
FRAC = 20                       # t fraction bits
IFB = 8                         # interpolation fraction bits (t[19:12])
MAXK = 4095                     # views a scan (k counts to this)
GSH = 8                         # display: g = (G << GSH) // k, at most 2^23 - 1
PSH = 20                        # display: pix = (acc25 g) >> PSH + O
PORT = 28900
CPORT = 28901
HDR = 16
VLEN = HDR + 2 * ND             # 528
ILEN = 6 + 4 * NI               # image row reply
F_FIRST, F_LAST, F_AIR = 1, 2, 4
FILTERS = ["RAM-LAK", "SHEPP-LOG", "COSINE", "HANN"]
NSTAT = 16
STATS = ["dgrams", "bad", "lost", "views", "pairs", "scans", "air", "wait", "replies", "skipped",
         "cycles", "sps", "cfg", "switches", "stack", "rows"]

# the configuration ('C' datagram)
CFG_DEF = dict(filt=0, g=9038, o=-535, ssh=7, vsh=0, w=400, l=40)   # == window(400, 40)


def sat(x, w):
    return np.clip(np.asarray(x, np.int64), -(1 << (w - 1)), (1 << (w - 1)) - 1)


# ---- line integrals: log2 of the counts ---------------------------------------------------------
LT = np.minimum(4095, np.rint(4096 * np.log2(1 + np.arange(4096) / 4096))).astype(np.int64)


def log2c(i):
    """L(I) for 16-bit counts (array): Q4.12 log2, 0 for 0 and 1. The 12 bits below the leading
    one index LT (truncated when there are more, zero-filled when fewer)."""
    i = np.maximum(np.asarray(i, np.int64), 1)
    e = np.floor(np.log2(i)).astype(np.int64)
    e = np.where((1 << (e + 1)) <= i, e + 1, e)            # (float log2 rounding near powers of 2)
    e = np.where((1 << e) > i, e - 1, e)
    m = np.where(e >= 12, i >> np.maximum(e - 12, 0), i << np.maximum(12 - e, 0)) & 4095
    return (e << 12) + LT[m]


def line_integrals(counts, li0):
    """p = L(air) - L(count), 17-bit signed"""
    return np.asarray(li0, np.int64) - log2c(counts)


# ---- the ramp filter ---------------------------------------------------------------------------
def kernel():
    """the band-limited ramp filter's kernel h[n] (Kak & Slaney (3.61), detector width 1), circular
    over NF: h[0] = 1/4, h[odd n] = -1/(pi n)^2, else 0"""
    n = np.arange(NF)
    m = np.where(n <= NF // 2, n, n - NF)
    h = np.where(m == 0, 0.25, np.where(m % 2 != 0, -1.0 / (np.pi * np.maximum(1, np.abs(m))) ** 2, 0.0))
    h[NF // 2] = 0.0
    return h


def h_float(sel):
    """the filter's frequency response, real and even (NF points): FFT of the kernel (so its DC is
    right, not the zero a sampled |f| would have) times the window"""
    H = np.real(np.fft.fft(kernel()))
    f = np.abs(np.fft.fftfreq(NF))                         # cycles a sample, 0 .. 0.5
    if sel == 1:
        w = np.sinc(f)                                     # Shepp-Logan: sin(pi f) / (pi f)
    elif sel == 2:
        w = np.cos(np.pi * f)                              # cosine
    elif sel == 3:
        w = 0.5 + 0.5 * np.cos(2 * np.pi * f)              # Hann
    else:
        w = np.ones(NF)
    return H * w


def h_table(sel):
    """the board's table: H x 4 x 65536 rounded, k = 0 .. 256 (H[k] = H[NF - k])"""
    return np.minimum((1 << (HB - 1)) - 1, np.rint(4 * 65536 * h_float(sel)[:NF // 2 + 1])).astype(np.int64)


HT = [h_table(s) for s in range(4)]
HK = np.minimum(np.arange(NF), NF - np.arange(NF))          # k -> table index


def filt_pair(pa, pb, sel):
    """two views' line integrals (256 each, pb zeros for a lone view) -> their filtered views
    (qa, qb), as ct_filt streams them: X = FFT(pa + j pb, zero-padded) (rd_fft, F1SCALE),
    Y[k] = X[k] H[k] (each part (x H + 2^15) >> 16, saturated to WF bits), then the inverse by the
    swap trick: Z = FFT(Y.im + j Y.re) (F2SCALE), q = (Z.im, Z.re) saturated to WQ bits"""
    re = np.zeros(NF, np.int64)
    im = np.zeros(NF, np.int64)
    re[:ND], im[:ND] = pa, pb
    xr, xi = R.fft_sdf(re, im, WF, F1SCALE, R.TW_R)        # stream order: position p is X[BR9[p]]
    k = R.BR9
    h = HT[sel][HK[k]]
    yr = sat((xr * h + (1 << 15)) >> 16, WF)
    yi = sat((xi * h + (1 << 15)) >> 16, WF)
    nr = np.zeros(NF, np.int64)
    ni = np.zeros(NF, np.int64)
    nr[k], ni[k] = yi, yr                                  # natural order, swapped
    zr, zi = R.fft_sdf(nr, ni, WF, F2SCALE, R.TW_R)
    n = R.BR9
    qa = np.zeros(NF, np.int64)
    qb = np.zeros(NF, np.int64)
    qa[n], qb[n] = sat(zi, WQ), sat(zr, WQ)
    return qa[:ND], qb[:ND]


# ---- backprojection ------------------------------------------------------------------------------
def t00(cs, sn):
    return (255 * (int(sn) - int(cs)) + (255 << FRAC)) >> 1


def tmap(cs, sn):
    """t for every pixel (NI, NI) [y, x] (the RTL adds cs along a row and subtracts sn a row down:
    the same integers)"""
    x = np.arange(NI, dtype=np.int64)[None, :]
    y = np.arange(NI, dtype=np.int64)[:, None]
    return t00(cs, sn) + x * int(cs) - y * int(sn)


def interp(q, t):
    """q at t: q[i] + ((q[i+1] - q[i]) f + 128) >> 8 with i = t >> 20, f = t[19:12], q[256] = 0; 0
    when i is outside 0..255 (rounded: a floor here would bias every pixel by half an LSB a view)"""
    q2 = np.concatenate([np.asarray(q, np.int64), [0]])
    i = t >> FRAC
    ok = (i >= 0) & (i <= ND - 1)
    ic = np.clip(i, 0, ND - 1)
    f = (t >> (FRAC - IFB)) & ((1 << IFB) - 1)
    a, b = q2[ic], q2[ic + 1]
    return np.where(ok, a + (((b - a) * f + (1 << (IFB - 1))) >> IFB), 0)


def bp_pair(acc, qa, qb, ga, gb, nv, first):
    """one pass over the image: acc = (first ? 0 : acc) + qa(t_a) + qb(t_b) (b only when nv = 2),
    saturated to WA bits; ga, gb = (cs, sn)"""
    v = interp(qa, tmap(*ga))
    if nv == 2:
        v = v + interp(qb, tmap(*gb))
    if first:
        return sat(v, WA)
    return sat(acc + v, WA)


# ---- the screen's image and sinogram -------------------------------------------------------------
BAYER = np.array([[0, 8, 2, 10], [12, 4, 14, 6], [3, 11, 1, 9], [15, 7, 13, 5]], np.int64)


def dither(v8, y, x):
    """8-bit grey -> the 4 bits a VGA colour has, ordered (Bayer 4 x 4) dither by position"""
    return np.minimum(15, (np.asarray(v8, np.int64) + BAYER[np.asarray(y) & 3, np.asarray(x) & 3]) >> 4)


def gain(G, k):
    """the display's multiplier for k views: (G << 8) // k, at most 2^23 - 1 (0 for k = 0)"""
    if k == 0:
        return 0
    return min((1 << 23) - 1, (int(G) << GSH) // int(k))


def disp(acc, k, G, O):
    """(NI, NI) 4-bit display from the accumulator: pix = clamp(((sat25(acc) g + 2^19) >> 20) + O, 0, 255)"""
    g = gain(G, k)
    p = ((sat(acc, 25) * g + (1 << (PSH - 1))) >> PSH) + int(O)
    p = np.clip(p, 0, 255)
    y, x = np.mgrid[0:NI, 0:NI]
    return dither(p, y, x)


def sino_row(p, ssh):
    """a view's line integrals -> its sinogram row (8-bit before the dither): clamp(p >> ssh, 0, 255)"""
    return np.clip(np.asarray(p, np.int64) >> ssh, 0, 255)


# window presets (SW[9:8]): soft tissue, lung, bone; G, O for mu_water = 0.0192 a pixel (1 mm)
MU_W = 0.0192


def window(w, l, mu_w=MU_W):
    """(G, O) that map the HU window [l - w/2, l + w/2] to grey 0..255:
    HU = 1000 (mu - mu_w) / mu_w, mu = acc pi ln2 / (4096 2^QS k), pix = acc G / (4096 k) + O
    (G has 4 fraction bits: at least ~56 HU wide fits its 16 bits)"""
    G = 4096 * np.pi * np.log(2) * 1000 * 255 / (4096 * (1 << QS) * mu_w * w)
    O = -(1000 + l - w / 2) * 255 / w
    return int(min(65535, np.floor(G + 0.5))), int(np.floor(O + 0.5))


PRESETS = [None, (400, 40), (1500, -600), (2000, 300)]
PRESET_GO = [None] + [window(w, l) for w, l in PRESETS[1:]]


def eff_cfg(cfg, sw):
    """the display settings in force: the host's, or the preset SW[9:8] picks"""
    c = dict(CFG_DEF, **cfg)
    ps = (sw >> 8) & 3
    if ps:
        c["g"], c["o"] = PRESET_GO[ps]
        c["w"], c["l"] = PRESETS[ps]
    return c


# ---- the whole board ---------------------------------------------------------------------------------
def view_dgram(view, scan, cs, sn, counts, flags=0):
    c = np.asarray(counts, np.int64)
    assert c.shape == (ND,) and c.min() >= 0 and c.max() <= 65535
    return (b"CT" + bytes([flags, 0]) + int(view).to_bytes(2, "big") + int(scan).to_bytes(2, "big") +
            int(cs).to_bytes(4, "big", signed=True) + int(sn).to_bytes(4, "big", signed=True) +
            c.astype(">u2").tobytes())


def parse_view(dg):
    """-> dict or None (a datagram the board drops)"""
    if len(dg) != VLEN or dg[:2] != b"CT":
        return None
    return dict(flags=dg[2], view=int.from_bytes(dg[4:6], "big"), scan=int.from_bytes(dg[6:8], "big"),
                cs=int.from_bytes(dg[8:12], "big", signed=True), sn=int.from_bytes(dg[12:16], "big", signed=True),
                counts=np.frombuffer(dg[16:], ">u2").astype(np.int64))


def angle_cs(th):
    return int(round(np.cos(th) * (1 << FRAC))), int(round(np.sin(th) * (1 << FRAC)))


def cfg_bytes(cfg):
    c = dict(CFG_DEF, **cfg)
    return bytes([c["filt"] & 3]) + int(c["g"]).to_bytes(2, "big") + int(c["o"]).to_bytes(2, "big", signed=True) + \
        bytes([c["ssh"] & 15, c["vsh"] & 7]) + int(c["w"]).to_bytes(2, "big") + int(c["l"]).to_bytes(2, "big", signed=True) + b"\0"


def parse_cfg(b):
    return dict(filt=b[0] & 3, g=int.from_bytes(b[1:3], "big"), o=int.from_bytes(b[3:5], "big", signed=True),
                ssh=b[5] & 15, vsh=b[6] & 7, w=int.from_bytes(b[7:9], "big"), l=int.from_bytes(b[9:11], "big", signed=True))


def parse_done(pl):
    """'C' 'T' 'D' 0 scan(16) views(16) clocks(32)"""
    assert pl[:3] == b"CTD" and len(pl) == 12
    return dict(scan=int.from_bytes(pl[4:6], "big"), views=int.from_bytes(pl[6:8], "big"),
                cycles=int.from_bytes(pl[8:12], "big"))


def parse_row(pl):
    """'C' 'T' 'I' 0 row(16) then 256 int32 accumulators"""
    assert pl[:3] == b"CTI" and len(pl) == ILEN
    return int.from_bytes(pl[4:6], "big"), np.frombuffer(pl[6:], ">i4").astype(np.int64)


def parse_stats(pl):
    assert pl[:3] == b"CTS"
    return {k: int.from_bytes(pl[3 + 4 * i:7 + 4 * i], "big") for i, k in enumerate(STATS)}


class Board:
    """the board's state as views arrive in order (what ct_core + ct_udp do, in the order they do it).
    feed(dgram) takes a view datagram as the receiver takes it; the pair logic:
      * an air view (flag 4) writes the detectors' L(air) and nothing else
      * a view starts a scan if it has the first flag, or if its scan number differs from the last
        view's (the scan's first view was lost); it closes a half-filled pair (as a lone view) and
        starts a new one
      * a pair closes with its second view, or with a view that has the last flag
      * a closed pair is filtered (with the ramp window in force when it closed, even if a new
        configuration comes while it waits for the filter) and backprojected; the first pair of a scan (first flag on its
        first view) writes the accumulator instead of adding; after a last view the scan is done
    """

    def __init__(self, sw=0):
        self.cfg = dict(CFG_DEF)
        self.sw = sw
        self.li0 = np.zeros(ND, np.int64)
        self.acc = np.zeros((NI, NI), np.int64)
        self.k = 0
        self.dsp = np.zeros((NI, NI), np.int64)          # 4-bit (the RTL's memory starts unknown)
        self.sino = np.zeros((256, ND), np.int64)        # 4-bit
        self.open = None                                 # [view dicts] of the half pair
        self.done = []                                   # [(scan, k)]
        self.pairs = 0
        self.views = 0
        self.air = 0
        self.lost = 0
        self.exp = None
        self.cur = None                                  # the last view's scan number
        self.scans = 0
        self.dcfg = None                                 # the settings the display was drawn with
        self.redisplay()                                 # (the board draws it once after reset)

    def set_cfg(self, cfg):
        self.cfg = dict(CFG_DEF, **cfg)
        self.redisplay()

    def redisplay(self):
        c = eff_cfg(self.cfg, self.sw)
        self.dsp = disp(self.acc, self.k, c["g"], c["o"])
        self.dcfg = c

    def feed(self, dg):
        v = parse_view(dg)
        if v is None:
            return
        if v["flags"] & F_AIR:
            self.li0 = log2c(v["counts"])
            self.air += 1
            return
        self.views += 1
        v["first"] = bool(v["flags"] & F_FIRST) or (self.cur is not None and v["scan"] != self.cur)
        self.cur = v["scan"]
        if v["first"]:
            self.exp = None
        if self.exp is not None and v["view"] != self.exp:
            self.lost += (v["view"] - self.exp) & 0xFFFF
        self.exp = (v["view"] + 1) & 0xFFFF
        v["p"] = line_integrals(v["counts"], self.li0)
        r = v["view"] >> self.cfg["vsh"]
        if r < 256:
            self.sino[r] = dither(sino_row(v["p"], self.cfg["ssh"]), r, np.arange(ND))
        if self.open and v["first"]:
            self._run(self.open)
            self.open = None
        if self.open is None:
            self.open = [v]
        else:
            self.open.append(v)
        if len(self.open) == 2 or v["flags"] & F_LAST:
            self._run(self.open)
            self.open = None

    def _run(self, pv):
        a = pv[0]
        b = pv[1] if len(pv) == 2 else None
        qa, qb = filt_pair(a["p"], b["p"] if b else np.zeros(ND, np.int64), self.cfg["filt"])
        first = a["first"]
        nv = len(pv)
        self.k = nv if first else min(MAXK, self.k + nv)
        self.acc = bp_pair(self.acc, qa, qb, (a["cs"], a["sn"]), (b["cs"], b["sn"]) if b else (0, 0), nv, first)
        self.pairs += 1
        self.redisplay()
        if pv[-1]["flags"] & F_LAST:
            self.scans += 1
            self.done.append((pv[-1]["scan"], self.k))

    def mu(self):
        """the image in attenuation per pixel"""
        return self.acc * np.pi * np.log(2) / (4096 * (1 << QS) * max(1, self.k))


# ---- float reference: the same reconstruction in floating point -----------------------------------
def fbp_float(p_ln, thetas, sel=0, n=NI):
    """filtered backprojection in float: p_ln (K, ND) line integrals (natural log), thetas (K,) ->
    (n, n) mu a pixel, same geometry and filters, linear interpolation"""
    K = len(thetas)
    P = np.zeros((K, NF))
    P[:, :ND] = p_ln
    Q = np.real(np.fft.ifft(np.fft.fft(P, axis=1) * h_float(sel)[None, :], axis=1))[:, :ND]
    X = np.arange(n) - (n - 1) / 2
    Xg, Yg = np.meshgrid(X, -X)
    out = np.zeros((n, n))
    qp = np.concatenate([Q, np.zeros((K, 1))], axis=1)
    for q, th in zip(qp, thetas):
        t = Xg * np.cos(th) + Yg * np.sin(th) + (ND - 1) / 2
        i = np.floor(t).astype(int)
        f = t - i
        ok = (i >= 0) & (i <= ND - 1)
        ic = np.clip(i, 0, ND - 1)
        out += np.where(ok, q[ic] * (1 - f) + q[ic + 1] * f, 0)
    return out * np.pi / K


# ---- the screen --------------------------------------------------------------------------------------
SINO_X, SINO_Y = 32, 64         # the sinogram: detector d at x = SINO_X + d, row r at y = SINO_Y + r
IMG_X, IMG_Y = 352, 64          # the image: pixel (x, y) at (IMG_X + x, IMG_Y + y)
HEAD, LAB, NUM = 0, 1, 2
TCOL = {HEAD: 0xEE2, LAB: 0xCCC, NUM: 0xFFF}
TITLE = "CT SCANNER  PARALLEL BEAM  256 DETECTORS  FILTERED BACKPROJECTION"
# dynamic fields: (row, label column, label, value column, width, kind)
FIELDS = [(21, 4, "SCAN", 9, 5, "num"), (21, 18, "VIEWS", 24, 4, "num"), (21, 32, "SCANS DONE", 43, 6, "num"),
          (21, 53, "SCANS/S", 61, 3, "num"), (21, 67, "LOST", 72, 4, "num"),
          (23, 4, "FILTER", 11, 9, "filt"), (23, 24, "WINDOW", 31, 4, "num"), (23, 39, "LEVEL", 45, 5, "snum"),
          (23, 53, "AIR SCANS", 63, 4, "num")]


def static_text():
    t = [(0, 1, TITLE, HEAD), (2, 4, "SINOGRAM", HEAD), (2, 44, "IMAGE", HEAD),
         (20, 4, "DETECTOR ACROSS - VIEW DOWN", LAB), (20, 44, "256 X 256 - PIXEL = DETECTOR WIDTH", LAB),
         (26, 4, "PHOTON COUNTS IN OVER UDP 28900 - LOG - FFT RAMP FILTER - BACKPROJECTION", LAB),
         (27, 4, "ALL IN RTL WITH NO CPU     SW9:8 WINDOW PRESET", LAB)]
    for row, col, lab, _, _, _ in FIELDS:
        t.append((row, col, lab, LAB))
    return t


def num(v, digits):
    v = max(0, min(int(v), 10 ** digits - 1))
    return ("%d" % v).rjust(digits)


def snum(v, digits):
    """sign then digits - 1 digits, right-aligned: ' -600', '   40'"""
    a = min(abs(int(v)), 10 ** (digits - 1) - 1)
    s = ("-" if v < 0 else "") + "%d" % a
    return s.rjust(digits)


def dynamic_text(st, cfg):
    """st: scan, views (k), scans, sps, lost, air; cfg: the settings in force (eff_cfg)"""
    vals = [st["scan"], st["views"], st["scans"], st["sps"], st["lost"], cfg["filt"], cfg["w"], cfg["l"], st["air"]]
    out = []
    for (row, _, _, col, wd, kind), v in zip(FIELDS, vals):
        if kind == "num":
            s = num(v, wd)
        elif kind == "snum":
            s = snum(v, wd)
        else:
            s = FILTERS[v].ljust(wd)
        out.append((row, col, s, NUM))
    return out


def text_grid(st=None, cfg=None):
    g = [[(" ", 0)] * 80 for _ in range(30)]
    items = static_text() + (dynamic_text(st, cfg) if st is not None else [])
    for row, col, s, cl in items:
        for i, ch in enumerate(s):
            g[row][col + i] = (ch, cl)
    return g


def screen(sino, dsp, st=None, cfg=None):
    """(480, 640) 12-bit pixels as the VGA pins show them: sino (256, 256) and dsp (256, 256) the
    4-bit memories, st/cfg the text (None: the fixed text only)"""
    A = R._font()
    out = np.zeros((480, 640), np.int64)
    g = text_grid(st, cfg)
    for row in range(30):
        for col in range(80):
            ch, cl = g[row][col]
            if ch == " ":
                continue
            rows = A.font_rows(ch)
            for gy in range(8):
                for gx in range(8):
                    if rows[gy][gx] == "#":
                        out[16 * row + 2 * gy:16 * row + 2 * gy + 2, 8 * col + gx] = TCOL[cl]
    s = np.asarray(sino, np.int64)
    d = np.asarray(dsp, np.int64)
    out[SINO_Y:SINO_Y + 256, SINO_X:SINO_X + ND] = s * 0x111
    out[IMG_Y:IMG_Y + NI, IMG_X:IMG_X + NI] = d * 0x111
    return out

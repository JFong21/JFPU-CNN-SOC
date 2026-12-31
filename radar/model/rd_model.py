"""Bit-exact model of the radar processor (radar/rtl/). It is the specification: the RTL does exactly
this, integer for integer, and radar/dv compares the two. (rd_scene.py is the floating-point
reference, written apart from this file: it makes the radar echoes and processes them in float.)

The radar is FMCW (rd_scene.py has the physics): a frame is NC = 128 chirps; for each chirp the
PC sends NS = 512 real ADC samples of the beat (IF) signal, int16 (the simulated ADC is 12-bit).

1. Range. Per chirp: window xw = (x * WIN_R[n] + 2^12) >> 13 (Hann, Q15, so xw ~ 4 x hann x x,
   18 bits), then a 512-point FFT (fft_sdf: radix-2 decimation in frequency, 18-bit data, the
   last 4 stages halve: stage s adds 2^(s+1) windowed samples spread evenly over the chirp,
   where the Hann window averages 1/2, so its output is at most 2^(s+2) x 2047 halved once per
   halving stage so far: 131,008 < 2^17 at every stage for any 12-bit input; halving only the
   last 3 let the leakage, ~DC at 1500 steps, clip at stage 5). Bins 0..255 are kept (the input is real, so 256..511 mirror them):
   range bin r = r metres (bin spacing c / 2B with B = 150 MHz). They go into the corner-turn
   memory CT[chirp][r] as 18 + 18 bits.
2. Doppler. Per range bin: the 128 chirps' values times WIN_D[c] (Hann, Q15, rounded >> 15,
   18 bits) through a 128-point FFT (25-bit data, no halving: +7 bits of growth fit).
   Doppler bin k -> row d = (k + 64) mod 128, so d = 64 is standing still and the speed is
   (d - 64) * 0.5 m/s, positive = moving away.
3. Power and log. P = re^2 + im^2 (50 bits); L = 256 * floor(log2 P) + the 8 bits after the
   leading one (a piecewise-linear log2 in 1/256 units, 0 for P = 0; 14 bits). The log map
   LM[d][r] (16-bit words: bits 13:0 = L, bit 14 = ring mark, bit 15 = target mark) is what the
   detector reads and what the screen shows.
4. CFAR, two passes over the log map:
   pass 1, along Doppler (each range column, wrapping round, as Doppler does): the training
     cells are d +- 3..6 (two guards each side: a target between bins spreads over 3); noise_d = their sum >> 3. Candidate when
     L > noise_d + thr_d, L > L[d-1], L >= L[d+1] (a peak along Doppler), |d - 64| >= notch.
   pass 2, along range (each Doppler row): training r - 10..r - 3 and r + 3..r + 10 (two guards
     each side); a side counts only when all 8 of its cells exist. CA: noise_r = (sumL + sumR)
     >> 4, or the side that exists >> 3; GO (greatest of): max(sumL, sumR) >> 3. A target when
     the cell is a candidate, L > noise_r + thr_r, L > L[r-1] (if r > 0), L >= L[r+1] (if
     r < 255) and r >= rmin. Its SNR is snr = L - noise_r (1/256 of log2 units).
   Targets come out in row order (d ascending, then r). The first MAXDET = 128 are listed: each
   gets its cell marked (bit 15) and the 8 cells round it marked (bit 14) for the screen. The
   TOPN = 12 with the largest SNR (ties: the earlier one) go into the text under the map.
Averaging logs instead of powers (log-CFAR) needs no divider and no 50-bit sums; its threshold
behaves differently from linear cell averaging (rd_scene.py's reference has both, evaluate.py
measures what that costs).
"""
import numpy as np

NS, NC = 512, 128               # samples per chirp, chirps per frame
NR, ND = 256, 128               # range bins kept, Doppler bins
WR, WD = 18, 25                 # FFT data bits: range, Doppler
TWB = 16                        # twiddle fraction bits (18-bit signed, +1.0 = 65536)
RSCALE = 0b111100000            # bit s: range FFT stage s halves (the last 4: no 12-bit input saturates)
DSCALE = 0b0000000              # Doppler: none
GD, TD = 2, 4                   # Doppler CFAR guard / training cells each side
GR, TR = 2, 8                   # range CFAR
MAXDET, TOPN = 128, 12
LMASK = 0x3FFF
RING, MARK = 1 << 14, 1 << 15

# defaults (evaluate.py chose the thresholds: about 1e-5 false targets a cell on noise alone)
CFG_DEF = dict(thr_d=1216, thr_r=1216, rmin=3, notch=0, go=0, dfloor=1536, dshift=4)

# ---- network ------------------------------------------------------------------------------------
PORT, CPORT = 28800, 28801
HDR = 8                         # 'R' 'D' flags chirp frame(16) 0 0
DLEN = HDR + 2 * NS             # 1032
NSTAT = 16
STATS = ["dgrams", "bad", "lost", "frames", "targets", "replies", "skipped", "wait", "cycles", "fps",
         "thr", "cfg", "dfloor", "switches", "stack", "dets_cut"]


def sat(x, w):
    return np.clip(x, -(1 << (w - 1)), (1 << (w - 1)) - 1)


def hann(n):
    return 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(n) / n)


WIN_R = np.rint(32767 * hann(NS)).astype(np.int64)
WIN_D = np.rint(32767 * hann(NC)).astype(np.int64)


def twiddles(n):
    k = np.arange(n // 2)
    return (np.rint(65536 * np.cos(2 * np.pi * k / n)).astype(np.int64),
            np.rint(-65536 * np.sin(2 * np.pi * k / n)).astype(np.int64))


TW_R, TW_D = twiddles(NS), twiddles(NC)


def bitrev(n_bits):
    return np.array([int(format(i, "0%db" % n_bits)[::-1], 2) for i in range(1 << n_bits)], np.int64)


BR9, BR7 = bitrev(9), bitrev(7)


def fft_sdf(re, im, w, mask, tw):
    """radix-2 DIF FFT over the last axis, as radar/rtl/rd_fft.sv streams it. Stage s (D = N >> (s+1)):
    a = x[j], b = x[j + D] in each block of 2D; s = a + b, d = a - b (halved when mask bit s is
    set, rounding halves to even: (v >> 1) + (v & (v >> 1) & 1)), both saturated to w bits; then
    d *= W^(j 2^s), each component (sum of products + 2^15) >> 16 saturated. Returns the outputs in stream order: position p holds
    X[bitrev(p)]."""
    n = re.shape[-1]
    lg = n.bit_length() - 1
    re, im = re.astype(np.int64), im.astype(np.int64)
    for s in range(lg):
        d = n >> (s + 1)
        shp = re.shape[:-1] + (n // (2 * d), 2, d)
        r, i = re.reshape(shp), im.reshape(shp)
        ar, ai, br, bi = r[..., 0, :], i[..., 0, :], r[..., 1, :], i[..., 1, :]
        v = [ar + br, ai + bi, ar - br, ai - bi]
        if (mask >> s) & 1:
            v = [(x >> 1) + (x & (x >> 1) & 1) for x in v]   # halves round to even (no bias)
        sr, si, dr, di = [sat(x, w) for x in v]
        k = np.arange(d) << s
        wr, wi = tw[0][k], tw[1][k]
        pr = sat((dr * wr - di * wi + (1 << (TWB - 1))) >> TWB, w)
        pi = sat((dr * wi + di * wr + (1 << (TWB - 1))) >> TWB, w)
        re = np.stack([sr, pr], axis=-2).reshape(re.shape)
        im = np.stack([si, pi], axis=-2).reshape(im.shape)
    return re, im


def range_fft(x):
    """x (..., 512) ADC samples -> (re, im) (..., 256): CT rows"""
    x = np.asarray(x, np.int64)
    xw = (x * WIN_R + (1 << 12)) >> 13
    re, im = fft_sdf(xw, np.zeros_like(xw), WR, RSCALE, TW_R)
    return re[..., BR9[:NR]], im[..., BR9[:NR]]


def log2q(p):
    """piecewise-linear log2 in 1/256 units (14 bits), 0 for 0"""
    p = np.asarray(p, np.int64)
    m = np.frexp(np.maximum(p, 1).astype(np.float64))[1].astype(np.int64) - 1
    f = ((p << 8) >> m) & 255
    return np.where(p == 0, 0, (m << 8) | f)


def doppler(cr, ci):
    """CT (128 chirps, 256 r) -> (log map L (128 d, 256 r), power P (128, 256))"""
    xr = (cr * WIN_D[:, None] + (1 << 14)) >> 15
    xi = (ci * WIN_D[:, None] + (1 << 14)) >> 15
    re, im = fft_sdf(xr.T, xi.T, WD, DSCALE, TW_D)        # (256 r, 128 stream positions)
    re, im = re[:, BR7], im[:, BR7]                      # natural k
    p = re * re + im * im
    lg = log2q(p)
    d = (np.arange(ND) + ND // 2) % ND                   # k -> d
    lm = np.zeros((ND, NR), np.int64)
    pm = np.zeros((ND, NR), np.int64)
    lm[d, :] = lg.T
    pm[d, :] = p.T
    return lm, pm


def cfar(lm, cfg):
    """-> dict(cand (128, 256) bool, det (128, 256) bool, noise_r, dets [(r, d, L, snr)] in row order)"""
    L = lm & LMASK
    nd = sum(np.roll(L, -o, axis=0) for o in (-6, -5, -4, -3, 3, 4, 5, 6)) >> 3
    dd = np.abs(np.arange(ND) - ND // 2)[:, None]
    cand = (L > nd + cfg["thr_d"]) & (L > np.roll(L, 1, axis=0)) & (L >= np.roll(L, -1, axis=0)) & (dd >= cfg["notch"])
    P = np.pad(L, ((0, 0), (TR + GR, TR + GR)))
    sl = sum(P[:, TR + GR - o:TR + GR - o + NR] for o in range(GR + 1, GR + TR + 1))
    sr = sum(P[:, TR + GR + o:TR + GR + o + NR] for o in range(GR + 1, GR + TR + 1))
    r = np.arange(NR)
    lok = (r - GR - TR >= 0)[None, :]
    rok = (r + GR + TR <= NR - 1)[None, :]
    if cfg["go"]:
        both = np.maximum(sl, sr) >> 3
    else:
        both = (sl + sr) >> 4
    nr = np.where(lok & rok, both, np.where(lok, sl >> 3, sr >> 3))
    left = np.concatenate([np.full((ND, 1), -1), L[:, :-1]], axis=1)
    right = np.concatenate([L[:, 1:], np.full((ND, 1), -1)], axis=1)
    det = cand & (L > nr + cfg["thr_r"]) & (L > left) & (L >= right) & (r[None, :] >= cfg["rmin"])
    ds, rs = np.nonzero(det)
    dets = [(int(rr), int(d), int(L[d, rr]), int(L[d, rr] - nr[d, rr])) for d, rr in zip(ds, rs)]
    return dict(cand=cand, det=det, noise_r=nr, noise_d=nd, dets=dets)


def marks(lm, dets):
    """the listed targets' marks into the log map words (bit 15 the cell, bit 14 the 8 round it)"""
    lm = lm.copy()
    for r, d, _, _ in dets[:MAXDET]:
        for dr in (-1, 0, 1):
            for dq in (-1, 0, 1):
                rr = r + dr
                if 0 <= rr < NR:
                    lm[(d + dq) % ND, rr] |= MARK if (dr == 0 and dq == 0) else RING
    return lm


def top(dets):
    return sorted(dets, key=lambda t: -t[3])[:TOPN]


def frame(x, cfg=None):
    """one frame of ADC samples (128, 512) -> everything the board computes from it"""
    cfg = dict(CFG_DEF, **(cfg or {}))
    cr, ci = range_fft(x)
    lm, pm = doppler(cr, ci)
    c = cfar(lm, cfg)
    c.update(ct=(cr, ci), lm=lm, pm=pm, words=marks(lm, c["dets"]), top=top(c["dets"]))
    return c


# ---- the screen ---------------------------------------------------------------------------------
MAP_X, MAP_Y = 64, 16           # the map: range r at x = MAP_X + 2r (2 px), row d at y = MAP_Y + 3 (127 - d)
HEAD, LAB, NUM = 0, 1, 2
TCOL = {HEAD: 0xEE2, LAB: 0xCCC, NUM: 0xFFF}
TITLE = "FMCW RADAR  77 GHZ  512 SAMPLES X 128 CHIRPS  RANGE 1 M  SPEED 0.5 M/S"
V_TICKS = [30, 20, 10, 0, -10, -20, -30]
ROW_STAT = 26
TOP_ROWS, TOP_COLS = (27, 28, 29), (1, 21, 41, 61)
# row 26 fields: (label column, label, value's last column, digits)
FIELDS = [(1, "FRAMES", 13, 6), (16, "FPS", 22, 3), (25, "TARGETS", 37, 5), (40, "LOST CHIRPS", 57, 5),
          (60, "CFAR", None, 0), (69, "NOTCH", 76, 1)]
CFAR_COL = 65                    # "CA" / "GO"


def v_row(v):
    d = int(round(v / 0.5)) + 64
    return (MAP_Y + 3 * (127 - d) + 1) // 16


def static_text():
    """[(row, col, text, class)]: what the text memory starts with"""
    t = [(0, 1, TITLE, HEAD)]
    for v in V_TICKS:
        s = ("%+d" % v) if v else "0"
        t.append((v_row(v), 7 - len(s), s, LAB))
    t.append((25, 1, "M/S", LAB))
    for k in range(8):
        t.append((25, 8 + 8 * k, str(32 * k), LAB))
    t.append((25, 73, "RANGE M", LAB))
    for col, lab, _, _ in FIELDS:
        t.append((ROW_STAT, col, lab, LAB))
    return t


def num(v, digits):
    """right-aligned decimal, leading zeros blank (0 shows 0), clipped to the digits"""
    v = min(v, 10 ** digits - 1)
    return ("%d" % v).rjust(digits)


def entry(t):
    """a target in the list under the map: 18 characters "123M -12.5M/S 18DB" """
    if t is None:
        return " " * 18
    r, d, _, snr = t
    h = d - 64
    a = abs(h)
    sp = ("%d" % (a >> 1)).rjust(2)
    sign = "-" if h < 0 else "+"
    sp = (" " + sign + sp[1]) if sp[0] == " " else (sign + sp)
    db = min(99, (snr * 771) >> 16)
    return "%sM %s.%dM/S %sDB" % (num(r, 3), sp, 5 * (a & 1), num(db, 2))


def dynamic_text(st, cfg):
    """[(row, col, text, class)] that the text writer writes: st = frames fps targets lost top,
    cfg = the configuration of the frame (CA/GO, notch)"""
    out = []
    vals = [st["frames"], st["fps"], st["targets"], st["lost"], None, cfg["notch"]]
    for (col, lab, last, dg), v in zip(FIELDS, vals):
        if last is not None:
            out.append((ROW_STAT, last - dg + 1, num(v, dg), NUM))
    out.append((ROW_STAT, CFAR_COL, "GO" if cfg["go"] else "CA", NUM))
    tp = list(st["top"]) + [None] * TOPN
    for i in range(TOPN):
        out.append((TOP_ROWS[i // 4], TOP_COLS[i % 4], entry(tp[i]), NUM))
    return out


def text_grid(st=None, cfg=None):
    g = [[(" ", 0)] * 80 for _ in range(30)]
    items = static_text() + (dynamic_text(st, cfg) if st is not None else [])
    for row, col, s, cl in items:
        for i, ch in enumerate(s):
            g[row][col + i] = (ch, cl)
    return g


def palette():
    """256 colours (RGB 4:4:4): black, blue, magenta, red, orange, yellow, white"""
    keys = [(0, (0, 0, 0)), (40, (0, 0, 6)), (90, (5, 0, 12)), (140, (12, 0, 6)), (180, (15, 6, 0)),
            (220, (15, 13, 0)), (255, (15, 15, 15))]
    out = []
    for i in range(256):
        for (a, ca), (b, cb) in zip(keys, keys[1:]):
            if a <= i <= b:
                f = (i - a) / (b - a)
                c = [int(round(x + (y - x) * f)) for x, y in zip(ca, cb)]
                break
        out.append((c[0] << 8) | (c[1] << 4) | c[2])
    return np.array(out, np.int64)


PAL = palette()


def _font():
    import os
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "chesshw", "gfx"))
    import ch_art
    return ch_art


def screen(words, cfg, st=None, fcfg=None):
    """(480, 640) 12-bit pixels as the VGA pins show them: words = the log map words (128, 256),
    cfg = the configuration now (the colours), fcfg = the last frame's (the text; default cfg)"""
    A = _font()
    out = np.zeros((480, 640), np.int64)
    g = text_grid(st, fcfg or cfg)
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
    w = np.asarray(words, np.int64)
    lv = np.minimum(255, np.maximum(0, (w & LMASK) - cfg["dfloor"]) >> cfg["dshift"])
    col = np.where(w & MARK, 0xFFF, np.where(w & RING, 0x0F0, PAL[lv]))   # (128 d, 256 r)
    img = col[::-1, :]                                                  # top row = d 127
    img = np.repeat(np.repeat(img, 3, axis=0), 2, axis=1)               # (384, 512)
    out[MAP_Y:MAP_Y + 384, MAP_X:MAP_X + 512] = img
    return out


# ---- datagrams ----------------------------------------------------------------------------------
def chirp_dgram(frame_no, chirp, samples, flags=0):
    s = np.asarray(samples, np.int64).astype(">i2").tobytes()
    return bytes([ord("R"), ord("D"), flags, chirp, (frame_no >> 8) & 255, frame_no & 255, 0, 0]) + s


def cfg_bytes(cfg):
    """the 'C' control datagram's 12 configuration bytes"""
    c = dict(CFG_DEF, **cfg)
    return bytes([c["thr_d"] >> 8, c["thr_d"] & 255, c["thr_r"] >> 8, c["thr_r"] & 255, c["rmin"], c["notch"],
                  c["go"], c["dfloor"] >> 8, c["dfloor"] & 255, c["dshift"], 0, 0])


def parse_targets(pl):
    """'R' 'D' 'T' n frame(16) total(16) cycles(32) then n x (r, d, L16, snr16)"""
    assert pl[:3] == b"RDT"
    n = pl[3]
    fr = int.from_bytes(pl[4:6], "big")
    tot = int.from_bytes(pl[6:8], "big")
    cyc = int.from_bytes(pl[8:12], "big")
    dets = []
    for i in range(n):
        b = pl[12 + 6 * i:18 + 6 * i]
        dets.append((b[0], b[1], int.from_bytes(b[2:4], "big"), int.from_bytes(b[4:6], "big")))
    return dict(frame=fr, total=tot, cycles=cyc, dets=dets)


def parse_stats(pl):
    assert pl[:3] == b"RDS"
    return {k: int.from_bytes(pl[3 + 4 * i:7 + 4 * i], "big") for i, k in enumerate(STATS)}

"""Bit-exact Python model of the live spectrogram (rtl/sp_*.sv).

Every function here does what the RTL does, integer for integer, so the tests in dv/ can
compare the hardware against it sample by sample, bin by bin and pixel by pixel. The float
reference (numpy.fft) is only used to judge how accurate the fixed-point FFT is.

  onboard PDM mic (3.125 MHz, 1 bit)
    -> beamformer/ front end with 2 channels: CIC, 48-tap FIR /4, DC blocker  (48.828 kHz, 16-bit)
    -> 1024-sample ring; every HOP=256 new samples take the last N=512        (190.7 frames/s)
    -> Hann window (Q15), 16-bit
    -> 512-point radix-2 FFT, 26-bit complex, Q16 twiddles, one butterfly    (bins 95.4 Hz apart)
    -> power re^2 + im^2 of bins 0..255, summed over 2**f frames per column
    -> log2 with 3 fraction bits (8 steps per octave of power, 0.376 dB a step)
    -> floor / gain from the switches -> 8-bit pixel -> 512 x 256 column RAM (scrolling)
    -> VGA 640x480: spectrogram x 0..511 (newest on the right), live spectrum bars x 512..639,
       0 .. 22.8 kHz bottom to top (SW10: 0 .. 11.4 kHz)
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "beamformer", "model"))
import bfmodel as BF          # noqa: E402  (the PDM front end is the beamformer's)

# ---- configuration (rtl/sp_cfg.svh is written from here by gen.py) --------------------------
FS        = BF.FS                  # 48828.125 Hz audio rate
LOG2N     = 9
N         = 1 << LOG2N             # FFT length
HOP       = 256                    # new samples per frame
RING_LOG2 = 10                     # sample ring depth
NBIN      = N // 2                 # bins kept: 0 .. 255 (0 .. 24.4 kHz)
W         = 26                     # FFT data width (16 bits in + 9 bits of growth + 1 spare)
WIN_W     = 16                     # Hann window, Q15
TW_W      = 18                     # twiddles, Q16: +1.0 = 65536 fits in 18 signed bits
TW_FRAC   = 16
ACC_W     = 51                     # power summed over up to 2**5 frames: a windowed 16-bit
                                   # frame has |X| < 2**23, so p < 2**46 and the sum < 2**51
LOGF      = 3                      # fraction bits of the log
NCOL_LOG2 = 9                      # 512 columns on screen
FPC_BASE  = 2                      # frames per column = 2**(FPC_BASE + SW[8:7]) -> 4 .. 32
FLOOR0    = 64                     # floor = FLOOR0 + 8 * SW[4:0]   (log units)
H_VIS, H_FP, H_SY, H_TOT = 640, 16, 96, 800
V_VIS, V_FP, V_SY, V_TOT = 480, 10, 2, 525
SHOW_BINS = 240                    # bins 0..239 on 480 lines, two lines each


# ---- tables ----------------------------------------------------------------------------------
def hann():
    """Periodic Hann window, Q15 (peak 32767), exactly symmetric: w[i] = w[N - i]."""
    i = np.minimum(np.arange(N), N - np.arange(N))     # (cos rounding would split 16383.5)
    return np.round(32767 * 0.5 * (1 - np.cos(2 * math.pi * i / N))).astype(np.int64)


def twiddles():
    """W^k = exp(-2 pi i k / N), k = 0 .. N/2-1, as (re, im) in Q16."""
    k = np.arange(N // 2)
    wr = np.round((1 << TW_FRAC) * np.cos(2 * math.pi * k / N)).astype(np.int64)
    wi = np.round(-(1 << TW_FRAC) * np.sin(2 * math.pi * k / N)).astype(np.int64)
    return wr, wi


def cmap():
    """256-entry colour map, RGB444 as (r, g, b) 0..15: black, blue, purple, red, orange,
    yellow, white. Piecewise linear between these control points."""
    pts = [(0, (0, 0, 0)), (40, (0, 0, 6)), (90, (6, 0, 10)), (140, (12, 1, 5)),
           (185, (15, 7, 0)), (225, (15, 13, 2)), (255, (15, 15, 15))]
    out = []
    for p in range(256):
        for (p0, c0), (p1, c1) in zip(pts, pts[1:]):
            if p0 <= p <= p1:
                t = (p - p0) / (p1 - p0)
                out.append(tuple(int(math.floor(a + (b - a) * t + 0.5)) for a, b in zip(c0, c1)))
                break
    return out


def sat(x, bits):
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return max(lo, min(hi, int(x)))


def bitrev(i, bits=LOG2N):
    r = 0
    for _ in range(bits):
        r = (r << 1) | (i & 1)
        i >>= 1
    return r


# ---- front end ------------------------------------------------------------------------------
def audio(bits2):
    """bits2: (n, 2) PDM bits, column 0 = the high-phase mic, 1 = the low-phase mic.
    Returns (n // 64, 2) 16-bit samples, the beamformer front end's output."""
    return BF.dc_block(BF.fir_decim(BF.cic(bits2)))


# ---- one frame -------------------------------------------------------------------------------
def window(x):
    """x: 512 16-bit samples, oldest first -> windowed 16-bit samples."""
    w = hann()
    return [sat((int(a) * int(b) + (1 << 14)) >> 15, 16) for a, b in zip(x, w)]


def fft(xw, check=True):
    """Fixed-point radix-2 DIT FFT exactly as rtl/sp_fft.sv: bit-reversed load, stage s pairs
    (ia, ia + 2**s), t = round(b * W^k) per component, a' = a + t, b' = a - t. No scaling:
    26-bit words hold the 9 bits of growth. Returns (re, im) lists, natural order."""
    wr, wi = twiddles()
    re = [0] * N
    im = [0] * N
    for i in range(N):
        re[bitrev(i)] = int(xw[i])
    lim = 1 << (W - 1)
    for s in range(LOG2N):
        h = 1 << s
        for j in range(N // 2):
            pos = j & (h - 1)
            ia = ((j >> s) << (s + 1)) | pos
            ib = ia + h
            k = pos << (LOG2N - 1 - s)
            br, bi = re[ib], im[ib]
            tr = (br * int(wr[k]) - bi * int(wi[k]) + (1 << (TW_FRAC - 1))) >> TW_FRAC
            ti = (br * int(wi[k]) + bi * int(wr[k]) + (1 << (TW_FRAC - 1))) >> TW_FRAC
            ar, ai = re[ia], im[ia]
            re[ia], im[ia] = ar + tr, ai + ti
            re[ib], im[ib] = ar - tr, ai - ti
            if check:
                for v in (re[ia], im[ia], re[ib], im[ib]):
                    assert -lim <= v < lim, "FFT word overflow"
    return re, im


def log2q(p):
    """8 * floor(log2 p) + the 3 bits after the leading one; 0 for p = 0."""
    if p <= 0:
        return 0
    m = p.bit_length() - 1
    return 8 * m + (((p << LOGF) >> m) & 7)


def pixel(acc, f, floor, gain):
    v = (log2q(acc) - 8 * f - floor) << gain
    return max(0, min(255, v))


def cfg_from_sw(sw):
    """What the switches mean (latched at the start of each frame)."""
    return dict(floor=FLOOR0 + 8 * (sw & 31), gain=(sw >> 5) & 3,
                f=FPC_BASE + ((sw >> 7) & 3), freeze=(sw >> 9) & 1, zoom=(sw >> 10) & 1)


# ---- whole engine ----------------------------------------------------------------------------
def run(samples, sw=0, fpc_base=FPC_BASE, swchg=None):
    """Everything the engine computes from a sample stream.
    sw: the switches; swchg = [(n, sw2), ...]: sw2 from the frame whose last sample is sample
    n+1 on (the switches are latched when a frame starts), n ascending. fpc_base: the RTL's FPC_BASE parameter.
    Returns dict: ffts [(re, im) bins 0..255], columns [(col, [256 pixels])], wcol, ram."""
    s = list(samples)
    ffts, cols = [], []
    acc = [0] * NBIN
    fc = 0
    wcol = (1 << NCOL_LOG2) - 1
    ram = np.zeros((1 << NCOL_LOG2, NBIN), dtype=np.int64)
    for t in range(N, len(s) + 1, HOP):
        cur = sw
        for n, v in (swchg or []):
            if t > n:
                cur = v
        c = cfg_from_sw(cur)
        f = c["f"] - FPC_BASE + fpc_base
        re, im = fft(window(s[t - N:t]))
        ffts.append((re[:NBIN], im[:NBIN]))
        last = fc >= (1 << f) - 1
        pw = [re[k] * re[k] + im[k] * im[k] for k in range(NBIN)]
        acc = [p if fc == 0 else a + p for a, p in zip(acc, pw)]
        assert max(acc) < 1 << ACC_W, "column sum overflow"
        if last:
            if not c["freeze"]:
                col = (wcol + 1) & ((1 << NCOL_LOG2) - 1)
                px = [pixel(a, f, c["floor"], c["gain"]) for a in acc]
                ram[col] = px
                cols.append((col, px))
                wcol = col
            fc = 0
        else:
            fc += 1
    return dict(ffts=ffts, columns=cols, wcol=wcol, ram=ram)


def levels(samples):
    """LED meter: after each hop, the bit length of the hop's peak |sample| (0..16)."""
    s = list(samples)
    return [max(abs(int(v)) for v in s[t - HOP:t]).bit_length() for t in range(HOP, len(s) + 1, HOP)]


def led_bar(n):
    return (1 << n) - 1


def render(ram, wcol, zoom=0):
    """The 640x480 picture as (480, 640, 3) RGB444 levels. zoom (SW10): 4 lines a bin."""
    cm = np.array(cmap(), dtype=np.int64)
    img = np.zeros((V_VIS, H_VIS, 3), dtype=np.int64)
    ncol = 1 << NCOL_LOG2
    for y in range(V_VIS):
        b = (V_VIS - 1 - y) >> (2 if zoom else 1)
        cols = (wcol + 1 + np.arange(ncol)) & (ncol - 1)
        img[y, :ncol] = cm[ram[cols, b]]
        p = int(ram[wcol, b])
        bar = np.arange(H_VIS - ncol)
        img[y, ncol:][bar < (p >> 1)] = cm[p]
    return img


# ---- float reference -------------------------------------------------------------------------
def fft_float(xw):
    return np.fft.fft(np.asarray(xw, dtype=float))


def bin_hz(k):
    return k * FS / N

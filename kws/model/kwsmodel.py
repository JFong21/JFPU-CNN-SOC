"""Bit-exact Python model of the keyword spotter's feature front end (rtl/kws_feat.sv) and of
the firmware's input step (fw/kws.c). The training set goes through these same functions, so the
network learns on exactly the numbers the board will hand it.

  onboard PDM mic -> beamformer/ front end, 2 channels (CIC, FIR /4, DC blocker), 48.828 kHz 16-bit
    -> every HOP = 256 samples: the last N = 512, Hann (Q15), 512-point FFT    (spectro/, bit exact)
    -> power re^2 + im^2 of bins 0..255, summed over FPF = 4 FFT frames        (one feature frame,
                                                                                 1024 samples, 21 ms)
    -> NMEL = 24 triangular bands: bin k adds p * w(k) to band lo(k) and p * (256 - w(k)) to the
       next band (one multiply each; band "-1" and band 24 are the triangles' outer edges, dropped)
    -> log2 with 3 fraction bits (8 steps per octave of power, 0.376 dB a step), minus FOFF,
       clamped to 0..255: one feature byte per band                          (the feature RAM)
  firmware, per inference: the newest T = 48 frames (1.007 s), minus their mean, clamped to int8
    -> the CNN (ml/kws_netdef.py)
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "spectro", "model"))
import spmodel as SP          # noqa: E402  (the window, FFT and log are the spectrogram's)

FS     = SP.FS                 # 48828.125 Hz
N      = SP.N                  # 512
HOP    = SP.HOP                # 256
NBIN   = SP.NBIN               # 256
FPF    = 4                     # FFT frames summed per feature frame
FHOP   = FPF * HOP             # 1024 samples = 20.97 ms
NMEL   = 24                    # bands
T      = 48                    # feature frames per inference window (1.007 s)
F_LO   = 150.0                 # lower edge of band 0, Hz
F_HI   = 7600.0                # upper edge of the top band (the training audio stops at 8 kHz)
WARP   = 1400.0                # mel-like warp corner: f = WARP * (10^(m / 2595) - 1); bigger
                               # than the usual 700 so the lowest triangles are > 1 bin wide
W_ONE  = 256                   # weight 1.0 (Q8)
FOFF   = 160                   # feature = clamp(log2q(band) - FOFF, 0, 255)
BIN_W  = 51                    # one bin's power summed over 4 frames: < 2**48 (Parseval)
MEL_W  = 58                    # a band: < 2**48 * 256 summed over every bin (Parseval again)
RING   = 64                    # feature frames kept in the feature RAM


# ---- the band table --------------------------------------------------------------------------
def _warp(f):
    return 2595.0 * np.log10(1.0 + f / WARP)


def _unwarp(m):
    return WARP * (10.0 ** (m / 2595.0) - 1.0)


def centers():
    """NMEL + 2 triangle corners in bin units: c[0] lower edge, c[1..NMEL] band centres,
    c[NMEL+1] upper edge."""
    m = np.linspace(_warp(F_LO), _warp(F_HI), NMEL + 2)
    return _unwarp(m) * N / FS


def mel_table():
    """Per bin k: (slot, w). slot j in 0..NMEL means the bin sits between corners j and j+1; it
    adds p*w to band j-1 and p*(256-w) to band j (band -1 and band NMEL are thrown away).
    Bins outside [c0, c_last] get slot = NMEL+1 (unused). Returns (K0, K1, slot[256], w[256])."""
    c = centers()
    slot = np.full(NBIN, NMEL + 1, dtype=np.int64)
    w = np.zeros(NBIN, dtype=np.int64)
    k0, k1 = int(math.ceil(c[0])), int(math.floor(c[-1]))
    for k in range(k0, k1 + 1):
        j = int(np.searchsorted(c, k, side="right")) - 1
        j = min(j, NMEL)
        slot[k] = j
        w[k] = int(round(W_ONE * (c[j + 1] - k) / (c[j + 1] - c[j])))
    return k0, k1, slot, w


def mel_matrix():
    """(NMEL, NBIN) integer weights, the same table as a matrix (band b gets bins' weights)."""
    k0, k1, slot, w = mel_table()
    m = np.zeros((NMEL, NBIN), dtype=np.int64)
    for k in range(k0, k1 + 1):
        j = slot[k]
        if 1 <= j <= NMEL:
            m[j - 1, k] += w[k]
        if 0 <= j <= NMEL - 1:
            m[j, k] += W_ONE - w[k]
    return m


# ---- one FFT frame, vectorized over frames (bit exact with spmodel.window + spmodel.fft) -----
_HANN = SP.hann()
_WR, _WI = SP.twiddles()
_BREV = np.array([SP.bitrev(i) for i in range(N)])


def window_frames(x):
    """x: (F, 512) int64 samples -> windowed, rounded, saturated 16-bit."""
    y = (x * _HANN + (1 << 14)) >> 15
    return np.clip(y, -32768, 32767)


def fft_frames(xw):
    """(F, 512) windowed samples -> (re, im) (F, 512) int64, exactly sp_fft."""
    F = xw.shape[0]
    re = np.zeros((F, N), dtype=np.int64)
    im = np.zeros((F, N), dtype=np.int64)
    re[:, _BREV] = xw
    half = 1 << (SP.TW_FRAC - 1)
    for s in range(SP.LOG2N):
        h = 1 << s
        j = np.arange(N // 2)
        pos = j & (h - 1)
        ia = ((j >> s) << (s + 1)) | pos
        ib = ia + h
        k = pos << (SP.LOG2N - 1 - s)
        wr, wi = _WR[k], _WI[k]
        br, bi = re[:, ib], im[:, ib]
        tr = (br * wr - bi * wi + half) >> SP.TW_FRAC
        ti = (br * wi + bi * wr + half) >> SP.TW_FRAC
        ar, ai = re[:, ia], im[:, ia]
        re[:, ia], im[:, ia] = ar + tr, ai + ti
        re[:, ib], im[:, ib] = ar - tr, ai - ti
    return re, im


def log2q(v):
    """Vectorized spmodel.log2q: 8 * floor(log2 v) + 3 bits after the leading one; 0 for 0."""
    v = np.asarray(v, dtype=np.int64)
    out = np.zeros(v.shape, dtype=np.int64)
    nz = v > 0
    vv = v[nz]
    m = np.floor(np.log2(vv.astype(np.float64))).astype(np.int64)
    # float log2 can be off by one right at a power of two: fix it with integer checks
    m = np.where((np.left_shift(np.int64(1), m) > vv), m - 1, m)
    m = np.where((m < 62) & (np.left_shift(np.int64(1), np.minimum(m + 1, 62)) <= vv), m + 1, m)
    frac = np.where(m >= LOGF_SH, (vv >> np.maximum(m - 3, 0)) & 7, (vv << np.maximum(3 - m, 0)) & 7)
    out[nz] = 8 * m + frac
    return out


LOGF_SH = 3


# ---- the whole feature front end ---------------------------------------------------------------
def bin_powers(samples):
    """16-bit samples -> (nfft, 256) per-frame powers. FFT frame i ends at sample 256*(i+2)-1,
    i.e. it is computed once 512 + 256*i samples are in (the RTL starts at the second hop)."""
    s = np.asarray(samples, dtype=np.int64)
    nf = (len(s) - N) // HOP + 1
    if nf <= 0:
        return np.zeros((0, NBIN), dtype=np.int64)
    idx = np.arange(nf)[:, None] * HOP + np.arange(N)[None, :]
    re, im = fft_frames(window_frames(s[idx]))
    return re[:, :NBIN] ** 2 + im[:, :NBIN] ** 2


def bands_from_bins(binsum):
    """(F, 256) power summed over FPF frames -> (F, NMEL) band sums, exactly the RTL's order
    (integer, so the order doesn't matter)."""
    return binsum @ mel_matrix().T


def features(samples, phase=0):
    """16-bit samples -> (F, NMEL) feature bytes (uint8). phase: FFT frames already counted
    into the current feature frame when samples[0] arrives... kept 0 (the RTL starts at reset:
    feature frame j = FFT frames 4j .. 4j+3)."""
    p = bin_powers(samples)
    nfeat = p.shape[0] // FPF
    bs = p[:nfeat * FPF].reshape(nfeat, FPF, NBIN).sum(axis=1)
    assert bs.size == 0 or bs.max() < (1 << BIN_W)
    mel = bands_from_bins(bs)
    assert mel.size == 0 or mel.max() < (1 << MEL_W)
    return np.clip(log2q(mel) - FOFF, 0, 255).astype(np.uint8)


def features_ref(samples):
    """Slow, scalar reference made from spmodel's own functions (tests only)."""
    s = [int(v) for v in samples]
    k0, k1, slot, w = mel_table()
    out = []
    acc = [0] * NBIN
    fc = 0
    for t in range(N, len(s) + 1, HOP):
        re, im = SP.fft(SP.window(s[t - N:t]))
        pw = [re[k] * re[k] + im[k] * im[k] for k in range(NBIN)]
        acc = [p if fc == 0 else a + p for a, p in zip(acc, pw)]
        fc += 1
        if fc == FPF:
            fc = 0
            band = [0] * (NMEL + 2)
            for k in range(k0, k1 + 1):
                band[slot[k]] += acc[k] * int(w[k])
                band[slot[k] + 1] += acc[k] * (W_ONE - int(w[k]))
            out.append([max(0, min(255, SP.log2q(band[b + 1]) - FOFF)) for b in range(NMEL)])
    return np.array(out, dtype=np.uint8).reshape(-1, NMEL)


# ---- firmware input step ----------------------------------------------------------------------
def net_input(win):
    """(T, NMEL) feature bytes -> int8 (1, T, NMEL): x = clamp(f - mean, -128, 127), mean =
    floor((sum + T*NMEL/2) / (T*NMEL)) (fw/kws.c does exactly this)."""
    win = np.asarray(win, dtype=np.int64)
    n = win.size
    mean = (int(win.sum()) + n // 2) // n
    return np.clip(win - mean, -128, 127).astype(np.int8)[None]


def net_input_batch(wins):
    """(B, T, NMEL) -> (B, 1, T, NMEL) int8, the same as net_input per window."""
    wins = np.asarray(wins, dtype=np.int64)
    n = wins.shape[1] * wins.shape[2]
    mean = (wins.sum(axis=(1, 2)) + n // 2) // n
    return np.clip(wins - mean[:, None, None], -128, 127).astype(np.int8)[:, None]

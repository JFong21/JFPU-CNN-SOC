"""Bit-exact Python model of the noise-removing microphone (rtl/dn_*.sv).

Every function does what the RTL does, integer for integer, so dv/ compares the hardware against
it sample by sample. The network's weights come from ml/ (dn_quant.py writes mem/dn_params.npz).

  onboard PDM mic -> beamformer/ front end, 2 channels (CIC, FIR /4, DC blocker)   48.828 kHz
  -> input gain (SW5..4: x1 .. x8, saturating)
  -> 512-sample ring; every HOP = 256 new samples take the last N = 512
  -> sqrt-Hann window (Q15) -> 512-point FFT (W-bit complex, Q16 twiddles)
  -> bins 0..84 (0 .. 8.0 kHz): power re^2 + im^2 -> log2 with 3 fraction bits -> minus L_OFS
  -> network: dense 85 -> 64 tanh, GRU 64 -> 128, dense 128 -> 85 sigmoid  (int8 weights,
     int16 activations Q14, int32 accumulators, power-of-two scales, table tanh / sigmoid)
  -> gain per bin (SW14 bypass: 1.0; SW13..12: attenuation limited to -inf/-20/-12/-6 dB)
  -> Y = g X >> 20 on bins 0..84, 0 above; inverse FFT as a forward FFT of conj(Y) (the result
     is real, so its real part is N y / 2**PRE) -> sqrt-Hann window -> overlap-add
  -> output ring; sample m is played LAT = N + 64 samples after it arrived (12 ms)
  -> volume (SW1..0) -> synth/'s interpolator + delta-sigma -> audio jack
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DN = os.path.dirname(HERE)
REPO = os.path.dirname(DN)
sys.path.insert(0, os.path.join(REPO, "beamformer", "model"))
import bfmodel as BF          # noqa: E402

# ---- configuration (rtl/dn_cfg.svh is written from here by gen.py) --------------------------
FS = BF.FS                     # 48828.125 Hz
LOG2N = 9
N = 1 << LOG2N
HOP = 256
NB = 85                        # bins 0..84 carry the speech band (0 .. 8011 Hz)
W = 28                         # FFT word: |X| < 2**23.4 for a 16-bit frame; the inverse's input
                               # (g X) >> 6 grows at most N times -> < 2**26.4: 28 signed bits
TW_W, TW_FRAC = 18, 16
WIN_W = 16
LOGF = 3
L_OFS = 192                    # network input = log2q(p) - L_OFS  (real value / 64)
PRE = 6                        # inverse FFT input = g X >> (14 + PRE)
LAT = N + 64                   # samples from in to out (the frame + up to 64 samples of work)
D_IN, D_H = 64, 128            # network sizes
ACT_FRAC = 14                  # activations Q14: 16384 = 1.0
PRE_FRAC = 10                  # pre-activations into the tables: Q10
LUT_LOG2 = 12                  # 4096-entry tanh and sigmoid tables, input step 1/256, +-8
ACC_W = 40
GFLOOR = [0, round(16384 * 10 ** (-20 / 20)), round(16384 * 10 ** (-12 / 20)),
          round(16384 * 10 ** (-6 / 20))]
DS_FS = 32768                  # the synth's delta-sigma
DS_W = 24
PARAMS = os.path.join(DN, "mem", "dn_params.npz")


# ---- tables ----------------------------------------------------------------------------------
def sqrt_hann():
    """sin(pi i / N), Q15, exactly symmetric (w[i] = w[N - i]), w[0] = 0."""
    i = np.minimum(np.arange(N), N - np.arange(N))
    return np.round(32767 * np.sin(math.pi * i / N)).astype(np.int64)


def twiddles():
    k = np.arange(N // 2)
    wr = np.round((1 << TW_FRAC) * np.cos(2 * math.pi * k / N)).astype(np.int64)
    wi = np.round(-(1 << TW_FRAC) * np.sin(2 * math.pi * k / N)).astype(np.int64)
    return wr, wi


def lut_x():
    """Table input for entry e (0..4095): the midpoint of [i/256, (i+1)/256), i = e - 2048."""
    i = np.arange(1 << LUT_LOG2) - (1 << (LUT_LOG2 - 1))
    return (i + 0.5) / 256.0


def tanh_lut():
    return np.round((1 << ACT_FRAC) * np.tanh(lut_x())).astype(np.int64)


def sig_lut():
    return np.round((1 << ACT_FRAC) / (1 + np.exp(-lut_x()))).astype(np.int64)


def bitrev(i, bits=LOG2N):
    r = 0
    for _ in range(bits):
        r = (r << 1) | (i & 1)
        i >>= 1
    return r


BITREV = np.array([bitrev(i) for i in range(N)])


def sat(x, bits):
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return np.clip(x, lo, hi)


def rsr(a, s):
    """Round half up, then arithmetic shift right by s >= 1 (s = 0: unchanged)."""
    a = np.asarray(a, dtype=np.int64)
    return a if s == 0 else (a + (1 << (s - 1))) >> s


# ---- FFT -------------------------------------------------------------------------------------
def fft(re_in, im_in, check=True):
    """Radix-2 DIT FFT exactly as rtl/dn_fft.sv, vectorised over frames: re_in, im_in are
    [F, N] integer arrays in natural order. Returns (re, im) [F, N], natural order."""
    wr, wi = twiddles()
    re = np.zeros_like(re_in)
    im = np.zeros_like(im_in)
    re[:, BITREV] = re_in
    im[:, BITREV] = im_in
    lim = 1 << (W - 1)
    j = np.arange(N // 2)
    for s in range(LOG2N):
        h = 1 << s
        pos = j & (h - 1)
        ia = ((j >> s) << (s + 1)) | pos
        ib = ia + h
        k = pos << (LOG2N - 1 - s)
        br, bi = re[:, ib], im[:, ib]
        tr = (br * wr[k] - bi * wi[k] + (1 << (TW_FRAC - 1))) >> TW_FRAC
        ti = (br * wi[k] + bi * wr[k] + (1 << (TW_FRAC - 1))) >> TW_FRAC
        ar, ai = re[:, ia], im[:, ia]
        re[:, ia], im[:, ia] = ar + tr, ai + ti
        re[:, ib], im[:, ib] = ar - tr, ai - ti
        if check:
            for v in (re, im):
                assert v.min() >= -lim and v.max() < lim, "FFT word overflow"
    return re, im


def log2q(p):
    """8 * floor(log2 p) + the 3 bits after the leading one; 0 for p <= 0 (vectorised)."""
    p = np.asarray(p, dtype=object)
    out = np.zeros(p.shape, dtype=np.int64)
    for idx, v in np.ndenumerate(p):
        v = int(v)
        if v > 0:
            m = v.bit_length() - 1
            out[idx] = 8 * m + (((v << LOGF) >> m) & 7)
    return out


def log2q_i64(p):
    """Same as log2q for p < 2**62, vectorised on int64."""
    p = np.asarray(p, dtype=np.int64)
    m = np.zeros(p.shape, dtype=np.int64)
    v = p.copy()
    for b in (32, 16, 8, 4, 2, 1):
        big = v >= (1 << b)
        m += np.where(big, b, 0)
        v = np.where(big, v >> b, v)
    frac = np.where(m >= LOGF, (p >> np.maximum(m - LOGF, 0)) & 7, (p << np.maximum(LOGF - m, 0)) & 7)
    return np.where(p > 0, 8 * m + frac, 0)


# ---- network ---------------------------------------------------------------------------------
def load_params(path=PARAMS):
    z = np.load(path)
    return {k: z[k].astype(np.int64) for k in z.files}


def act(table, pre_q10):
    idx = np.clip(pre_q10 >> (PRE_FRAC - 8), -(1 << (LUT_LOG2 - 1)), (1 << (LUT_LOG2 - 1)) - 1)
    return table[idx + (1 << (LUT_LOG2 - 1))]


def acc_wrap(a):
    m = 1 << ACC_W
    return ((a + (m >> 1)) % m) - (m >> 1)


PRE_W = 18                     # pre-activations are clamped to 18 signed bits (+-128.0 in Q10)


def pre(acc, s):
    return sat(rsr(acc, s), PRE_W)


def net_step(P, f, h, T=None, S=None, trace=None):
    """One frame. f: [NB] features (log2q - L_OFS), h: [D_H] Q14 state.
    Returns (g [NB] Q14, h_new [D_H])."""
    T = tanh_lut() if T is None else T
    S = sig_lut() if S is None else S
    s1, sg, s2 = int(P["s1"]), int(P["sg"]), int(P["s2"])
    acc1 = acc_wrap(P["b1"] + P["w1"] @ f)
    a1 = act(T, pre(acc1, s1 + 6 - PRE_FRAC))
    H = D_H
    wi, wh, bg = P["wih"], P["whh"], P["bg"]           # [3H, D_IN], [3H, H], [4, H]
    sh = sg + ACT_FRAC - PRE_FRAC
    ar = acc_wrap(bg[0] + wi[0:H] @ a1 + wh[0:H] @ h)
    az = acc_wrap(bg[1] + wi[H:2 * H] @ a1 + wh[H:2 * H] @ h)
    an = acc_wrap(bg[2] + wi[2 * H:] @ a1)
    ahn = acc_wrap(bg[3] + wh[2 * H:] @ h)
    r = act(S, pre(ar, sh))
    z = act(S, pre(az, sh))
    npre = pre(an, sh) + ((r * pre(ahn, sh) + (1 << 13)) >> 14)
    n = act(T, npre)
    hn = n + ((z * (h - n) + (1 << 13)) >> 14)
    acc2 = acc_wrap(P["b2"] + P["w2"] @ hn)
    g = act(S, pre(acc2, s2 + ACT_FRAC - PRE_FRAC))
    if trace is not None:
        trace.append(dict(acc1=acc1, a1=a1, ar=ar, az=az, an=an, ahn=ahn, r=r, z=z, n=n, h=hn,
                          acc2=acc2, g=g))
    return g, hn


# ---- whole chain -----------------------------------------------------------------------------
def cfg_from_sw(sw):
    return dict(bypass=(sw >> 14) & 1, floor=GFLOOR[(sw >> 12) & 3], ingain=(sw >> 4) & 3,
                vol=sw & 3, ch=(sw >> 15) & 1)


def run(samples, sw=0, P=None, trace=False):
    """samples: the front end's 16-bit output (the selected channel). Frame f >= 1 is taken
    when (f + 1) * 256 samples have arrived and covers samples (f - 1) * 256 .. (f + 1) * 256 - 1;
    it finishes output samples (f - 1) * 256 .. f * 256 - 1 (overlap-add with frame f - 1's
    second half; none for frame 1). Switches are read once.
    Returns dict:
      xin    the input after the gain switch
      feat   [F, NB] network inputs;  gain [F, NB] gains used (Q14)
      y      [len] output sample m (from frame m // 256 + 1), before the volume
      play   [len] what the audio path gets at sample tick c: vol(y[c - LAT]) or 0
      spec, inv, nets   per-frame intermediates when trace"""
    P = load_params() if P is None else P
    c = cfg_from_sw(sw)
    x = sat(np.asarray(samples, dtype=np.int64) << c["ingain"], 16)
    L = len(x)
    F = L // HOP
    xp = np.concatenate([np.zeros(N - HOP, dtype=np.int64), x])
    win = sqrt_hann()
    fr = np.stack([xp[f * HOP:f * HOP + N] for f in range(F)]) if F else np.zeros((0, N), np.int64)
    xw = sat((fr * win + (1 << 14)) >> 15, 16)
    Xr, Xi = fft(xw, np.zeros_like(xw))
    Xr, Xi = Xr[:, :NB], Xi[:, :NB]
    p = Xr * Xr + Xi * Xi
    feat = log2q_i64(p) - L_OFS
    T, S = tanh_lut(), sig_lut()
    h = np.zeros(D_H, dtype=np.int64)
    G = np.zeros((F, NB), dtype=np.int64)
    nets = [] if trace else None
    for f in range(1, F):               # frame 0 (half zeros) is never taken: the RTL starts
        g, h = net_step(P, feat[f], h, T, S, nets)     # once 512 samples are in
        if c["bypass"]:
            g = np.full(NB, 1 << ACT_FRAC, dtype=np.int64)
        else:
            g = np.maximum(g, c["floor"])
        G[f] = g
    sh = ACT_FRAC + PRE
    Yr = rsr(G * Xr, sh)
    Yi = rsr(G * Xi, sh)
    Zr = np.zeros((F, N), dtype=np.int64)
    Zi = np.zeros((F, N), dtype=np.int64)
    Zr[:, :NB], Zi[:, :NB] = Yr, -Yi
    Zr[:, N - np.arange(1, NB)] = Yr[:, 1:]
    Zi[:, N - np.arange(1, NB)] = Yi[:, 1:]
    Rr, _ = fft(Zr, Zi)
    v = (Rr * win + (1 << 17)) >> 18                  # x 1/8 (the inverse's N / 2**PRE) and window
    y = np.zeros(L, dtype=np.int64)
    ola = np.zeros(HOP, dtype=np.int64)
    for f in range(F):
        o = sat(ola + v[f, :HOP], 16)
        ola = v[f, HOP:].copy()
        m0 = (f - 1) * HOP
        if m0 >= 0:
            y[m0:m0 + HOP] = o
    play = np.zeros(L, dtype=np.int64)
    if L > LAT:
        play[LAT:] = sat(y[:L - LAT] << c["vol"], 16)
    out = dict(xin=x, feat=feat, gain=G, y=y, play=play, X=(Xr, Xi))
    if trace:
        out.update(nets=nets, Z=(Zr, Zi), inv=Rr, v=v)
    return out


def interp_ds(play, pre=32):
    """Audio pin bits for the played sample stream, as synth/'s sy_out (see symodel.interp_ds)."""
    sys.path.insert(0, os.path.join(REPO, "synth", "model"))
    import symodel as SY
    return SY.interp_ds(np.asarray(play), pre)

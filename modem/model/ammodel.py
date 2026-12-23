"""Bit-exact Python model of the acoustic data modem (rtl/am_*.sv).

Every function here does what the RTL does, integer for integer, so the tests in dv/ can compare
the hardware against it sample by sample and bit by bit. The channel (speaker, room, mic, clock
offset) lives in channel.py; this file is only the two ends.

The scheme: OFDM with differential QPSK, built for a cheap speaker and a MEMS mic in a room.

  frame  = preamble | reference | header | payload symbol 1 .. S          (one symbol = 640 samples)
  symbol = 128-sample cyclic prefix + 512 samples, 40 carriers on FFT bins 12..51 (1.14-4.86 kHz)

  TX  message bytes + CRC-16 -> scramble -> rate-1/2 K=7 convolutional code -> per-symbol
      interleaver -> 2 bits per carrier pick a phase step of 45/135/225/315 degrees -> each
      carrier keeps turning by its steps from symbol to symbol -> sum of 40 cosines from a
      512-entry ROM (no IFFT needed: an IFFT is exactly this sum) -> 2nd-order delta-sigma
      -> 1-bit audio pin (open drain) -> the board's low-pass filter -> speaker

  RX  PDM mic -> beamformer/ front end (48.828 kHz, 16-bit) -> ring of 4096 samples
      -> Schmidl-Cox detector: the preamble only uses even carriers, so its two 256-sample
         halves are equal; P = sum r[n] r[n-256] over 256 samples, R = sum r[n]^2; a frame is
         there while 16 P >= THR R. The middle of that stretch fixes the symbol timing.
      -> every 640 samples: 512 samples -> the spectrogram's fixed-point FFT (spectro/rtl/sp_fft)
      -> Y[k] * conj(Y_prev[k]): the phase step, whatever the room did to the carrier's gain and
         phase (that is why differential: no channel estimate needed)
      -> soft bits (4-bit, scaled per symbol) -> deinterleave -> Viterbi -> descramble -> CRC

Why these choices:
  * 1.1-4.9 kHz: every phone and laptop speaker and mic works there, the board's mic front end
    passes 0.5-5 kHz, and it is below the board's audio low-pass filter.
  * The cyclic prefix (2.6 ms) swallows the direct sound's early echoes; differential phase
    needs no channel estimate and shrugs off slow drift. A frame's FFT window starts BACKOFF
    samples into the prefix so a slightly late timing estimate still lands inside it.
  * Clock offset between a PC sound card and the board (up to a few hundred ppm) only slides
    the timing by a few samples over a frame and turns each carrier's phase a little per
    symbol: both are well inside the margins (channel.py and mer.py measure it).
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(REPO, "spectro", "model"))
sys.path.insert(0, os.path.join(REPO, "beamformer", "model"))
import spmodel as SP          # noqa: E402  (the FFT and its twiddles)
import bfmodel as BF          # noqa: E402  (the mic front end)

# ---- configuration (rtl/am_cfg.svh is written from here by gen.py) --------------------------
F_CLK     = 100_000_000
CLK_PER_S = 2048                   # clocks per audio sample (the mic front end's rate)
FS        = F_CLK / CLK_PER_S      # 48828.125 Hz
N         = 512                    # FFT length
CP        = 128                    # cyclic prefix
SYM       = N + CP                 # 640 samples a symbol (13.1 ms)
K0        = 12                     # first carrier bin (1144 Hz)
NC        = 40                     # carriers, bins K0 .. K0+NC-1 (to 4864 Hz)
NCB       = 2 * NC                 # coded bits per symbol (80)
REPS      = (1, 2, 4, 8)           # mode 0..3: every coded bit is sent on 1, 2, 4 or 8 carriers
ILV_MUL   = 33                     # interleaver: coded bit i -> position (33 i) mod 80
MAXLEN    = 128                    # bytes per message
K         = 7                      # convolutional code constraint length
G0, G1    = 0o133, 0o171           # its generators (the 802.11 / CCSDS pair)
HDR_REP   = 4                      # the header always goes at the most robust rate:
HDR_SYMS  = 3                      #   3 symbols x 10 info bits =
HDR_BITS  = 30                     #   len(8) + mode(2) + crc8(8) + 12 zeros
SOFT_MAX  = 7                      # soft bits -7..7 (4-bit)
PM_W      = 14                     # Viterbi path metrics, modular (soft sums reach +-56)
PM_INIT   = -256                   # start metric of every state but 0
# synthesis
COS_AMP   = 32767
OUT_LIM   = 24575                  # 3/4 full scale: the delta-sigma modulator stays stable
VOL_SH0   = 7                      # out = sum >> (VOL_SH0 - vol), vol = SW[1:0]
DS_DIV    = 64                     # delta-sigma rate: 100 MHz / 64 = 1.5625 MHz (32 per sample)
DS_FS     = 32768                  # its feedback level
DS_W      = 24                     # its integrators
# detector
SC_LAG    = 256
THR       = 6                      # frame there while 16 P >= THR R  (P/R >= 0.375)
EMIN      = 1 << 16                # ... and R >= EMIN (rms 16 LSB): silence never triggers
GAP       = 16                     # the stretch ends at the first of GAP false samples in a row
LMIN      = 128                    # stretch length allowed (ideal: 449 at high SNR)
LMAX      = 640
MID_OFS   = 447                    # preamble body start = middle of the stretch - 447
BACKOFF   = 48                     # FFT window starts this far into the cyclic prefix
RING_LOG2 = 12                     # 4096-sample ring
VER_NUM   = 2                      # frame check: 5 C >= 2 A (see verify)
VER_DEN   = 5
RESUME    = 8                      # samples after a frame's last window: detector back on
UART_DIV  = 868                    # 115200 baud at 100 MHz


# ---- small helpers ---------------------------------------------------------------------------
def sat(x, lim):
    return max(-lim, min(lim, x))


def parity(x):
    return bin(x).count("1") & 1


def bitlen(x):
    return int(x).bit_length()


def lfsr_seq(n, seed=0x7F):
    """802.11 scrambler x^7 + x^4 + 1: out = s6 ^ s3, shifted in at the bottom."""
    s, out = seed, []
    for _ in range(n):
        b = ((s >> 6) ^ (s >> 3)) & 1
        out.append(b)
        s = ((s << 1) | b) & 0x7F
    return out


def crc16_bits(bits):
    """CRC-16/CCITT-FALSE (0x1021, init 0xFFFF) over a bit stream (the modem's bytes go LSB
    first, so per byte it is that CRC of the bit-reversed bytes). Run over data + its CRC
    (sent MSB first) the result is 0."""
    c = 0xFFFF
    for b in bits:
        fb = ((c >> 15) & 1) ^ b
        c = ((c << 1) & 0xFFFF) ^ (0x1021 if fb else 0)
    return c


def crc8_bits(bits):
    """CRC-8 (0x07, init 0xFF)."""
    c = 0xFF
    for b in bits:
        fb = ((c >> 7) & 1) ^ b
        c = ((c << 1) & 0xFF) ^ (0x07 if fb else 0)
    return c


def bytes_to_bits(data):
    return [(byte >> i) & 1 for byte in data for i in range(8)]       # LSB first


def bits_to_bytes(bits):
    return bytes(sum(bits[8 * j + i] << i for i in range(8)) for j in range(len(bits) // 8))


# ---- tables ----------------------------------------------------------------------------------
def cos_rom():
    return np.round(COS_AMP * np.cos(2 * math.pi * np.arange(N) / N)).astype(np.int64)


def ilv_pos():
    """Coded bit i of a symbol goes to position p = (33 i) mod 80: carrier p >> 1, and p & 1
    says which bit of the carrier's pair (0: b0, sign of Im; 1: b1, sign of Re). 33 is odd and
    coprime to 80, so neighbouring coded bits land 16 carriers apart."""
    return [(ILV_MUL * i) % NCB for i in range(NCB)]


def deilv():
    inv = [0] * NCB
    for i, p in enumerate(ilv_pos()):
        inv[p] = i
    return inv


def _papr(octs, carriers, n=N):
    rom = cos_rom()
    t = np.arange(n)
    x = sum(rom[(k * t + 64 * o) % N] for k, o in zip(carriers, octs))
    return float(np.max(np.abs(x)) / np.sqrt(np.mean(x.astype(float) ** 2)))


def _pick_phases(carriers, seed):
    """Octant phases (0..7) for a known symbol, the lowest peak-to-rms of 400 random draws."""
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(400):
        o = rng.integers(0, 8, len(carriers))
        p = _papr(o, carriers)
        if best is None or p < best[0]:
            best = (p, [int(v) for v in o])
    return best[1]


PRE_CARRIERS = [k for k in range(K0, K0 + NC) if k % 2 == 0]      # 20 even bins
DATA_CARRIERS = list(range(K0, K0 + NC))
_TABLES = {}


def pre_phases():
    if "pre" not in _TABLES:
        _TABLES["pre"] = _pick_phases(PRE_CARRIERS, 11)
    return _TABLES["pre"]


def impostor_score(ref):
    """How well a pure linear phase ramp across the carriers (what a sound with a 256-sample
    period gives between two windows 640 apart) can pass verify(): max over the ramp of
    |sum w_k exp(j (beta k - d_k pi/4))| / (20 * 4/pi), d = ref - pre on the even carriers,
    w = sqrt 2 where d is odd (verify's 45-degree rotation scales). A real frame scores ~1."""
    pre = dict(zip(PRE_CARRIERS, pre_phases()))
    ks = np.array(PRE_CARRIERS)
    d = np.array([(ref[k - K0] - pre[k]) & 7 for k in PRE_CARRIERS])
    w = np.where(d & 1, math.sqrt(2), 1.0) * np.exp(-1j * d * math.pi / 4)
    beta = np.linspace(0, math.pi, 2048, endpoint=False)       # k even: beta and beta + pi agree
    s = np.abs((w[None, :] * np.exp(1j * np.outer(beta, ks))).sum(1))
    return float(s.max() / (len(ks) * 4 / math.pi))


def ref_phases():
    """Reference octants. The even carriers (the ones verify() looks at) are tuned so that a
    linear phase ramp matches them as badly as possible (impostor_score; coordinate descent
    from a random start); the odd carriers then keep the symbol's peak-to-rms low."""
    if "ref" not in _TABLES:
        rng = np.random.default_rng(12)
        o = [int(v) for v in rng.integers(0, 8, NC)]
        best = impostor_score(o)
        for _ in range(4):
            for c in range(0, NC, 2):
                for v in range(8):
                    t = list(o)
                    t[c] = v
                    sc = impostor_score(t)
                    if sc < best - 1e-9:
                        best, o = sc, t
        bp = None
        for _ in range(400):
            t = list(o)
            for c in range(1, NC, 2):
                t[c] = int(rng.integers(0, 8))
            p = _papr(t, DATA_CARRIERS)
            if bp is None or p < bp[0]:
                bp = (p, t)
        _TABLES["ref"] = bp[1]
    return _TABLES["ref"]


# ---- coding ----------------------------------------------------------------------------------
def conv_encode(bits):
    """Rate 1/2, K=7. State = the last 6 input bits, newest in bit 5. Out: A (G0) then B (G1)."""
    s, out = 0, []
    for u in bits:
        w = (u << 6) | s
        out += [parity(w & G0), parity(w & G1)]
        s = w >> 1
    return out


def nib(rep):
    """Info bits per symbol: 80 coded-bit slots / rep copies / rate 1/2."""
    return NCB // rep // 2


def header_bits(length, mode):
    hb = [(length >> i) & 1 for i in range(8)] + [(mode >> i) & 1 for i in range(2)]
    c = crc8_bits(hb)
    return hb + [(c >> (7 - i)) & 1 for i in range(8)] + [0] * (HDR_BITS - 18)


def n_payload_syms(length, mode):
    return -(-(8 * length + 16 + K - 1) // nib(REPS[mode]))


def payload_bits(data, mode):
    """data bits (LSB first) + CRC-16 (MSB first), scrambled, then zeros to whole symbols (the
    last K-1 >= 6 of them bring the encoder back to state 0)."""
    db = bytes_to_bits(data)
    c = crc16_bits(db)
    b = db + [(c >> (15 - i)) & 1 for i in range(16)]
    b = [x ^ y for x, y in zip(b, lfsr_seq(len(b)))]
    return b + [0] * (n_payload_syms(len(data), mode) * nib(REPS[mode]) - len(b))


def symbol_steps(coded, rep):
    """80 / rep coded bits -> 40 phase steps in octants. Slot q (0..79) carries coded bit
    q mod (80 / rep), so each bit has rep copies; the interleaver puts slot q at position
    (33 q) mod 80, which spreads the copies 80 / rep positions (40 / rep carriers) apart.
    (b0, b1) of a carrier -> step 1, 3, 5, 7 for 00, 01, 11, 10 (Gray: one bit flips between
    neighbouring steps)."""
    nc = NCB // rep
    assert len(coded) == nc
    b = [[0, 0] for _ in range(NC)]
    for q, p in enumerate(ilv_pos()):
        b[p >> 1][p & 1] = coded[q % nc]
    return [{(0, 0): 1, (0, 1): 3, (1, 1): 5, (1, 0): 7}[(b0, b1)] for b0, b1 in b]


# ---- transmitter -----------------------------------------------------------------------------
def frame_symbols(data, mode=0):
    """The frame as a list of symbols, each a dict {carrier: octant}. Preamble carriers carry a
    1.4375 amplitude (flag 'pre') so the preamble has the same power as a data symbol."""
    assert 1 <= len(data) <= MAXLEN
    syms = [dict(pre=True, oct=dict(zip(PRE_CARRIERS, pre_phases())))]
    ph = list(ref_phases())
    syms.append(dict(pre=False, oct=dict(zip(DATA_CARRIERS, ph))))
    blocks = []
    for bits, rp in ((header_bits(len(data), mode), HDR_REP), (payload_bits(data, mode), REPS[mode])):
        cw = conv_encode(bits)
        nc = NCB // rp
        blocks += [(cw[nc * j:nc * (j + 1)], rp) for j in range(len(cw) // nc)]
    for cb, rp in blocks:
        ph = [(o + s) & 7 for o, s in zip(ph, symbol_steps(cb, rp))]
        syms.append(dict(pre=False, oct=dict(zip(DATA_CARRIERS, ph))))
    return syms


def synth(syms, vol=0):
    """Audio samples (16-bit) of a frame, exactly as am_tx: sample m of a symbol is
    n = (m + 384) mod 512 (the prefix is the symbol's last 128 samples), each carrier adds
    COS[(k n + 64 oct) mod 512]; a preamble carrier adds v + (v >>> 1) - (v >>> 4)."""
    rom = cos_rom()
    m = np.arange(SYM)
    n = (m + N - CP) % N
    out = []
    for s in syms:
        acc = np.zeros(SYM, dtype=np.int64)
        for k, o in s["oct"].items():
            v = rom[(k * n + 64 * o) % N]
            if s["pre"]:
                v = v + (v >> 1) - (v >> 4)
            acc += v
        y = np.clip(acc >> (VOL_SH0 - vol), -OUT_LIM, OUT_LIM)
        out.append(y)
    return np.concatenate(out)


def tx(data, mode=0, vol=0):
    return synth(frame_symbols(bytes(data), mode), vol)


def delta_sigma(x):
    """2nd-order delta-sigma, DS_DIV clocks a step, CLK_PER_S / DS_DIV steps per sample (the
    sample is held). Returns the 1-bit stream (1 = pin released = high)."""
    steps = CLK_PER_S // DS_DIV
    i1 = i2 = 0
    y = DS_FS                 # last output's feedback (reset: 1, as the RTL)
    lim = 1 << (DS_W - 1)
    bits = np.zeros(len(x) * steps, dtype=np.uint8)
    j = 0
    for v in x:
        v = int(v)
        for _ in range(steps):
            i1 = i1 + v - y
            i2 = i2 + i1 - y
            assert -lim <= i1 < lim and -lim <= i2 < lim, "delta-sigma integrator overflow"
            b = 1 if i2 >= 0 else 0
            y = DS_FS if b else -DS_FS
            bits[j] = b
            j += 1
    return bits


# ---- receiver --------------------------------------------------------------------------------
def fft(x):
    """spectro's fixed-point FFT (sp_fft), stage by stage in numpy: same integers as
    spmodel.fft, ~100x faster. x: 512 16-bit samples, oldest first. Returns (re, im) arrays."""
    wr, wi = SP.twiddles()
    LN = SP.LOG2N
    br = np.array([SP.bitrev(i) for i in range(N)])
    re = np.zeros(N, dtype=np.int64)
    im = np.zeros(N, dtype=np.int64)
    re[br] = np.asarray(x, dtype=np.int64)
    j = np.arange(N // 2)
    rnd = 1 << (SP.TW_FRAC - 1)
    for s in range(LN):
        h = 1 << s
        pos = j & (h - 1)
        ia = ((j >> s) << (s + 1)) | pos
        ib = ia + h
        k = pos << (LN - 1 - s)
        bre, bim = re[ib], im[ib]
        tr = (bre * wr[k] - bim * wi[k] + rnd) >> SP.TW_FRAC
        ti = (bre * wi[k] + bim * wr[k] + rnd) >> SP.TW_FRAC
        are, aim = re[ia], im[ia]
        re[ia], im[ia] = are + tr, aim + ti
        re[ib], im[ib] = are - tr, aim - ti
    return re, im


def sc_sums(r):
    """Running Schmidl-Cox sums after each sample n (history before sample 0 is zeros):
    P[n] = sum_{m<256} r[n-m] r[n-m-256],  R[n] = sum_{m<256} r[n-m]^2.
    The RTL updates them with one multiply each: P += r[n-256] (r[n] - r[n-512]),
    R += (r[n] - r[n-256]) (r[n] + r[n-256])."""
    r = np.asarray(r, dtype=np.int64)
    z = np.concatenate([np.zeros(2 * SC_LAG, dtype=np.int64), r])
    a, b, c = z[2 * SC_LAG:], z[SC_LAG:-SC_LAG], z[:-2 * SC_LAG]
    P = np.cumsum(b * (a - c))
    R = np.cumsum((a - b) * (a + b))
    return P, R


def sc_hit(P, R):
    return (R >= EMIN) & (16 * P >= THR * R)


def demod(Y, Yp):
    """One symbol's soft bits from this symbol's and the last symbol's carriers (already
    block-scaled to 16 bits). Returns the 80 slots' soft values in slot order (see
    symbol_steps), and the scale shift."""
    inv = deilv()
    zr, zi = [], []
    for (a, b), (c, d) in zip(Y, Yp):
        zr.append(a * c + b * d)          # Re(Y conj(Yp))
        zi.append(b * c - a * d)          # Im(Y conj(Yp))
    S = sum(abs(x) for x in zr) + sum(abs(x) for x in zi)
    zs = max(0, bitlen(S) - 9)
    soft = [0] * NCB
    for c in range(NC):
        soft[inv[2 * c]] = sat(zi[c] >> zs, SOFT_MAX)       # b0: Im
        soft[inv[2 * c + 1]] = sat(zr[c] >> zs, SOFT_MAX)   # b1: Re
    return soft, zs


def block_scale(re, im):
    """Carriers K0.. as 16-bit pairs: shift = bits of the largest |component| beyond 15."""
    vals = [(int(re[k]), int(im[k])) for k in DATA_CARRIERS]
    mx = 0
    for a, b in vals:
        mx |= (a if a >= 0 else ~a) | (b if b >= 0 else ~b)       # one's complement magnitude
    sh = max(0, bitlen(mx) - 15)
    return [(a >> sh, b >> sh) for a, b in vals], sh


def viterbi(soft, nbits):
    """Soft-decision Viterbi over nbits steps, start and end in state 0. soft: 2*nbits values,
    positive = bit 0. Path metrics are PM_W-bit modular: compared by their wrapped difference,
    which is valid while the spread stays below 2**(PM_W-1) (it stays under ~400)."""
    M = 1 << PM_W
    half = M >> 1
    pm = [PM_INIT % M] * 64
    pm[0] = 0
    dec = []
    for t in range(nbits):
        sa, sb = soft[2 * t], soft[2 * t + 1]
        npm = [0] * 64
        d = 0
        for j in range(32):
            for u in (0, 1):
                ns = (u << 5) | j
                m = []
                for bb in (0, 1):
                    s = (j << 1) | bb
                    w = (u << 6) | s
                    a, b = parity(w & G0), parity(w & G1)
                    bm = (-sa if a else sa) + (-sb if b else sb)
                    m.append((pm[s] + bm) % M)
                diff = (m[0] - m[1]) % M
                pick = 0 if diff < half else 1          # wrapped m0 >= m1 -> path 0
                npm[ns] = m[pick]
                d |= pick << ns
        pm = npm
        dec.append(d)
    s = 0
    out = [0] * nbits
    for t in range(nbits - 1, -1, -1):
        out[t] = s >> 5
        s = ((s & 31) << 1) | ((dec[t] >> s) & 1)
    return out, dec


def viterbi_fast(soft, nbits):
    """Same result as viterbi(), vectorized (for long simulations)."""
    M = 1 << PM_W
    half = M >> 1
    j = np.arange(32)
    par = np.vectorize(parity)
    tabs = []
    for u in (0, 1):
        for bb in (0, 1):
            w = (u << 6) | (j << 1) | bb
            tabs.append((par(w & G0), par(w & G1)))
    pm = np.full(64, PM_INIT % M, dtype=np.int64)
    pm[0] = 0
    dec = np.zeros((nbits, 64), dtype=np.int64)
    soft = np.asarray(soft, dtype=np.int64)
    for t in range(nbits):
        sa, sb = soft[2 * t], soft[2 * t + 1]
        npm = np.zeros(64, dtype=np.int64)
        for u in (0, 1):
            m = []
            for bb in (0, 1):
                a, b = tabs[2 * u + bb]
                bm = np.where(a == 1, -sa, sa) + np.where(b == 1, -sb, sb)
                m.append((pm[(j << 1) | bb] + bm) % M)
            pick = ((m[0] - m[1]) % M >= half).astype(np.int64)
            npm[(u << 5) | j] = np.where(pick == 1, m[1], m[0])
            dec[t, (u << 5) | j] = pick
        pm = npm
    s = 0
    out = [0] * nbits
    for t in range(nbits - 1, -1, -1):
        out[t] = s >> 5
        s = ((s & 31) << 1) | int(dec[t, s])
    return out


def combine(slots, rep):
    """Soft value of each of the symbol's 80 / rep coded bits: the sum of its copies."""
    nc = NCB // rep
    return [sum(slots[r * nc + i] for r in range(rep)) for i in range(nc)]


def verify(Yref, Ypre):
    """Is this really our preamble + reference? Anything with a 256-sample period (a sung or
    whistled note at a multiple of 190.7 Hz, some voices) also makes the detector fire. The
    reference's carriers must turn from the preamble's by the known phase steps ref - pre (the
    room's own phase per carrier cancels, as in the data). On the even carriers: rotate each
    z = Yref conj(Ypre) back by that step; C = sum Re, A = sum |Re z| + |Im z|. Pass when
    VER_DEN C >= VER_NUM A. A 45-degree rotation is done as z (1 - j), which also scales by
    sqrt 2: fine for a threshold."""
    pre = dict(zip(PRE_CARRIERS, pre_phases()))
    ref = dict(zip(DATA_CARRIERS, ref_phases()))
    C = A = 0
    for c, k in enumerate(DATA_CARRIERS):
        if k % 2:
            continue
        (a, b), (cc, d) = Yref[c], Ypre[c]
        zr, zi = a * cc + b * d, b * cc - a * d
        A += abs(zr) + abs(zi)
        dl = (ref[k] - pre[k]) & 7
        for _ in range(dl >> 1):                # -90 degrees: (zr, zi) -> (zi, -zr)
            zr, zi = zi, -zr
        if dl & 1:                              # -45 degrees (x sqrt 2): z (1 - j)
            zr, zi = zr + zi, zi - zr
        C += zr
    return VER_DEN * C >= VER_NUM * A, C, A


def check_header(bits):
    length = sum(bits[i] << i for i in range(8))
    mode = bits[8] | (bits[9] << 1)
    crc = sum(bits[10 + i] << (7 - i) for i in range(8))
    ok = crc == crc8_bits(bits[:10]) and 1 <= length <= MAXLEN and mode < len(REPS)
    return ok, length, mode


def decode_payload(bits, length):
    nb = 8 * length + 16
    b = [x ^ y for x, y in zip(bits[:nb], lfsr_seq(nb))]
    return crc16_bits(b) == 0, bits_to_bytes(b[:8 * length])


def rx(samples, fast=True, trace=None):
    """Run the receiver over a whole sample stream (sample 0 = first after reset). Returns a list
    of events, one per detected preamble:
      dict(det=n_detect, s=body_start, hdr_ok, len, ok, data)
    trace (a list) gets per-symbol internals: (frame, symbol, window_start, shift, zs, soft)."""
    r = np.asarray(samples, dtype=np.int64)
    P, R = sc_sums(r)
    hit = sc_hit(P, R)
    vit = viterbi_fast if fast else (lambda s, n: viterbi(s, n)[0])
    events = []
    n = 0
    L = len(r)
    st, n_up, nfalse = 0, 0, 0
    while n < L:
        c = bool(hit[n])
        if st == 0:
            if c:
                st, n_up, nfalse = 1, n, 0
            n += 1
            continue
        nfalse = 0 if c else nfalse + 1
        if nfalse == GAP:
            st = 0
            n_down = n - GAP + 1
            ln = n_down - n_up
            if LMIN <= ln <= LMAX:
                s = ((n_up + n_down) >> 1) - MID_OFS
                ev, n = _frame(r, s, n, vit, trace, len(events))
                events.append(ev)
                continue
        elif n - n_up >= LMAX + GAP:
            st = 0
        n += 1
    return events


def _frame(r, s, n_det, vit, trace, fidx):
    """Receive one frame whose preamble body starts at sample s, detected at sample n_det.
    Returns (event, next sample index the detector looks at)."""
    L = len(r)
    ev = dict(det=n_det, s=s, hdr_tried=False, hdr_ok=False, len=0, mode=0, ok=False, data=b"",
              pay_done=False)

    def window(j):
        w = s + SYM * j - BACKOFF
        return w, w + N - 1

    def sym(j, prev):
        w, last = window(j)
        if last >= L:
            return None
        seg = r[max(w, 0):w + N]            # (before sample 0 the ring holds zeros)
        re, im = fft(np.concatenate([np.zeros(N - len(seg), dtype=np.int64), seg]))
        Y, sh = block_scale(re, im)
        soft, zs = (None, None) if prev is None else demod(Y, prev)
        if trace is not None:
            trace.append(dict(frame=fidx, sym=j, w=w, sh=sh, zs=zs, soft=soft, Y=Y))
        return Y, soft

    if window(1)[1] <= n_det:          # detected too late for the reference window
        return ev, n_det + 1
    o = sym(0, None)                   # the preamble itself (still in the ring)
    Ypre = o[0]
    o = sym(1, None)
    if o is None:
        return ev, L
    Yp = o[0]
    ev["ver"] = verify(Yp, Ypre)
    if trace is not None:
        trace.append(dict(frame=fidx, sym="ver", c=ev["ver"][1], a=ev["ver"][2]))
    if not ev["ver"][0]:
        return ev, window(1)[1] + RESUME
    hsoft = []
    for j in range(2, 2 + HDR_SYMS):
        o = sym(j, Yp)
        if o is None:
            return ev, L
        Yp, soft = o
        hsoft += combine(soft, HDR_REP)
    hb = vit(hsoft, HDR_BITS)
    ev["hdr_tried"] = True
    ok, length, mode = check_header(hb)
    last = 1 + HDR_SYMS
    ev["hdr_ok"], ev["len"], ev["mode"] = ok, length, mode
    if not ok:
        return ev, window(last)[1] + RESUME
    S = n_payload_syms(length, mode)
    rp = REPS[mode]
    allsoft = []
    for j in range(last + 1, last + 1 + S):
        o = sym(j, Yp)
        if o is None:
            return ev, L
        Yp, soft = o
        allsoft += combine(soft, rp)
    pb = vit(allsoft, S * nib(rp))
    ev["ok"], ev["data"] = decode_payload(pb, length)     # (the bytes even if the CRC failed)
    ev["pay_done"] = True
    return ev, window(last + S)[1] + RESUME


# ---- UART (what the board prints) ------------------------------------------------------------
def uart_text(events):
    """Bytes the board sends to the PC: a good message + CR LF; a frame whose header decoded
    but whose CRC failed: '?' CR LF. Frames whose header failed print nothing."""
    out = b""
    for e in events:
        if e["ok"]:
            out += e["data"] + b"\r\n"
        elif e["hdr_ok"]:
            out += b"?\r\n"
    return out

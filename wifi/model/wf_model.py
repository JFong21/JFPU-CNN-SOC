"""Bit-exact reference model of the hardware 802.11a/g receiver (wifi/rtl). Every number here is
an integer the RTL also holds, computed the same way, so the RTL is tested by comparing its
output (and, in the block tests, its internal values) with this model's. It is the receiver's
specification: the RTL files point here for the arithmetic.

Input: int8 I/Q samples at 20 Msample/s (one stream, any number of packets).
Output: one report per packet whose preamble was found: start, rate, length, CFO, status and
the decoded PSDU (see Report).

The chain, as in the RTL:
  front end (wf_front)  packet detection on the short training's 16-sample repetition,
                        coarse CFO from it, fine timing from a sign-quantised cross-correlation
                        with the long training, fine CFO from the long training's repetition
  symbol engine         64-sample windows out of the sample ring, derotated by the CFO (wf_nco),
   (wf_engine)          FFT (wf_fft), channel estimate from the two long training symbols,
                        equaliser + pilot phase tracking + soft demapper (wf_eq)
  decoder (wf_dec)      deinterleaver, depuncturer, K=7 Viterbi with a sliding traceback,
                        SIGNAL check, descrambler, CRC-32
This file was written without looking at wf_tx.py (the test transmitter), and the reverse.
"""
import math
import zlib
from dataclasses import dataclass, field

import numpy as np

# ---- parameters (the RTL's wf_pkg.sv mirrors these) ---------------------------------------------
WIN = 32            # autocorrelation window (two short training periods)
DET_N = 40          # samples in a row on the plateau before a packet counts as found
EMIN = 256          # least window energy that may count (sum of |x|^2 over WIN)
THR_NUM, THR_DEN = 5, 8     # plateau: mag(P16) >= 5/8 E
END_NUM, END_DEN = 3, 8     # the short training has ended: mag(P16) < 3/8 E...
END_N = 16          # ...for this many samples in a row
R64_NUM, R64_DEN = 3, 8     # long training repetition: mag(P64) >= 3/8 E64...
RUN64 = 32          # ...for this many samples in a row; the run's first sample is a
C_OFS = 70          # the second long training symbol ends about a + C_OFS...
XW = 12             # ...and the cross-correlation peak is searched within +-XW of it
CFO_LAG = 16        # fine CFO: P64 this many samples before the peak (clear of SIGNAL)
SRCH_MAX = 400      # give up this many samples after the short training ended
XC_NUM, XC_DEN = 1, 4       # a real long training: M >= 1/4 of its L1 norm (else a false alarm)
XC_SEG = 4          # the cross-correlation's pieces (see Front)
BACKOFF = 3         # FFT windows start this many samples early, inside the cyclic prefix
RING = 1024         # sample ring (the RTL's limit on how far the front end runs ahead)
TB_D, TB_B = 96, 96         # Viterbi traceback: training depth, bits out per traceback
PM_W = 12           # path metric width (wraps; compared by the sign of the difference)
SOFT_W = 6          # soft bits: -31..31
MAX_LEN = 4095
# sample clock offset (SCO) tracking: the transmitter's and receiver's sample clocks differ by up
# to +-40 ppm (the standard's +-20 ppm at each end), so the symbols drift through the FFT windows,
# up to 4.4 samples over a 4095-octet frame at 6 Mbit/s. The drift D (samples, SCO_F fraction
# bits) and its rate per symbol R are tracked from the pilots' phase slope across the band; each
# symbol is rotated by the slope the residual drift r = D - slip makes, and the windows move
# ("slip") a whole sample at a time, at most SMAX
SCO_F = 16
SMAX = 8
SCO_KP, SCO_KI = 3, 7       # loop gains: D += R + e >> KP, R += e >> KI
D_LIM, R_LIM = 1 << 20, 1 << 14
PQ_SH, PQ_W = 7, 11         # pilots for the slope: >> PQ_SH, saturated to PQ_W bits

# rate code (the SIGNAL field's R1..R4 read as bits 0..3, R1 = bit 0) -> Mbit/s, bits/subcarrier, k/n
RATE_TABLE = {0b1011: (6, 1, 1, 2), 0b1111: (9, 1, 3, 4), 0b1010: (12, 2, 1, 2), 0b1110: (18, 2, 3, 4),
              0b1001: (24, 4, 1, 2), 0b1101: (36, 4, 3, 4), 0b1000: (48, 6, 2, 3), 0b1100: (54, 6, 3, 4)}
MBPS_CODE = {v[0]: k for k, v in RATE_TABLE.items()}

# the long training symbol's subcarriers -26..26 (17.3.3)
LTS_F = [1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0,
         1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1]
USED = [k for k in range(-26, 27) if k != 0]
PILOTS = [-21, -7, 7, 21]
PILOT_BASE = [1, 1, 1, -1]
DATA = [k for k in USED if k not in PILOTS]


def lts_time():
    """the long training symbol in time (one 64-sample period), float"""
    f = np.zeros(64, complex)
    for k, v in zip(range(-26, 27), LTS_F):
        f[k % 64] = v
    return np.fft.ifft(f)


def xc_signs():
    """cross-correlation taps: conj(sign(L)) per sample, as (a, b) = (sign Re, sign Im), 0 -> +1"""
    t = lts_time()
    return [(1 if v.real >= 0 else -1, 1 if v.imag >= 0 else -1) for v in t]


def polarity():
    """pilot polarity p_0..p_126: the x^7+x^4+1 scrambler's output from the all-ones state
    (the state is the 7 bits before the first output), bit 1 -> -1"""
    s = [1] * 7
    while len(s) < 7 + 127:
        s.append(s[-7] ^ s[-4])
    return [1 - 2 * b for b in s[7:]]


# ---- small arithmetic helpers ---------------------------------------------------------------------
def sat(v, w):
    lo, hi = -(1 << (w - 1)), (1 << (w - 1)) - 1
    return max(lo, min(hi, v))


def chk(v, w, what):
    assert -(1 << (w - 1)) <= v < (1 << (w - 1)), "%s = %d leaves %d bits" % (what, v, w)
    return v


def rshr(v, n):
    """arithmetic shift right by n with rounding half up: (v + 2^(n-1)) >> n"""
    return (v + (1 << (n - 1))) >> n if n > 0 else v


def mag(re, im):
    """|z| approximated as max + min/2 (overestimates by at most 11.8%)"""
    a, b = abs(re), abs(im)
    return max(a, b) + (min(a, b) >> 1)


def wrap(v, w):
    v &= (1 << w) - 1
    return v - (1 << w) if v >> (w - 1) else v


# CORDIC in vectoring mode: angle of (x, y) in units of 2^-16 turn (a 16-bit signed number).
CORDIC_N = 14
CORDIC_W = 26                                   # x, y working width
ATAN = [round(math.atan(2.0 ** -i) / (2 * math.pi) * (1 << 16) * 16) for i in range(CORDIC_N)]


def cordic_angle(x, y):
    """x, y: signed integers up to 24 bits. Pre-rotates into the right half plane, then
    CORDIC_N micro-rotations; the angle accumulates in 2^-20 turn units and is rounded to 2^-16."""
    if x == 0 and y == 0:
        return 0
    z = 0
    if x < 0:                                    # rotate by 180 degrees
        x, y, z = -x, -y, 1 << 19                # half a turn in 2^-20 units
    x, y = chk(x, CORDIC_W, "cordic x"), chk(y, CORDIC_W, "cordic y")
    for i in range(CORDIC_N):
        if y >= 0:
            x, y, z = x + (y >> i), y - (x >> i), z + ATAN[i]
        else:
            x, y, z = x - (y >> i), y + (x >> i), z - ATAN[i]
        chk(x, CORDIC_W, "cordic x")
    return wrap(rshr(z, 4), 16)


# sine/cosine table: 1024 entries over a turn, Q11
TRIG_N = 1024
COS = [round(2047 * math.cos(2 * math.pi * i / TRIG_N)) for i in range(TRIG_N)]
SIN = [round(2047 * math.sin(2 * math.pi * i / TRIG_N)) for i in range(TRIG_N)]


def trig_index24(ph):
    """24-bit phase (2^-24 turn) -> table index, rounded"""
    return ((ph + (1 << 13)) >> 14) & (TRIG_N - 1)


# ---- FFT: 64 points, radix-2 decimation in frequency, as the streaming pipeline does it ----------
TW = []                                         # TW[stage][i]: Q14 twiddle (re, im) = exp(-j 2 pi i 2^s / 64)
for _s in range(6):
    _d = 32 >> _s
    TW.append([(round(16384 * math.cos(2 * math.pi * i * (1 << _s) / 64)),
                round(-16384 * math.sin(2 * math.pi * i * (1 << _s) / 64))) for i in range(_d)])
FFT_IN_W = 13


def bitrev6(i):
    return int("{:06b}".format(i)[::-1], 2)


def fft64(xr, xi):
    """xr, xi: 64 ints (13-bit) in time order -> 64 (re, im) 19-bit ints in subcarrier order.
    Stage s (0..5) pairs element i with i + D (D = 32 >> s) inside each block of 2D:
    sum = a + b; diff = (a - b) * W[s][i] >> 14 rounded (stage 5: no multiply)."""
    r = list(xr)
    m = list(xi)
    for v in r + m:
        chk(v, FFT_IN_W, "fft in")
    for s in range(6):
        d = 32 >> s
        w = FFT_IN_W + s + 1
        for blk in range(0, 64, 2 * d):
            for i in range(d):
                a, b = blk + i, blk + i + d
                sr, si = r[a] + r[b], m[a] + m[b]
                dr, di = r[a] - r[b], m[a] - m[b]
                if s < 5 and i != 0:
                    wr, wi = TW[s][i]
                    dr, di = rshr(dr * wr - di * wi, 14), rshr(dr * wi + di * wr, 14)
                r[a], m[a] = chk(sr, w, "fft"), chk(si, w, "fft")
                r[b], m[b] = chk(dr, w, "fft"), chk(di, w, "fft")
    out = [None] * 64
    for p in range(64):                         # position p holds bin bitrev(p)
        out[bitrev6(p)] = (r[p], m[p])
    return out


# ---- interleaver tables -----------------------------------------------------------------------------
def deinterleave_table(nbpsc):
    """for coded bit k of a symbol (in the order the code produced them): the subcarrier d (0..47,
    data subcarriers in increasing frequency) and the bit b within it that carried it"""
    ncbps = 48 * nbpsc
    s = max(nbpsc // 2, 1)
    tab = []
    for k in range(ncbps):
        i = (ncbps // 16) * (k % 16) + k // 16
        j = s * (i // s) + (i + ncbps - (16 * i) // ncbps) % s
        tab.append((j // nbpsc, j % nbpsc))
    return tab


DEINT = {n: deinterleave_table(n) for n in (1, 2, 4, 6)}

# depuncturing: per coded soft value in a period, which (step offset, branch) it fills
PUNCT = {(1, 2): (1, [(0, 0), (0, 1)]),                 # (steps per period, [(step, A=0/B=1)...])
         (2, 3): (2, [(0, 0), (0, 1), (1, 0)]),
         (3, 4): (3, [(0, 0), (0, 1), (1, 0), (2, 1)])}

# demapper thresholds: Q15 constants times the per-subcarrier |H|^2
K16 = round(32768 * 2 / math.sqrt(10))          # 16-QAM decision distance (2/sqrt(10))
K64 = round(32768 * 2 / math.sqrt(42))          # 64-QAM unit distance (2/sqrt(42))
SOFT_SH = {1: 9, 2: 9, 4: 8, 6: 7}              # final shift by bits per subcarrier
ZS_W = 18                                       # equalised values after the packet's shift


SOFT_MAX = (1 << (SOFT_W - 1)) - 1             # 31: symmetric, -32 is never used


def soft6(v, sh):
    return max(-SOFT_MAX, min(SOFT_MAX, rshr(v, sh)))


def demap(zr, zi, a16, a64, nbpsc):
    """one subcarrier: z = rotated Y conj(H) (shifted), a16/a64 = thresholds -> soft bits b0..,
    positive = bit 1"""
    def axis(v, n):
        if n == 1:
            return [v]
        if n == 2:
            return [v, a16 - abs(v)]
        return [v, 2 * a64 - abs(v), a64 - abs(abs(v) - 2 * a64)]
    if nbpsc == 1:
        s = [zr]
    elif nbpsc == 2:
        s = [zr, zi]
    elif nbpsc == 4:
        s = axis(zr, 2) + axis(zi, 2)
    else:
        s = axis(zr, 3) + axis(zi, 3)
    return [soft6(v, SOFT_SH[nbpsc]) for v in s]


# ---- Viterbi ----------------------------------------------------------------------------------------
G0, G1 = 0o133, 0o171


def _branch_bits():
    """for new state ns (6 bits, newest input in bit 5) and the dropped bit b: the coded bits
    (A, B) of the step from old state ((ns & 31) << 1) | b"""
    tab = {}
    for ns in range(64):
        for b in range(2):
            w = (ns << 1) | b                    # 7 bits: input (bit 6) .. oldest (bit 0)
            tab[ns, b] = (bin(w & G0).count("1") & 1, bin(w & G1).count("1") & 1)
    return tab


BR = _branch_bits()
PM_INIT = -256


class Viterbi:
    """the hardware's decoder: one ACS step per (sa, sb) pair, a sliding traceback from state 0
    every TB_B steps (TB_D steps of training, then TB_B bits out), a final traceback from state 0
    at step T (the tail bits leave the encoder there)"""

    def __init__(self, T):
        self.T = T
        self.pm = [PM_INIT] * 64
        self.pm[0] = 0
        self.dec = []                            # dec[t][ns] = surviving b
        self.bits = [None] * T
        self.done_to = 0                         # bits [0, done_to) are out

    def step(self, sa, sb):
        if len(self.dec) >= self.T:
            return
        npm, dec = [0] * 64, [0] * 64
        for ns in range(64):
            cand = []
            for b in range(2):
                a_, b_ = BR[ns, b]
                bm = (sa if a_ else -sa) + (sb if b_ else -sb)
                cand.append(wrap(self.pm[((ns & 31) << 1) | b] + bm, PM_W))
            diff = wrap(cand[0] - cand[1], PM_W)
            dec[ns] = 0 if diff >= 0 else 1
            npm[ns] = cand[dec[ns]]
        self.pm = npm
        self.dec.append(dec)
        t = len(self.dec)
        if t >= TB_D + TB_B and (t - TB_D) % TB_B == 0 and t < self.T:
            self._traceback(t, TB_D, t - TB_D - TB_B)
        if t == self.T:
            self._traceback(t, 0, self.done_to)

    def _traceback(self, t, train, lo):
        s = 0
        for tt in range(t, lo, -1):              # state s = state after step tt - 1
            if tt <= t - train:
                self.bits[tt - 1] = s >> 5
            s = ((s & 31) << 1) | self.dec[tt - 1][s]
        self.done_to = t - train


# ---- the receiver -------------------------------------------------------------------------------------
ST_OK, ST_FCS, ST_SIGNAL = 0, 1, 2


@dataclass
class Report:
    start: int          # absolute index of the sample where the best long training match ended
    status: int         # ST_OK, ST_FCS (CRC-32 wrong), ST_SIGNAL (SIGNAL field invalid)
    rate: int           # Mbit/s (0 when the SIGNAL field was bad)
    length: int         # PSDU octets (0 when the SIGNAL field was bad)
    cfo: int            # the CFO correction, 2^-24 turn per sample (signed 24 bits)
    psdu: bytes = b""
    signal: int = 0     # the 24 decoded SIGNAL bits (bit i = transmitted bit i)
    dbg: dict = field(default_factory=dict, repr=False)


def cfo_hz(cfo24):
    """the report's CFO field in Hz (the offset the receiver removed)"""
    return cfo24 / (1 << 24) * 20e6


class Front:
    """the front end's running sums, one sample at a time, exactly as wf_front computes them"""

    def __init__(self, x):
        xi = x[:, 0].astype(np.int64)
        xq = x[:, 1].astype(np.int64)
        n = len(xi)
        self.xi, self.xq, self.n = xi, xq, n

        def dl(v, d):                            # v delayed by d samples, zeros before the start
            return np.concatenate([np.zeros(d, np.int64), v[:n - d]]) if d else v

        def movsum(v, w):                        # sum of the last w values (zeros before the start)
            c = np.cumsum(v)
            return c - dl(c, w)
        i16, q16 = dl(xi, 16), dl(xq, 16)
        self.p16r = movsum(xi * i16 + xq * q16, WIN)
        self.p16i = movsum(xq * i16 - xi * q16, WIN)
        self.e = movsum(xi * xi + xq * xq, WIN)
        i64, q64 = dl(xi, 64), dl(xq, 64)
        self.p64r = movsum(xi * i64 + xq * q64, 64)
        self.p64i = movsum(xq * i64 - xi * q64, 64)
        # cross-correlation with the long training, in XC_SEG pieces of 64 / XC_SEG taps added
        # by magnitude: X_g[n] = sum over taps k of piece g of x[n-63+k] * (a_k - j b_k),
        # mx = sum_g mag(X_g). (One 64-tap sum loses its peak to a carrier offset: 230 kHz turns
        # the phase 0.74 turn over 64 samples, and the timing then landed up to 6 samples late)
        sg = xc_signs()
        xr = np.zeros(n, np.int64)
        xim = np.zeros(n, np.int64)
        self.mx = np.zeros(n, np.int64)
        tps = 64 // XC_SEG
        for g in range(XC_SEG):
            gr = np.zeros(n, np.int64)
            gi = np.zeros(n, np.int64)
            for k in range(g * tps, (g + 1) * tps):
                a, b = sg[k]
                d = 63 - k
                gr += a * dl(xi, d) + b * dl(xq, d)
                gi += a * dl(xq, d) - b * dl(xi, d)
            ax, bx = np.abs(gr), np.abs(gi)
            self.mx += np.maximum(ax, bx) + (np.minimum(ax, bx) >> 1)
            xr += gr
            xim += gi
        self.M = self.mx + dl(self.mx, 64)
        s1 = movsum(np.abs(xi) + np.abs(xq), 64)
        self.S = s1 + dl(s1, 64)
        a, b = np.abs(self.p16r), np.abs(self.p16i)
        m16 = np.maximum(a, b) + (np.minimum(a, b) >> 1)
        self.plat = (m16 * THR_DEN >= self.e * THR_NUM) & (self.e >= EMIN)
        self.low = (m16 * END_DEN < self.e * END_NUM) | (self.e < EMIN)
        self.e64 = movsum(xi * xi + xq * xq, 64)
        a, b = np.abs(self.p64r), np.abs(self.p64i)
        m64 = np.maximum(a, b) + (np.minimum(a, b) >> 1)
        self.rep = (m64 * R64_DEN >= self.e64 * R64_NUM) & (self.e64 >= 2 * EMIN)
        # widths the RTL gives these
        for v, w, nm in ((self.p16r, 22, "p16r"), (self.p16i, 22, "p16i"), (self.e, 23, "e"),
                         (self.p64r, 23, "p64r"), (self.p64i, 23, "p64i"), (xr, 16, "xr"), (xim, 16, "xi")):
            if len(v):
                assert v.min() >= -(1 << (w - 1)) and v.max() < (1 << (w - 1)), nm
        assert not len(self.M) or self.M.max() < (1 << 17)
        assert not len(self.S) or self.S.max() < (1 << 16)

    def detect(self, n0):
        """from sample n0: the first n with DET_N plateau samples in a row ending at n, or None"""
        run = 0
        for n in range(n0, self.n):
            run = run + 1 if self.plat[n] else 0
            if run == DET_N:
                return n
        return None

    def search(self, nd):
        """after a detection at nd: (peak n, sample after the search); peak None = false alarm.
        1. wait for the short training to end: END_N samples in a row with P16 low
        2. the long training's 64-sample repetition: RUN64 samples in a row with P64 high,
           starting at a. P64 rises from 0 to full over the 64 samples after the long
           training's guard begins, so a is about half-way up and the second long training
           symbol ends about c = a + C_OFS
        3. the cross-correlation peak: the first largest M in [c - XW, c + XW]"""
        run, n, ne, a, c = 0, nd + 1, None, None, None
        best, npk = -1, None
        while n < self.n:
            if ne is None:
                run = run + 1 if self.low[n] else 0
                if run == END_N:
                    ne, run = n, 0
            elif c is None:
                if self.rep[n]:
                    if run == 0:
                        a = n
                    run += 1
                    if run == RUN64:
                        c = a + C_OFS
                else:
                    run = 0
            if c is not None and n >= c - XW:
                if int(self.M[n]) > best:
                    best, npk = int(self.M[n]), n
                if n == c + XW:
                    ok = best * XC_DEN >= int(self.S[npk]) * XC_NUM
                    return (npk if ok else None), n + 1
            if c is None and ((ne is None and n - nd >= SRCH_MAX) or (ne is not None and n - ne >= SRCH_MAX)):
                return None, n + 1
            n += 1
        return None, self.n


class Receiver:
    def __init__(self, x):
        self.x = np.asarray(x)
        self.f = Front(self.x)
        self.reports = []
        self.stats = dict(det=0, false=0, sig_bad=0, ok=0, fcs_bad=0)

    def run(self):
        n = 0
        while True:
            nd = self.f.detect(n)
            if nd is None:
                break
            self.stats["det"] += 1
            npk, nxt = self.f.search(nd)
            if npk is None:
                if nxt >= self.f.n:
                    break
                self.stats["false"] += 1
                n = nxt
                continue
            rep, end = self.packet(nd, npk)
            if rep is None:
                break                            # the stream ended inside the packet
            rep.dbg["end"] = end                 # the packet's last sample
            self.reports.append(rep)
            n = max(end + 1, nxt)                # the front end may have run past a short packet
        return self.reports

    # ---- one packet -------------------------------------------------------------------------------
    def packet(self, nd, npk):
        f = self.f
        th16 = cordic_angle(int(f.p16r[nd]), int(f.p16i[nd]))
        th64 = cordic_angle(int(f.p64r[npk - CFO_LAG]), int(f.p64i[npk - CFO_LAG]))
        cfo = wrap(16 * th16 + 4 * wrap(th64 - 4 * th16, 16), 24)    # 2^-24 turn per sample
        s0 = npk - 127 - BACKOFF                 # first sample of the first long training window
        dbg = dict(nd=nd, th16=th16, th64=th64, s0=s0)

        def window(start):
            if start + 64 > f.n:
                return None
            yr, yi = [], []
            for m in range(start, start + 64):
                ph = (-cfo * (m - s0)) & 0xFFFFFF
                c, s = COS[trig_index24(ph)], SIN[trig_index24(ph)]
                xr, xi = int(f.xi[m]), int(f.xq[m])
                yr.append(rshr(xr * c - xi * s, 7))
                yi.append(rshr(xr * s + xi * c, 7))
            Y = fft64(yr, yi)
            return {k: (sat(rshr(Y[k % 64][0], 3), 16), sat(rshr(Y[k % 64][1], 3), 16)) for k in USED}

        y1, y2 = window(s0), window(s0 + 64)
        if y1 is None or y2 is None:
            return None, None
        H = {}
        for k, lv in zip(range(-26, 27), LTS_F):
            if lv:
                H[k] = ((y1[k][0] + y2[k][0]) * lv >> 1, (y1[k][1] + y2[k][1]) * lv >> 1)
        A = {k: H[k][0] ** 2 + H[k][1] ** 2 for k in USED}
        asum = sum(A.values()) >> 6
        p = asum.bit_length() - 1 if asum > 0 else 0
        r_sh = max(p - 12, 0)
        dbg.update(H=H, r=r_sh, y1=y1, y2=y2)
        pol = polarity()

        def rot(zr, zi, ph):
            """z times exp(j 2 pi ph / 2^24), Q11 table, rounded"""
            idx = trig_index24(ph & 0xFFFFFF)
            c, s = COS[idx], SIN[idx]
            return rshr(zr * c - zi * s, 11), rshr(zr * s + zi * c, 11)

        def symbol(start, n, nbpsc, r):
            """soft bits of one OFDM symbol (list of 48 lists of nbpsc, in subcarrier order) and
            the CORDIC angle of the pilots' phase slope. r: residual drift (samples, SCO_F
            fraction bits); subcarrier k is turned by 2 pi k r / 64 (4 k r in 2^-24 turn)"""
            Y = window(start)
            if Y is None:
                return None, None
            Z = {}
            for k in USED:
                yr, yi = Y[k]
                hr, hi = H[k]
                zr, zi = yr * hr + yi * hi, yi * hr - yr * hi
                Z[k] = (sat(zr >> r_sh, ZS_W), sat(zi >> r_sh, ZS_W))
            P = {}
            pr = pi_ = 0
            for k, b in zip(PILOTS, PILOT_BASE):
                sg = b * pol[n % 127]
                vr, vi = rot(Z[k][0], Z[k][1], 4 * k * r)
                P[k] = (sg * vr, sg * vi)
                pr += sg * vr
                pi_ += sg * vi
            th = cordic_angle(pr, pi_)
            q = {k: (sat(v[0] >> PQ_SH, PQ_W), sat(v[1] >> PQ_SH, PQ_W)) for k, v in P.items()}
            cr = ci = 0
            for kp, km in ((21, -21), (7, -7)):           # q(k) conj(q(-k)): angle -2 pi 2k e / 64
                cr += q[kp][0] * q[km][0] + q[kp][1] * q[km][1]
                ci += q[kp][1] * q[km][0] - q[kp][0] * q[km][1]
            slope = cordic_angle(cr, ci)
            out = []
            for k in DATA:
                zr, zi = Z[k]
                rr, ri = rot(zr, zi, -(th << 8) + 4 * k * r)
                a = min(A[k] >> r_sh, (1 << ZS_W) - 1)
                out.append(demap(rr, ri, (a * K16) >> 15, (a * K64) >> 15, nbpsc))
            return out, slope

        class Sco:
            """the drift tracker: symbol w's window starts slip(w) = S[w - 2] samples late"""
            def __init__(self):
                self.D = self.R = 0
                self.S = []                              # S[n]: decided after symbol n

            def slip(self, w):
                return self.S[w - 2] if w >= 2 else 0

            def resid(self, w):
                return self.D - (self.slip(w) << SCO_F)

            def update(self, slope):
                e = -(slope << 1)                        # ~ the residual drift, SCO_F fraction bits
                self.D = max(-D_LIM, min(D_LIM, self.D + self.R + (e >> SCO_KP)))
                self.R = max(-R_LIM, min(R_LIM, self.R + (e >> SCO_KI)))
                tgt = (self.D + self.R + (1 << (SCO_F - 1))) >> SCO_F
                prev = self.S[-1] if self.S else 0
                nxt = prev + (1 if tgt > prev else -1 if tgt < prev else 0)
                self.S.append(max(-SMAX, min(SMAX, nxt)))

        def decode(softs, nbpsc, kn, T):
            """softs: per symbol 48 x nbpsc soft bits -> T decoded bits"""
            steps, pat = PUNCT[kn]
            v = Viterbi(T)
            tab = DEINT[nbpsc]
            pend = []
            for sym in softs:
                for k in range(48 * nbpsc):
                    d, b = tab[k]
                    pend.append(sym[d][b])
            # walk the coded stream period by period, filling (sa, sb) pairs with erasures
            i = 0
            while i + len(pat) <= len(pend) and len(v.dec) < T:
                pairs = [[0, 0] for _ in range(steps)]
                for (st, br), sv in zip(pat, pend[i:i + len(pat)]):
                    pairs[st][br] = sv
                for sa, sb in pairs:
                    v.step(sa, sb)
                i += len(pat)
            return v.bits

        # SIGNAL
        sco = Sco()
        sig_soft, slope = symbol(s0 + 144, 0, 1, 0)
        if sig_soft is None:
            return None, None
        dbg["softs"] = [sig_soft]
        sb = decode([sig_soft], 1, (1, 2), 24)
        sig = sum(b << i for i, b in enumerate(sb))
        code = sig & 15
        length = (sig >> 5) & 0xFFF
        par_ok = bin(sig & 0x3FFFF).count("1") % 2 == 0
        sig_end = s0 + BACKOFF + 127 + 80
        if not (par_ok and code in RATE_TABLE and not (sig >> 4) & 1 and length >= 1):
            self.stats["sig_bad"] += 1
            return Report(npk, ST_SIGNAL, 0, 0, cfo, signal=sig, dbg=dbg), sig_end
        mbps, nbpsc, kk, nn = RATE_TABLE[code]
        ndbps = 48 * nbpsc * kk // nn
        T = 16 + 8 * length + 6
        nsym = -(-T // ndbps)
        sco.update(slope)
        softs = []
        for i in range(nsym):
            w = i + 1
            s, slope = symbol(s0 + 144 + 80 * w + sco.slip(w), w, nbpsc, sco.resid(w))
            if s is None:
                return None, None
            sco.update(slope)
            softs.append(s)
        dbg["slips"] = list(sco.S)
        bits = decode(softs, nbpsc, (kk, nn), T)
        dbg["softs"] = [sig_soft] + softs
        # descramble: the first 7 SERVICE bits were zero, so they are the scrambler's sequence
        x = list(bits[:7])
        for t in range(7, T):
            x.append(x[t - 7] ^ x[t - 4])
        d = [b ^ s for b, s in zip(bits, x)]
        psdu = bytes(sum(d[16 + 8 * i + j] << j for j in range(8)) for i in range(length))
        ok = length >= 4 and zlib.crc32(psdu[:-4]) == int.from_bytes(psdu[-4:], "little")
        self.stats["ok" if ok else "fcs_bad"] += 1
        dbg.update(bits=bits, service=d[:16])
        return Report(npk, ST_OK if ok else ST_FCS, mbps, length, cfo, psdu, sig, dbg), \
            sig_end + 80 * nsym + SMAX


def receive(x):
    """all packets in an int8 (n, 2) I/Q stream -> list of Report"""
    return Receiver(x).run()

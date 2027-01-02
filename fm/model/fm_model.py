"""The FM receiver, bit exact: the specification the RTL (fm/rtl) is checked against sample for sample.

    band bytes (8-bit I/Q, 2.048 Msps)
      -> mix: x = 2u - 255, times exp(-j phase), 16-bit phase NCO (31.25 Hz steps), 4096-entry table
      -> HB1 /2 -> HB2 /2 -> CH /2 (the channel filter: pass +-96 kHz, stop +-128 kHz)   256 kHz complex
      -> CORDIC (16 iterations): phase and magnitude; frequency = phase difference      multiplex, 256 kHz
      -> pilot PLL (19 kHz, second order) gives cos(2 theta); pilot level, pilot SNR -> stereo blend
         L+R = mpx,  L-R = 2 mpx cos(2 theta)  -> ST4 /4 -> ST2 /2                      32 kHz
         blend, matrix, de-emphasis (50/75 us, fitted first-order IIR), x 7/16           audio L/R 16-bit
      -> RDS: mpx x exp(-j 2 pi 57/256 n) -> R8 /8 -> R2 /2                              16 kHz complex
         Costas derotator, Gardner timing (linear interpolation, 2 strobes per chip), biphase pairing,
         differential decoding, block sync (syndromes, offset words), burst correction, groups
      -> PI, PTY, TP, PS name, radiotext, clock time (two agreeing receptions before display)
    audio (stream clock) -> mono -> ASRC (32 taps x 64 phases, PI loop on the buffer fill)
      -> 48.828 kHz (board clock) -> volume -> the synthesizer's interpolating delta-sigma -> jack

Integer conventions: >> is an arithmetic (floor) shift, as Verilog's >>> on signed values.
sat(x, w): clamp to a w-bit signed range. rnd(x, s) = (x + 2^(s-1)) >> s.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fm_coefs as C  # noqa: E402

FS = 2_048_000
FS_MPX = 256_000
FS_AUD = 32_000
FS_RDS = 16_000
FS_OUT = 50_000_000 / 1024        # 48828.125 Hz: the jack's sample rate (a tick every 1024 clocks)
HZ_PER_LSB = FS_MPX / 65536       # the multiplex: 3.90625 Hz per LSB (75 kHz = 19200)
TUNE_LSB = FS / 65536             # 31.25 Hz per NCO step; 1 kHz = 32 steps

# ---- tables --------------------------------------------------------------------------------------
COS = np.round(16384 * np.cos(2 * np.pi * np.arange(4096) / 4096)).astype(np.int64)
SIN = np.round(16384 * np.sin(2 * np.pi * np.arange(4096) / 4096)).astype(np.int64)
CORDIC_N = 16
ATAN = [int(round(np.arctan(2.0 ** -i) / (2 * np.pi) * (1 << 20))) for i in range(CORDIC_N)]

FIR = dict(HB1=np.array(C.HB1), HB2=np.array(C.HB2), CH=np.array(C.CH), ST4=np.array(C.ST4),
           ST2=np.array(C.ST2), R8=np.array(C.R8), R2=np.array(C.R2))
# the chain: (name, decimation, output shift); every output is saturated to 18 bits
CHAIN_IQ = (("HB1", 2, 17), ("HB2", 2, 17), ("CH", 2, 17))
ST4_SH, ST2_SH = 15, 17           # ST4 adds 2 fraction bits to the audio
R8_SH, R2_SH = 17, 15             # R2 adds 2 fraction bits to RDS
DW = 18

# ---- pilot PLL / blend ---------------------------------------------------------------------------
D_GAIN = 267                      # L-R = -mpx x sin(2p) x 267 / 128 (p locks 90 degrees behind the sine pilot, so
                                  # -sin(2p) is the standard's sin(2 theta) subcarrier): x 2, and x 1.043 for the discriminator's
                                  # sinc (a phase difference averages the frequency over one 256 kHz sample:
                                  # 38 kHz comes out 0.964 of 1 kHz, which alone limits separation to 35 dB)
PLL_INC0 = int(round(19_000 / FS_MPX * 2 ** 32))     # 318767104
PLL_KP = 8                        # phase += pe << 8
PLL_KI = 4                        # phase += (integral of pe) >> 4
PLL_FI_MAX = 1 << 26              # integrator clamp: +-(2^22 per sample) = +-250 Hz
LI_SH, LQ_SH, PN_SH = 10, 6, 12   # pilot level, quadrature arm (3 poles), noise power averaging
PILOT_MIN = 256 << 4              # pilot level (li4 = Q4 of the in-phase arm) for "stereo": ~1.3 % pilot
SNR_ON, SNR_OFF = 64, 48          # pilot SNR (1/16 octave of power, 0.188 dB) for the stereo flag: 12 / 9 dB
BL_LO, BL_SH = 160, 3             # blend = (snr - 160) >> 3, 0..16: mono below 30 dB pilot SNR, full stereo at 54 dB
                                  # (keeps the audio SINAD above ~42 dB: evaluate.py section 1)

# ---- RDS -----------------------------------------------------------------------------------------
RDS_ST0 = 4_980_736               # 4750 strobes/s (2 per chip) at 16 kHz, Q24: 19/64
RDS_KF = 220_753                  # 2^16 x 64/19: overflow -> interpolation fraction
RDS_KPT, RDS_KIT = 11, 0            # timing loop: acc += e << 11, step += integral of e
RDS_KPC, RDS_KIC = 17, 8           # Costas: phase += e << 17, freq += e << 8
RDS_TI_MAX = 1 << 14              # timing integrator clamp: +-16384/4980736 = +-0.33 %
RDS_FC_MAX = 1 << 25              # Costas frequency clamp (+-2^25 / 2^32 x 16 kHz = +-125 Hz)
RDS_EN_SH = 7                     # biphase pairing energy averaging
RDS_LOSS = 20                     # consecutive bad blocks that lose sync
G_POLY = 0x5B9
OFF = dict(A=0x0FC, B=0x198, C=0x168, Cp=0x350, D=0x1B4)
OFF_T = (0x0FC, 0x198, 0x168, 0x350, 0x1B4)           # type codes 0 A, 1 B, 2 C, 3 C', 4 D
NEXT_T = {0: 1, 1: 2, 2: 4, 3: 4, 4: 0}

# ---- ASRC ----------------------------------------------------------------------------------------
AS_N = 2048                       # buffer (samples), the fill target, margins
AS_TARGET = 1024
AS_LOW, AS_HIGH = 32, AS_N - 64
AS_STEP0 = int(round(FS_AUD / FS_OUT * 2 ** 32))      # 0.65536 x 2^32
AS_FA_SH = 15                     # fill average (0.67 s)
AS_KP, AS_KI = 8, 11              # step += e << 8 + (integral e) >> 11, e in 1/256 samples (settles in ~4 s)
AS_I_MAX = 1 << 33                # integral clamp: 2^22 = +-1490 ppm of step
AS_FRAC = 32
ASRC_H = np.array(C.ASRC)

DEEMPH = {0: None, 1: tuple(C.DEEMPH50), 2: tuple(C.DEEMPH75)}

CFG_DEF = dict(tune_khz=0, mode=0, deemph=1, vol=8, maxb=2, centre_khz=98_000)


def sat(x, w=DW):
    lo, hi = -(1 << (w - 1)), (1 << (w - 1)) - 1
    if isinstance(x, np.ndarray):
        return np.clip(x, lo, hi)
    return lo if x < lo else hi if x > hi else x


def rnd(x, s):
    return (x + (1 << (s - 1))) >> s


def log2q(x):
    """16 x log2(x) by Mitchell's rule: 16 msb + the next 4 bits (0 for x <= 0)"""
    if x <= 0:
        return 0
    m = int(x).bit_length() - 1
    f = ((x << 4) >> m) & 15 if m >= 0 else 0
    return 16 * m + f


# ---- front end -----------------------------------------------------------------------------------
def to_iq(u8):
    u = np.asarray(u8, np.int64)
    return 2 * u[0::2] - 255, 2 * u[1::2] - 255


def mix(xi, xq, inc, ph0=0):
    n = len(xi)
    ph = (ph0 + inc * np.arange(n, dtype=np.int64)) & 0xFFFF
    idx = ph >> 4
    c, s = COS[idx], SIN[idx]
    return rnd(xi * c + xq * s, 6), rnd(xq * c - xi * s, 6)


def fir(x, name, D, sh):
    """decimating FIR: y[m] = sat(rnd(sum_j h[j] x[mD + D-1 - j], sh)), zeros before the first input"""
    h = FIR[name]
    y = np.convolve(np.asarray(x, np.int64), h)[D - 1:len(x):D]
    return sat(rnd(y, sh))


def cordic(i, q):
    """vectoring CORDIC: phase (16-bit turns) and magnitude (x 1.6468)"""
    x = np.asarray(i, np.int64).copy()
    y = np.asarray(q, np.int64).copy()
    neg = x < 0
    z = np.where(neg, 1 << 19, 0).astype(np.int64)
    x = np.where(neg, -x, x)
    y = np.where(neg, -y, y)
    for k in range(CORDIC_N):
        up = y >= 0
        xs, ys = x >> k, y >> k
        x, y, z = np.where(up, x + ys, x - ys), np.where(up, y - xs, y + xs), np.where(up, z + ATAN[k], z - ATAN[k])
    return (rnd(z, 4)) & 0xFFFF, x


def discriminate(theta):
    d = np.diff(np.concatenate([[0], theta]))
    return ((d + 32768) & 0xFFFF) - 32768


# ---- pilot PLL, stereo and RDS mixing (per 256 kHz sample) ---------------------------------------
def pll(mpx, state=None):
    """-> dict: d (L-R at 38 kHz x 2), ri, rq (RDS at 57 kHz), blend, stereo, li4, snr per sample;
    and the final state"""
    n = len(mpx)
    p, fi, li, q1, q2, q3, pna, st = (0,) * 8 if state is None else state
    d = np.empty(n, np.int64)
    bl = np.empty(n, np.int64)
    stf = np.empty(n, np.int64)
    lis = np.empty(n, np.int64)
    snrs = np.empty(n, np.int64)
    COSl, SINl = COS.tolist(), SIN.tolist()
    mp = [int(v) for v in mpx]
    M32 = 0xFFFFFFFF
    for k in range(n):
        m = mp[k]
        i1 = p >> 20
        i2 = ((p << 1) & M32) >> 20
        pe = -(m * SINl[i1]) >> 14
        pi_ = (m * COSl[i1]) >> 14
        d[k] = (-(m * SINl[i2]) * D_GAIN) >> 21
        p = (p + PLL_INC0 + (fi >> PLL_KI) + (pe << PLL_KP)) & M32
        fi += pe
        fi = PLL_FI_MAX if fi > PLL_FI_MAX else -PLL_FI_MAX if fi < -PLL_FI_MAX else fi
        li += ((pi_ << 8) - li) >> LI_SH
        q1 += ((pe << 8) - q1) >> LQ_SH        # the quadrature arm: three poles (audio at 19 kHz +- 15 kHz
        q2 += (q1 - q2) >> LQ_SH               # must not count as noise)
        q3 += (q2 - q3) >> LQ_SH
        q4 = q3 >> 4
        pna += q4 * q4 - (pna >> PN_SH)        # full-precision average (no dead zone): pn = pna >> PN_SH
        pn = pna >> PN_SH
        li4 = li >> 4
        snr = 2 * log2q(li4) - log2q(pn) if li4 > 0 else -1024
        if st:
            st = 0 if (li4 < PILOT_MIN or snr < SNR_OFF) else 1
        else:
            st = 1 if (li4 >= PILOT_MIN and snr >= SNR_ON) else 0
        b = (snr - BL_LO) >> BL_SH
        b = 0 if (not st or b < 0) else 16 if b > 16 else b
        bl[k] = b
        stf[k] = st
        lis[k] = li4
        snrs[k] = snr
    return dict(d=d, blend=bl, stereo=stf, li4=lis, snr=snrs), (p, fi, li, q1, q2, q3, pna, st)


def rds_mix(mpx, n0=0):
    k = (57 * (n0 + np.arange(len(mpx), dtype=np.int64))) & 255
    c, s = COS[k << 4], SIN[k << 4]
    m = np.asarray(mpx, np.int64)
    return sat((m * c) >> 12), sat(-(m * s) >> 12)


# ---- signal quality (per 256 kHz sample) ---------------------------------------------------------
QM_SH, QV_SH, RS_SH = 8, 10, 10


def quality(mag):
    """running mean of |z| (Q4), its variance (dev^2, Q0), mean power for RSSI; -> per-sample arrays"""
    n = len(mag)
    m1, v, va, pw = 0, 0, 0, 0
    out_m, out_v, out_p = np.empty(n, np.int64), np.empty(n, np.int64), np.empty(n, np.int64)
    mg = [int(x) for x in mag]
    for k in range(n):
        a = mg[k]
        dev = (a << 4) - m1
        m1 += dev >> QM_SH
        dq = dev >> 4
        va += dq * dq - (va >> QV_SH)
        v = va >> QV_SH
        a8 = a >> 4
        pw += (a8 * a8 - pw) >> RS_SH
        out_m[k], out_v[k], out_p[k] = m1, v, pw
    return out_m, out_v, out_p


def cnr_db16(m1, v):
    """carrier-to-noise from |z| statistics: mean^2 / (2 var), in 1/16 octaves (0.188 dB)"""
    return 2 * log2q(m1 >> 4) - log2q(2 * v) if v > 0 else 16 * 40


# ---- RDS (per 16 kHz sample) ---------------------------------------------------------------------
def msb(x):
    return int(x).bit_length() - 1 if x > 0 else 0


class Rds:
    """chips, bits, blocks and groups from the 16 kHz complex baseband"""

    def __init__(self, maxb=2):
        self.maxb = maxb
        self.phi = 0          # Costas NCO phase, 32-bit
        self.fc = 0           # its frequency
        self.acc = 0          # timing NCO, 24-bit
        self.ti = 0           # timing integrator
        self.wi1 = 0          # the previous derotated sample
        self.wq1 = 0
        self.tog = 0          # next strobe: 0 on time, 1 mid
        self.yon = 0          # last on-time I
        self.ymid = 0         # last mid I
        self.amp = 0          # |I| average, Q4
        self.cprev = 0
        self.en = [0, 0]      # pairing energies, Q4
        self.kc = 0           # chip count
        self.blast = 0        # last biphase bit
        self.chips = []
        self.bits = []
        # block sync
        self.reg = 0
        self.nb = 0
        self.sync = 0
        self.prev = None      # (bit number, type) of the last valid block while searching
        self.cnt = 0
        self.exp = 0
        self.bad_run = 0
        self.grp = [0, 0, 0, 0]
        self.gst = [2, 2, 2, 2]
        self.gcp = 0
        self.blocks = []      # (type, data, status)
        self.btime = []       # the chip count at each block (time = chips / 2375)
        self.groups = []      # (A, B, C, D, statuses (4), C' flag)
        self.n_sync = 0
        self.n_loss = 0

    def step(self, zi, zq):
        M32 = 0xFFFFFFFF
        ix = self.phi >> 20
        c, s = int(COS[ix]), int(SIN[ix])
        wi = (zi * c + zq * s) >> 14
        wq = (zq * c - zi * s) >> 14
        self.phi = (self.phi + self.fc) & M32
        acc = self.acc + RDS_ST0 + (self.ti >> RDS_KIT)
        if acc >= 1 << 24:
            acc -= 1 << 24
            f = min((acc * RDS_KF) >> 24, 65535)
            yi = wi - (((wi - self.wi1) * f) >> 16)
            yq = wq - (((wq - self.wq1) * f) >> 16)
            if self.tog == 0:
                acc = self.on_time(yi, yq, acc)
            else:
                self.ymid = yi
            self.tog ^= 1
        self.acc = 0 if acc < 0 else 0xFFFFFF if acc > 0xFFFFFF else acc
        self.wi1, self.wq1 = wi, wq

    def on_time(self, yi, yq, acc):
        self.amp += ((abs(yi) << 4) - self.amp) >> 6
        sh = msb(self.amp >> 4)
        s2 = 2 * sh - 8
        g = (yi - self.yon) * self.ymid
        et = g >> s2 if s2 >= 0 else g << -s2
        et = max(-4096, min(4095, et))
        acc += et << RDS_KPT
        self.ti = max(-RDS_TI_MAX, min(RDS_TI_MAX, self.ti + et))
        s1 = sh - 8
        h = yq if yi >= 0 else -yq
        ec = h >> s1 if s1 >= 0 else h << -s1
        ec = max(-1024, min(1023, ec))
        self.phi = (self.phi + (ec << RDS_KPC)) & 0xFFFFFFFF
        self.fc = max(-RDS_FC_MAX, min(RDS_FC_MAX, self.fc + (ec << RDS_KIC)))
        self.yon = yi
        self.chip(yi)
        return acc

    def chip(self, cv):
        self.chips.append(cv)
        diff = self.cprev - cv
        par = self.kc & 1
        self.en[par] += ((abs(diff) << 4) - self.en[par]) >> RDS_EN_SH
        align = 1 if self.en[1] > self.en[0] else 0
        if par == align:
            b = 1 if diff >= 0 else 0
            self.bit(b ^ self.blast)
            self.blast = b
        self.cprev = cv
        self.kc += 1

    def bit(self, b):
        self.bits.append(b)
        self.reg = ((self.reg << 1) | b) & 0x3FFFFFF
        self.nb += 1
        if not self.sync:
            sy = syndrome(self.reg)
            if sy in OFF_T:
                t = OFF_T.index(sy)
                if self.prev is not None and self.nb - self.prev[0] == 26 and NEXT_T[self.prev[1]] == t \
                        or self.prev is not None and self.nb - self.prev[0] == 26 and self.prev[1] == 1 and t == 3:
                    self.sync = 1
                    self.n_sync += 1
                    self.bad_run = 0
                    self.cnt = 0
                    self.block(t, self.reg >> 10, 0)
                    self.exp = NEXT_T[t]
                else:
                    self.prev = (self.nb, t)
        else:
            self.cnt += 1
            if self.cnt == 26:
                self.cnt = 0
                self.check()

    def check(self):
        t = self.exp
        sy = syndrome(self.reg)
        if t == 2:
            if self.gst[1] != 2:
                t = 3 if (self.grp[1] >> 11) & 1 else 2
            elif sy == OFF_T[3]:
                t = 3
        es = sy ^ OFF_T[t]
        if es == 0:
            st, data = 0, self.reg >> 10
        else:
            e = CORR[es]
            if e and e[0] <= self.maxb:
                st, data = 1, (self.reg ^ e[1]) >> 10
            else:
                st, data = 2, self.reg >> 10
        self.bad_run = self.bad_run + 1 if st == 2 else 0
        self.block(t, data, st)
        self.exp = NEXT_T[t]
        if self.bad_run >= RDS_LOSS:
            self.sync = 0
            self.prev = None
            self.n_loss += 1

    def block(self, t, data, st):
        self.blocks.append((t, data, st))
        self.btime.append(self.kc)
        slot = (0, 1, 2, 2, 3)[t]
        if slot == 0:
            self.grp = [0, 0, 0, 0]
            self.gst = [2, 2, 2, 2]
            self.gcp = 0
        self.grp[slot] = data
        self.gst[slot] = st
        if slot == 2:
            self.gcp = 1 if t == 3 else 0
        if slot == 3:
            self.groups.append((self.grp[0], self.grp[1], self.grp[2], self.grp[3], tuple(self.gst), self.gcp))


def syndrome(r26):
    r = r26
    for k in range(25, 9, -1):
        if r >> k & 1:
            r ^= G_POLY << (k - 10)
    return r


def _corr_table(maxlen=5):
    """syndrome of a burst error -> (burst length, the 26-bit pattern); shortest burst wins"""
    t = [None] * 1024
    for ln in range(1, maxlen + 1):
        for inner in range(1 << max(ln - 2, 0)):
            pat = 1 if ln == 1 else (1 << (ln - 1)) | (inner << 1) | 1
            for pos in range(0, 27 - ln):
                e = pat << pos
                s = syndrome(e)
                if t[s] is None:
                    t[s] = (ln, e)
    return t


CORR = _corr_table()


class RdsDecoder:
    """PI, PTY, TP, TA, PS, radiotext and clock time from groups; a PS pair or RT part is shown only
    after the same value came twice in a row for its place (o = a block with status 0 or 1). PI and
    PTY/TP also need the same value twice in a row. What acts on one reception needs clean blocks
    (status 0, no correction): TA and a radiotext A/B change need a clean B, clock time clean B, C
    and D (a burst correction of a noisy block is wrong often enough to matter: guide 93)"""

    def __init__(self):
        self.pi = None
        self.pty = 0
        self.tp = 0
        self.ta = 0
        self.ps = bytearray(b" " * 8)
        self.ps_c = [None] * 4
        self.rt = bytearray(b" " * 64)
        self.rt_c = [None] * 32      # per 2-char half
        self.rt_ab = None
        self.ct = None               # (mjd, h, m, off)
        self.pi_c = None             # the last PI received (shown once it comes twice)
        self.bt_c = None             # the last (TP, PTY) received

    def group(self, g):
        a, b, c, d, st, cp = g
        ok = [s != 2 for s in st]
        clean = [s == 0 for s in st]
        v = a if ok[0] else c if (cp and ok[2]) else None
        if v is not None:
            if self.pi_c == v:
                self.pi = v
            self.pi_c = v
        if not ok[1]:
            return
        gt, ver = b >> 12, (b >> 11) & 1
        bt = (b >> 5) & 63
        if self.bt_c == bt:
            self.tp, self.pty = bt >> 5, bt & 31
        self.bt_c = bt
        if gt == 0 and ok[3]:
            if clean[1]:
                self.ta = (b >> 4) & 1
            seg = b & 3
            v = d
            if self.ps_c[seg] == v:
                self.ps[2 * seg] = v >> 8
                self.ps[2 * seg + 1] = v & 255
            self.ps_c[seg] = v
        elif gt == 2:
            ab = (b >> 4) & 1
            if self.rt_ab is not None and ab != self.rt_ab and not clean[1]:
                return                   # a change of text on a corrected B: wait for a clean one
            if self.rt_ab is not None and ab != self.rt_ab:
                self.rt = bytearray(b" " * 64)
                self.rt_c = [None] * 32
            self.rt_ab = ab
            seg = b & 15
            parts = ((2 * seg, c, ok[2]), (2 * seg + 1, d, ok[3])) if ver == 0 else ((seg, d, ok[3]),)
            for h, v, o in parts:
                if not o:
                    continue
                if self.rt_c[h] == v:
                    self.rt[2 * h] = v >> 8
                    self.rt[2 * h + 1] = v & 255
                self.rt_c[h] = v
        elif gt == 4 and ver == 0 and clean[1] and clean[2] and clean[3]:
            mjd = ((b & 3) << 15) | (c >> 1)
            hh = ((c & 1) << 4) | (d >> 12)
            mm = (d >> 6) & 63
            off = d & 31
            self.ct = (mjd, hh, mm, -off if (d >> 5) & 1 else off)

    def rt_text(self):
        t = bytes(self.rt)
        k = t.find(b"\r")
        return (t[:k] if k >= 0 else t).decode("latin-1").rstrip()

    def ps_text(self):
        return bytes(self.ps).decode("latin-1")


# ---- the whole receive chain ----------------------------------------------------------------------
def receive(u8, cfg=None, keep=False):
    """everything from the band bytes to audio and RDS groups (batch). Returns a dict."""
    c = dict(CFG_DEF, **(cfg or {}))
    xi, xq = to_iq(u8)
    inc = (c["tune_khz"] * 32) & 0xFFFF
    yi, yq = mix(xi, xq, inc)
    r = {}
    for name, D, sh in CHAIN_IQ:
        yi, yq = fir(yi, name, D, sh), fir(yq, name, D, sh)
        if keep:
            r[name] = (yi, yq)
    theta, mag = cordic(yi, yq)
    mpx = discriminate(theta)
    p, _ = pll(mpx)
    s64 = fir(mpx, "ST4", 4, ST4_SH)
    d64 = fir(p["d"], "ST4", 4, ST4_SH)
    s32 = fir(s64, "ST2", 2, ST2_SH)
    d32 = fir(d64, "ST2", 2, ST2_SH)
    n32 = len(s32)
    blend = p["blend"][8 * np.arange(n32) + 7]
    if c["mode"] == 1:
        blend = blend * 0
    elif c["mode"] == 2:
        blend = blend * 0 + 16
    L, R = audio(s32, d32, blend, c["deemph"])
    ri, rq = rds_mix(mpx)
    zi = fir(fir(ri, "R8", 8, R8_SH), "R2", 2, R2_SH)
    zq = fir(fir(rq, "R8", 8, R8_SH), "R2", 2, R2_SH)
    rd = Rds(c["maxb"])
    for a, b in zip(zi.tolist(), zq.tolist()):
        rd.step(a, b)
    dec = RdsDecoder()
    for g in rd.groups:
        dec.group(g)
    qm, qv, qp = quality(mag)
    r.update(mpx=mpx, mag=mag, pll=p, s32=s32, d32=d32, blend=blend, L=L, R=R, zi=zi, zq=zq, rds=rd, dec=dec,
             qm=qm, qv=qv, qp=qp)
    if keep:
        r.update(mixed=mix(xi, xq, inc), theta=theta, ri=ri, rq=rq, s64=s64, d64=d64)
    return r


def audio(s32, d32, blend, deemph):
    """blend, matrix, de-emphasis, output scaling -> 16-bit L, R"""
    dd = (np.asarray(d32, np.int64) * blend) >> 4
    Lm = np.asarray(s32, np.int64) + dd
    Rm = np.asarray(s32, np.int64) - dd
    co = DEEMPH[deemph]
    out = []
    for x in (Lm, Rm):
        if co is None:
            y = x
        else:
            b0, b1, a1 = co
            y = np.empty(len(x), np.int64)
            x1 = y1 = 0
            xl = x.tolist()
            for k in range(len(xl)):
                v = (b0 * xl[k] + b1 * x1 - a1 * y1 + 32768) >> 16
                x1, y1 = xl[k], v
                y[k] = v
        out.append(sat((y * 7 + 8) >> 4, 16))
    return out[0], out[1]


# ---- ASRC: stream-clock audio -> board-clock jack samples ------------------------------------------
class Asrc:
    """events: write(sample) at the stream's pace, tick() at 48.828 kHz. In a clock with both, the tick
    goes first (it sees the fill before the write)."""

    def __init__(self):
        self.buf = [0] * AS_N
        self.w = 0            # samples written (mod 2^16)
        self.primed = 0       # TARGET + 32 written since reset (the RTL's buffer RAM isn't cleared)
        self.n = 0            # newest sample used (mod 2^16)
        self.mu = 0           # fraction, 32 bits
        self.run = 0
        self.faa = 0          # fill average, Q8 x 2^AS_FA_SH
        self.integ = 0
        self.step = AS_STEP0
        self.n_resync = 0
        self.n_under = 0

    def write(self, v):
        self.buf[self.w & (AS_N - 1)] = int(v)
        if self.w >= AS_TARGET + 31:
            self.primed = 1
        self.w = (self.w + 1) & 0xFFFF

    def fill(self):
        return (self.w - 1 - self.n) & 0xFFFF

    def tick(self):
        """-> the jack sample (16-bit)"""
        f = self.fill()
        if f >= 0x8000:
            f -= 0x10000
        if not self.run:
            if f >= AS_TARGET and self.primed:
                self.run = 1
                self.n = (self.w - 1 - AS_TARGET) & 0xFFFF
                self.mu = 0
                self.faa = AS_TARGET << (8 + AS_FA_SH)
                self.n_resync += 1
            return 0
        if f < AS_LOW or f > AS_HIGH:
            self.run = 0
            self.n_under += 1
            return 0
        # the output
        ph = self.mu >> 26
        fr = (self.mu >> 16) & 1023
        acc = 0
        for k in range(32):
            j = 64 * k + ph
            h0, h1 = int(ASRC_H[j]), int(ASRC_H[j + 1])
            cf = h0 + (((h1 - h0) * fr) >> 10)
            acc += cf * self.buf[(self.n - k) & (AS_N - 1)]
        y = sat((acc + 32768) >> 16, 16)
        # the rate loop: fill in 1/256 samples (the fraction counts as consumed)
        fq = (f << 8) - (self.mu >> 24)
        self.faa += fq - (self.faa >> AS_FA_SH)          # full precision: no dead zone
        e = (self.faa >> AS_FA_SH) - (AS_TARGET << 8)
        self.integ = max(-AS_I_MAX, min(AS_I_MAX, self.integ + e))
        self.step = AS_STEP0 + (e << AS_KP) + (self.integ >> AS_KI)
        t = self.mu + self.step
        self.n = (self.n + (t >> 32)) & 0xFFFF
        self.mu = t & 0xFFFFFFFF
        return y


def asrc_run(mono, r_in, secs=None, jitter=0, seed=1, block=8):
    """feed mono at r_in Hz (the stream clock) in blocks of `block` samples, optionally with arrival
    jitter (samples), while the jack ticks at FS_OUT -> (out, steps, fills)"""
    rng = np.random.default_rng(seed)
    a = Asrc()
    n_out = int((len(mono) / r_in if secs is None else secs) * FS_OUT)
    t_in = (np.arange(0, len(mono), block) + block) / r_in
    if jitter:
        t_in = t_in + rng.uniform(0, jitter / r_in, len(t_in))
        t_in = np.maximum.accumulate(t_in)
    out, steps, fills = np.zeros(n_out, np.int64), np.zeros(n_out, np.int64), np.zeros(n_out, np.int64)
    bi = 0
    for k in range(n_out):
        t = k / FS_OUT
        out[k] = a.tick()
        steps[k] = a.step
        fills[k] = a.fill()
        while bi < len(t_in) and t_in[bi] <= t:
            for v in mono[bi * block:(bi + 1) * block]:
                a.write(v)
            bi += 1
    return out, steps, fills, a

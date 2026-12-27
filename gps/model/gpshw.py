"""Bit-exact model of the receiver's hardware (gps/rtl): the acquisition engine, the tracking
channels and the loop engine that closes their loops. The RTL must match this sample for
sample: same correlator sums, same navigation-bit records, same measurement latches.

Numbers (all integers, as in the RTL):
  input sample     I, Q in {-3, -1, +1, +3}
  carrier NCO      32-bit phase, top 3 bits pick a cos/sin pair from CAR_COS/CAR_SIN;
                   word = f * 2^32 / fs (signed)
  code NCO         chip index 0..1022 + 32-bit fraction; word = chips/sample * 2^32
  correlators      early/prompt/late, half a chip either side, 16-bit sums over one code
                   period (an "epoch", ~1 ms)
  loop engine      per epoch: Costas PLL (atan), FLL (cross/dot atan), DLL (normalized
                   early-minus-late envelope), all with one 16-step CORDIC; FLL-assisted
                   2nd-order PLL, carrier-aided 1st-order DLL; bit sync by a histogram of
                   prompt sign changes; 20 ms bit sums out to a FIFO
Every new NCO word computed from epoch n's sums takes effect at the end of epoch n+1, so
the result doesn't depend on how long the shared loop engine takes.
"""
import math
import numpy as np

try:
    from numba import njit
except ImportError:                      # pragma: no cover - slow but works
    def njit(*a, **k):
        if a and callable(a[0]):
            return a[0]
        return lambda f: f

import gpslib as g

FS = 2.048e6
SPMS = 2048
NCH = 12                                  # tracking channels
LANES = 128                               # acquisition correlators (code delays per pass)
SNAP_MS = 16                              # acquisition snapshot, ms
CAR_COS = np.array([2, 1, -1, -2, -2, -1, 1, 2], dtype=np.int64)
CAR_SIN = np.array([1, 2, 2, 1, -1, -2, -2, -1], dtype=np.int64)
FCODE0 = 2145386496                       # 1.023 MHz / 2.048 MHz * 2^32, exactly
HZ = 2.0 ** 32 / FS                       # NCO word per Hz
CORDIC_N = 16
ATAN = np.array([int(round(math.atan(2.0 ** -i) / (2 * math.pi) * 65536)) for i in range(CORDIC_N)],
                dtype=np.int64)
KA = int(round(2 ** 27 / 1540.0))         # carrier aiding: code Doppler = carrier Doppler / 1540
REC_W = 4                                 # nav record: ch, E, SI, SQ
NMW = 4                                   # measurement latch words per channel: active, chip, frac16, ecount

CODES = np.zeros((33, g.CODE_LEN), dtype=np.int64)
for _p in range(1, 33):
    CODES[_p] = g.ca_code(_p)


def wordhz(f):
    """carrier NCO word for f Hz (signed 32-bit)."""
    w = int(round(f * HZ))
    return ((w + (1 << 31)) & 0xFFFFFFFF) - (1 << 31)


# ---------------------------------------------------------------- loop gains
def loop_gains(bn_pll, bn_fll, bn_dll, t_pll=1e-3):
    """Integer gains for the loop engine from loop noise bandwidths (Hz):
    (KP1, SP1, KP2, SP2, KF1, SF1, KC, SC). Each K is 18-bit signed; S a shift.
    t_pll is how often the carrier loop updates: 1 ms, or 20 ms in the bit loop."""
    t = t_pll
    wn = bn_pll / 0.53                                     # 2nd order, damping 0.707
    def kfit(x, left=True):
        # x = K << S (left) or x = K >> S (right), K within 18-bit signed
        s = 0
        if left:
            while abs(x) / (1 << s) > 131071:
                s += 1
            return int(round(x / (1 << s))), s
        while abs(x) * (1 << (s + 1)) <= 131071 and s < 31:
            s += 1
        return int(round(x * (1 << s))), s
    # w (48-bit, word << 16) += e16 * wn^2 T * HZ           [e16: 65536 = one cycle]
    kp1, sp1 = kfit(wn * wn * t * HZ)
    # word += (e16 * 2 zeta wn * HZ) >> 16  ->  (e16 * KP2) << SP2 >> 16
    kp2, sp2 = kfit(2 * 0.7071 * wn * HZ)
    # FLL, 1st order in frequency: w += e16_f * (4 Bn_f) * HZ
    kf1, sf1 = kfit(4.0 * bn_fll * HZ)
    # DLL, 1st order: fcode += q * (4 Bn_d) * HZ / 2^15 with q = 2^15 * chips of error
    kc, sc = kfit(4.0 * bn_dll * HZ / 32768.0, left=False)
    return (kp1, sp1, kp2, sp2, kf1, sf1, kc, sc)


PULL_GAINS = loop_gains(25.0, 10.0, 2.0)
TRACK_GAINS = loop_gains(15.0, 2.0, 0.5)
# after bit sync: the carrier loop on the 20 ms bit sums, PLL only (no 1 ms FLL noise)
BIT_GAINS = loop_gains(5.0, 0.0, 0.5, t_pll=0.02)
BIT_EN = 1
PULL_MS = 300
SYNC_TH = 12


class Params:
    """Global loop engine settings (the CSRs the firmware writes once)."""
    def __init__(self, ifw=0, pull=PULL_GAINS, track=TRACK_GAINS, pull_ms=PULL_MS,
                 sync_th=SYNC_TH, fcode0=FCODE0, ka=KA, meas_n=2048000, bit=BIT_GAINS,
                 bit_en=BIT_EN):
        self.ifw, self.pull, self.track = ifw, pull, track
        self.bit, self.bit_en = bit, bit_en
        self.pull_ms, self.sync_th, self.fcode0, self.ka, self.meas_n = pull_ms, sync_th, fcode0, ka, meas_n

    def array(self):
        return np.array([self.ifw, *self.pull, *self.track, self.pull_ms, self.sync_th,
                         self.fcode0, self.ka, self.meas_n, *self.bit, self.bit_en], dtype=np.int64)


# ---------------------------------------------------------------- arithmetic helpers
@njit(cache=True)
def wrap(x, bits):
    m = np.int64(1) << (bits - 1)
    return ((x + m) & ((m << 1) - 1)) - m


@njit(cache=True)
def cordic(x, y):
    """Vectoring CORDIC, x >= 0: (angle in 1/65536 cycles, magnitude * 1.6468)."""
    if x == 0 and y == 0:
        return 0, 0
    z = 0
    for i in range(CORDIC_N):
        if y >= 0:
            x, y, z = x + (y >> i), y - (x >> i), z + ATAN[i]
        else:
            x, y, z = x - (y >> i), y + (x >> i), z - ATAN[i]
    return z, x


@njit(cache=True)
def ediv(e, l):
    """(e - l) / (e + l) * 2^14, rounded toward zero; 0 when both are 0."""
    num = e - l
    den = e + l
    if den == 0:
        return 0
    neg = num < 0
    r = -num if neg else num
    q = 0
    for _ in range(15):
        q <<= 1
        if r >= den:
            q |= 1
            r -= den
        r <<= 1
    return -q if neg else q


# ---------------------------------------------------------------- acquisition
def acq_wipe(si, sq, fcw):
    """Carrier wipe-off of a snapshot with the NCO starting at phase 0: (I', Q')."""
    n = np.arange(si.size, dtype=np.int64)
    idx = ((n * (fcw & 0xFFFFFFFF)) & 0xFFFFFFFF) >> 29
    c, s = CAR_COS[idx], CAR_SIN[idx]
    i = si.astype(np.int64)
    q = sq.astype(np.int64)
    return i * c + q * s, q * c - i * s


def acq_ref(prn):
    m = np.arange(SPMS, dtype=np.int64)
    return CODES[prn][(m * 1023) >> 11]


def acq_search(si, sq, prn, k_ms, fstart, fstep, nbins, dstart, nblocks, lanes=LANES):
    """What the acquisition engine reports: (peak, peak delay, peak bin, sum of all cells).
    Cells are S(d, b) = sum over the k_ms milliseconds of (I^2 + Q^2) >> 4, I and Q being the
    correlation of the wiped snapshot with the reference code delayed by d samples."""
    ref = acq_ref(prn).astype(np.float64)
    rf = np.conj(np.fft.fft(ref))
    delays = (dstart + np.arange(nblocks * lanes)) % SPMS
    peak, pd, pb, tot = -1, 0, 0, 0
    for b in range(nbins):
        fcw = wrap_py(fstart + b * fstep, 32)
        wi, wq = acq_wipe(si[:k_ms * SPMS], sq[:k_ms * SPMS], fcw)
        cell = np.zeros(SPMS, dtype=np.int64)
        for k in range(k_ms):
            seg = slice(k * SPMS, (k + 1) * SPMS)
            ci = np.rint(np.fft.ifft(np.fft.fft(wi[seg]) * rf).real).astype(np.int64)
            cq = np.rint(np.fft.ifft(np.fft.fft(wq[seg]) * rf).real).astype(np.int64)
            cell += (ci * ci + cq * cq) >> 4
        v = cell[delays]
        tot += int(v.sum())
        j = int(np.argmax(v))
        if v[j] > peak:
            peak, pd, pb = int(v[j]), int(delays[j]), b
    return peak, pd, pb, tot


def wrap_py(x, bits):
    m = 1 << (bits - 1)
    return ((x + m) & ((m << 1) - 1)) - m


# ---------------------------------------------------------------- tracking
class Track:
    """Channel + loop engine state; run(I, Q, upto) advances the model to a sample count."""
    def __init__(self, params, nch=NCH):
        self.p = params.array()
        self.nch = nch
        self.ch = np.zeros((nch, 12), dtype=np.int64)       # see CH_* below
        self.acc = np.zeros((nch, 6), dtype=np.int64)
        self.eng = np.zeros((nch, 12), dtype=np.int64)      # see EN_* below
        self.hist = np.zeros((nch, 20), dtype=np.int64)
        self.n = 0                                           # samples consumed
        self.meas_next = np.zeros(1, dtype=np.int64)
        self.meas_next[0] = params.meas_n
        self.cmds = []                                       # pending (sample, kind, ch, prn, p0, fcw, fcode)
        self.dbg = np.zeros((1, 9), dtype=np.int64)          # debug: set_debug(ch, n) records epochs

    def set_debug(self, ch, n):
        self.dbg = np.zeros((n + 1, 9), dtype=np.int64)
        self.dbg[0, 0] = ch

    def start(self, ch, prn, at, p0, fcw, fcode):
        self.cmds.append((at, 1, ch, prn, p0, fcw, fcode))

    def stop(self, ch, at):
        self.cmds.append((at, 2, ch, 0, 0, 0, 0))

    def run(self, si, sq, upto, base=0):
        """Consume samples self.n .. upto-1 (si/sq index = sample - base). Returns
        (records [ch, E, SI, SQ], measurement latches [sample, then NMW words per channel])."""
        self.cmds.sort()
        cm = np.array([c for c in self.cmds], dtype=np.int64).reshape(-1, 7)
        rec = np.zeros((4096 + (upto - self.n) // 4000 * self.nch, REC_W), dtype=np.int64)
        meas = np.zeros(((upto - self.n) // max(1, int(self.p[21])) + 2, 1 + NMW * self.nch), dtype=np.int64)
        nrec, nmeas, used = _run(si, sq, base, self.n, upto, self.ch, self.acc, self.eng, self.hist,
                                 self.p, cm, CODES, rec, meas, self.meas_next, self.dbg)
        self.cmds = self.cmds[used:]
        self.n = upto
        return rec[:nrec], meas[:nmeas]


# channel state columns
CH_ACTIVE, CH_WAIT, CH_PRN, CH_C, CH_F, CH_FCODE, CH_FCODENX, CH_TH, CH_FCW, CH_FCWNX, CH_EC, CH_FIRST = range(12)
# engine state columns
EN_W, EN_IPP, EN_QPP, EN_MSC, EN_SYNC, EN_BPH, EN_SI, EN_SQ, EN_NB, EN_PULLED, EN_EPH = range(11)


@njit(cache=True)
def engine(k, d, first, ecount, eng, hist, p, ch, rec, nrec, dbg):
    """One loop update for channel k from its epoch sums d = (IE, QE, IP, QP, IL, QL)."""
    ie, qe, ip, qp, il, ql = d[0], d[1], d[2], d[3], d[4], d[5]
    ifw = p[0]
    pulled = eng[k, EN_PULLED]
    msc = eng[k, EN_MSC]
    # bit loop: after bit sync the carrier loop updates once per bit, from the bit's sums
    bitmode = eng[k, EN_SYNC] != 0 and p[30] != 0
    boundary = bitmode and msc == eng[k, EN_BPH] and eng[k, EN_NB] == 20
    g0 = 22 if bitmode else (9 if pulled else 1)              # gain set: bit, track or pull
    kp1, sp1, kp2, sp2, kf1, sf1, kc, sc = p[g0], p[g0 + 1], p[g0 + 2], p[g0 + 3], p[g0 + 4], p[g0 + 5], p[g0 + 6], p[g0 + 7]
    pull_ms, sync_th, fcode0, ka = p[17], p[18], p[19], p[20]
    ipp, qpp = eng[k, EN_IPP], eng[k, EN_QPP]
    # PLL: two-quadrant atan of the prompt (data bits flip it by 180 degrees)
    if boundary:
        bi, bq = eng[k, EN_SI], eng[k, EN_SQ]
        if bi < 0:
            ep, _ = cordic(-bi, -bq)
        else:
            ep, _ = cordic(bi, bq)
    elif bitmode:
        ep = eng[k, EN_EPH]                                   # hold the last bit's error
    elif ip < 0:
        ep, _ = cordic(-ip, -qp)
    else:
        ep, _ = cordic(ip, qp)
    eng[k, EN_EPH] = ep if bitmode else 0
    # FLL: phase turned since the last epoch (not in the bit loop)
    ef = 0
    if first == 0 and not bitmode:
        cross = ipp * qp - qpp * ip
        dot = ipp * ip + qpp * qp
        if dot < 0:
            dot, cross = -dot, -cross
        ef, _ = cordic(dot, cross)
    # DLL: early and late envelopes
    _, me = cordic(abs(ie), qe)
    _, ml = cordic(abs(il), ql)
    ec = ediv(me, ml)
    # carrier loop
    w = eng[k, EN_W]
    if boundary or not bitmode:
        w = wrap(w + wrap((ep * kp1) << sp1, 48) + wrap((ef * kf1) << sf1, 48), 48)
    eng[k, EN_W] = w
    fcw = wrap((w >> 16) + (((ep * kp2) << sp2) >> 16), 32)
    # code loop, aided by the carrier
    aid = (wrap(fcw - ifw, 34) * ka) >> 27
    fcode = (fcode0 + aid + ((ec * kc) >> sc)) & 0xFFFFFFFF
    ch[k, CH_FCWNX] = fcw
    ch[k, CH_FCODENX] = fcode
    if dbg.shape[0] > 1 and k == dbg[0, 0]:
        i = dbg[0, 1]
        if i + 1 < dbg.shape[0]:
            dbg[i + 1, 0] = ip
            dbg[i + 1, 1] = qp
            dbg[i + 1, 2] = ep
            dbg[i + 1, 3] = ef
            dbg[i + 1, 4] = ec
            dbg[i + 1, 5] = fcw
            dbg[i + 1, 6] = fcode
            dbg[i + 1, 7] = me
            dbg[i + 1, 8] = ml
            dbg[0, 1] = i + 1
    # bit sync and 20 ms bit sums
    if eng[k, EN_SYNC] == 0:
        if pulled != 0 and first == 0 and ((ip < 0) != (ipp < 0)):
            h = hist[k, msc] + 1
            if h > 255:
                h = 255
            hist[k, msc] = h
            if h >= sync_th:
                eng[k, EN_SYNC] = 1
                eng[k, EN_BPH] = msc
                eng[k, EN_SI] = ip
                eng[k, EN_SQ] = qp
                eng[k, EN_NB] = 1
    else:
        if msc == eng[k, EN_BPH]:
            if eng[k, EN_NB] == 20:
                if nrec < rec.shape[0]:
                    rec[nrec, 0] = k
                    rec[nrec, 1] = (ecount - 1) & 0xFFFF
                    rec[nrec, 2] = eng[k, EN_SI]
                    rec[nrec, 3] = eng[k, EN_SQ]
                nrec += 1
            eng[k, EN_SI] = ip
            eng[k, EN_SQ] = qp
            eng[k, EN_NB] = 1
        else:
            eng[k, EN_SI] = wrap(eng[k, EN_SI] + ip, 24)
            eng[k, EN_SQ] = wrap(eng[k, EN_SQ] + qp, 24)
            if eng[k, EN_NB] < 20:
                eng[k, EN_NB] += 1
    eng[k, EN_MSC] = 0 if msc == 19 else msc + 1
    eng[k, EN_IPP] = ip
    eng[k, EN_QPP] = qp
    if ecount >= pull_ms:
        eng[k, EN_PULLED] = 1
    return nrec


@njit(cache=True)
def _run(si, sq, base, n0, n1, ch, acc, eng, hist, p, cm, codes, rec, meas, meas_next, dbg):
    nch = ch.shape[0]
    meas_n = p[21]
    nrec = 0
    nmeas = 0
    ci = 0
    d = np.zeros(6, dtype=np.int64)
    chip_wrap = np.int64(1023)
    for n in range(n0, n1):
        # firmware commands that take effect at this sample
        while ci < cm.shape[0] and cm[ci, 0] <= n:
            k = cm[ci, 2]
            if cm[ci, 1] == 1:
                ch[k, CH_ACTIVE] = 0
                ch[k, CH_WAIT] = 1
                ch[k, CH_PRN] = cm[ci, 3]
                ch[k, CH_C] = cm[ci, 4] >> 32
                ch[k, CH_F] = cm[ci, 4] & 0xFFFFFFFF
                ch[k, CH_FCW] = cm[ci, 5]
                ch[k, CH_FCWNX] = cm[ci, 5]
                ch[k, CH_FCODE] = cm[ci, 6]
                ch[k, CH_FCODENX] = cm[ci, 6]
                ch[k, CH_TH] = 0
                ch[k, CH_EC] = 0
                ch[k, CH_FIRST] = 1
                for j in range(6):
                    acc[k, j] = 0
                for j in range(12):
                    eng[k, j] = 0
                eng[k, EN_W] = cm[ci, 5] << 16            # the carrier loop starts at the start word
                for j in range(20):
                    hist[k, j] = 0
                # the start sample itself is in cm[ci, 0]; the channel goes live there
                ch[k, CH_WAIT] = 0
                ch[k, CH_ACTIVE] = 1
            else:
                ch[k, CH_ACTIVE] = 0
                ch[k, CH_WAIT] = 0
            ci += 1
        # measurement latch: the state each channel will use for sample n
        if n == meas_next[0]:
            if nmeas < meas.shape[0]:
                meas[nmeas, 0] = n
                for k in range(nch):
                    meas[nmeas, 1 + NMW * k] = ch[k, CH_ACTIVE]
                    meas[nmeas, 2 + NMW * k] = ch[k, CH_C]
                    meas[nmeas, 3 + NMW * k] = ch[k, CH_F] >> 16
                    meas[nmeas, 4 + NMW * k] = ch[k, CH_EC]
            nmeas += 1
            meas_next[0] += meas_n
        xi = np.int64(si[n - base])
        xq = np.int64(sq[n - base])
        for k in range(nch):
            if ch[k, CH_ACTIVE] == 0:
                continue
            idx = ch[k, CH_TH] >> 29
            c, s = CAR_COS[idx], CAR_SIN[idx]
            wi = xi * c + xq * s
            wq = xq * c - xi * s
            cc = ch[k, CH_C]
            f = ch[k, CH_F]
            code = codes[ch[k, CH_PRN]]
            cp = code[cc]
            ce = code[cc + 1 if cc < 1022 else 0] if f >= 0x80000000 else cp
            cl = code[cc - 1 if cc > 0 else 1022] if f < 0x80000000 else cp
            acc[k, 0] += ce * wi
            acc[k, 1] += ce * wq
            acc[k, 2] += cp * wi
            acc[k, 3] += cp * wq
            acc[k, 4] += cl * wi
            acc[k, 5] += cl * wq
            ch[k, CH_TH] = (ch[k, CH_TH] + ch[k, CH_FCW]) & 0xFFFFFFFF
            f = f + ch[k, CH_FCODE]
            if f >= 0x100000000:
                f -= 0x100000000
                cc += 1
            ch[k, CH_F] = f
            if cc == chip_wrap:
                cc = 0
                # epoch: dump, switch to the words computed last epoch, run the loop engine
                for j in range(6):
                    d[j] = wrap(acc[k, j], 16)
                    acc[k, j] = 0
                ec = (ch[k, CH_EC] + 1) & 0xFFFF
                ch[k, CH_EC] = ec
                ch[k, CH_FCW] = ch[k, CH_FCWNX]
                ch[k, CH_FCODE] = ch[k, CH_FCODENX]
                first = ch[k, CH_FIRST]
                ch[k, CH_FIRST] = 0
                nrec = engine(k, d, first, ec, eng, hist, p, ch, rec, nrec, dbg)
            ch[k, CH_C] = cc
    return nrec, nmeas, ci

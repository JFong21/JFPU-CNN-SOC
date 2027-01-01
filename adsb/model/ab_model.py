"""The ADS-B receiver's specification: what the RTL (adsb/rtl) does, bit for bit.

The board gets 8-bit unsigned I/Q samples at 2.4 Msps (the rtl_sdr file format, so the same file
feeds dump1090), and with no CPU:

  magnitude   m = isqrt(I^2 + Q^2), I = 2x - 255, Q = 2y - 255 (0..360)
  preamble    at each position p in ticks (1/12 us = a fifth of a sample), H = the preamble's four
              0.5 us pulses' worth of m, T = the whole 8 us window's, L = T - H (the quiet parts);
              a candidate where H >= hmin, 24 H >= ratio L (the pulses' mean >= ratio/8 x the quiet
              mean), and D = 4H - T is the largest within +-W ticks (earlier ones strictly)
  engine      for each candidate in order: up to 5 tries at the candidate's position +0, +1, -1, +2,
              -2 ticks; each slices bits (first half of the bit minus the second, the samples
              weighted by how much of them falls in each half), checks the downlink format, the
              CRC; accepts a clean message at once, else the best corrected one: one bit anywhere
              by syndrome (DF11/17/18), or two of the five least confident bits (DF17/18, the
              address already known)
  tracker     a table of 64 aircraft: identity, altitude, velocity (CORDIC), squawk, position
              (CPR: global from an even/odd pair, then local from the last position), the map
              position and its trail dot
  screen      the map (range rings, trails, a heading arrow and a label per aircraft) and a list,
              drawn from an 80 x 60 cell text memory each frame

Everything here is integer; the RTL is checked against it bit for bit (adsb/dv).
"""
import math

import numpy as np

# ---- sizes and timing ----------------------------------------------------------------------------
FS = 2_400_000                 # samples per second
TPS = 5                        # ticks per sample (a tick = 1/12 us: dump1090's 12 MHz clock)
TPUS = 12                      # ticks per microsecond
PULSES = ((0, 6), (12, 18), (42, 48), (54, 60))   # the preamble's pulses, ticks from its start
SPAN = 96                      # the preamble window: 8 us
PW = 20                        # samples the preamble window can touch
W = 8                          # the peak's half width, ticks
TRY = (0, 1, -1, 2, -2)        # the engine's tries, ticks from the candidate
K = 5                          # the least confident bits kept for the two-bit correction
RING = 2048                    # the sample ring (the engine reads a candidate's samples from it)
TSH = 12                       # table time = sample index >> TSH (1.7 ms)
TW = 24                        # table time bits
EXP_T = (60 * FS) >> TSH       # an aircraft not heard for 60 s is gone
GONE_T = 2 * EXP_T             # ... and its slot is cleared once unheard for 2 minutes (the table
                               # time wraps after 2^24 x 1.7 ms = 7.95 h: without the clear an old
                               # slot came back to life for a minute every 7.95 h)
PAIR_T = (10 * FS) >> TSH      # an even/odd pair must be within 10 s
LOC_T = (60 * FS) >> TSH       # a local decode needs a position from the last 60 s
NAC = 64                       # aircraft table size
SEC = FS                       # the messages-per-second counter's second (samples)

# the map: 448 x 480 pixels on the left (centre 224, 240), the list in columns 56..79
MAP_W, MAP_H = 448, 480
MAP_CX, MAP_CY = 224, 240
RINGS = (56, 112, 168, 224)
NCOL, NROW = 80, 60
PANEL = 56                     # the list's first column
LIST_ROW = 5                   # the first aircraft row of the list
LIST_N = NROW - LIST_ROW       # 55

PORT, CPORT = 29100, 29101     # samples in / reports out; control
SAMPLES_PER_DGRAM = 512
DGRAM_LEN = 8 + 2 * SAMPLES_PER_DGRAM
FILL_MAX = 64                  # a gap of up to 64 datagrams is filled with silence

CFG_DEF = dict(ratio=14, hmin=240, skip_sh=1, chase=1, chase_known=1, fix_weak=1,
               lat0=0, lon0=0, kx=0, ky=0, range_nm=200)

# ---- the CRC ---------------------------------------------------------------------------------------
GEN = 0xFFF409


def crc24(bits):
    """the Mode S parity of a bit list (the LFSR the RTL runs)"""
    c = 0
    for b in bits:
        fb = ((c >> 23) & 1) ^ b
        c = (c << 1) & 0xFFFFFF
        if fb:
            c ^= GEN
    return c


def residual_slow(bits):
    """CRC of all but the last 24 bits XOR the last 24 bits (0 for a clean DF11 IID 0/17/18)"""
    n = len(bits)
    tail = 0
    for b in bits[n - 24:]:
        tail = (tail << 1) | b
    return crc24(bits[:n - 24]) ^ tail


def _syndromes():
    out = []
    for i in range(112):
        b = [0] * 112
        b[i] = 1
        out.append(residual_slow(b))
    return out


SYN = _syndromes()
_SYN_A = np.array(SYN, np.int64)


def residual(bits):
    """CRC of all but the last 24 bits XOR the last 24 bits (0 for a clean DF11 IID 0/17/18)"""
    b = np.asarray(bits, bool)
    off = 112 - len(b)
    return int(np.bitwise_xor.reduce(_SYN_A[off:][b])) if b.any() else 0             # flipping bit i of a long message (bit i of a short one: SYN[56 + i])


def parity_of(bits_wo_parity):
    return crc24(list(bits_wo_parity))


# ---- downlink formats --------------------------------------------------------------------------------
def _near(x):
    return {x} | {x ^ (1 << b) for b in range(5)}


N17, N18, N11 = _near(17), _near(18), _near(11)
LONG = N17 | N18 | {20, 21}
SHORT = N11 | {0, 4, 5}
AP = {0, 4, 5, 16, 20, 21}     # address/parity: the residual is the address


# ---- the weights ------------------------------------------------------------------------------------------
def overlap(a0, a1, b0, b1):
    return max(0, min(a1, b1) - max(a0, b0))


def pre_weights():
    """WH[ph][k], WT[ph][k]: sample k of the window (ticks 5k..5k+5) for a preamble at tick ph"""
    wh = [[sum(overlap(5 * k, 5 * k + 5, ph + a, ph + b) for a, b in PULSES) for k in range(PW)] for ph in range(5)]
    wt = [[overlap(5 * k, 5 * k + 5, ph, ph + SPAN) for k in range(PW)] for ph in range(5)]
    return wh, wt


WH, WT = pre_weights()


def slice_weights():
    """WS[ph][i]: sample i (ticks 5i..5i+5) for a bit starting at tick ph: + first half, - second"""
    return [[overlap(5 * i, 5 * i + 5, ph, ph + 6) - overlap(5 * i, 5 * i + 5, ph + 6, ph + 12) for i in range(4)]
            for ph in range(5)]


WS = slice_weights()


# ---- magnitude -------------------------------------------------------------------------------------------------
def isqrt_arr(x):
    x = np.asarray(x, np.int64)
    r = np.floor(np.sqrt(x.astype(np.float64))).astype(np.int64)
    r -= (r * r > x)
    r += ((r + 1) * (r + 1) <= x)
    return r


def magnitude(iq):
    """uint8 I/Q bytes (I first) -> m (int64)"""
    a = np.frombuffer(bytes(iq), np.uint8).astype(np.int64) if not isinstance(iq, np.ndarray) else iq.astype(np.int64)
    i = 2 * a[0::2] - 255
    q = 2 * a[1::2] - 255
    return isqrt_arr(i * i + q * q)


# ---- the preamble detector -------------------------------------------------------------------------------------
D_MIN = -(1 << 17)             # the peak window's value before the first position


def preamble_sums(m):
    """H[p], T[p] for every tick p whose window is in m (p < 5 (len(m) - PW + 1))"""
    m = np.asarray(m, np.int64)
    n = len(m) - PW + 1
    if n <= 0:
        return np.zeros(0, np.int64), np.zeros(0, np.int64)
    H = np.zeros(5 * n, np.int64)
    T = np.zeros(5 * n, np.int64)
    for ph in range(5):
        h = np.zeros(n, np.int64)
        t = np.zeros(n, np.int64)
        for k in range(PW):
            if WH[ph][k]:
                h += WH[ph][k] * m[k:k + n]
            if WT[ph][k]:
                t += WT[ph][k] * m[k:k + n]
        H[ph::5] = h
        T[ph::5] = t
    return H, T


def candidates(m, cfg=None, base=0, c_from=0, c_to=None):
    """[(tick, H)] in order: what the detector hands the engine. m: samples from index base; only
    centres c_from <= c < c_to (global ticks) whose +-W neighbours are all computable; base > 0
    needs c_from >= 5 base + W (the earlier positions are in m)"""
    cfg = cfg or CFG_DEF
    H, T = preamble_sums(m)
    n = len(H)
    if n == 0:
        return []
    L = T - H
    D = 4 * H - T
    ok = (H >= cfg["hmin"]) & (24 * H >= cfg["ratio"] * L)
    lo = c_from - 5 * base
    hi = n - W if c_to is None else min(n - W, c_to - 5 * base)
    if base:
        assert lo >= W
    lo = max(lo, 0)
    if hi <= lo:
        return []
    Dp = np.concatenate([np.full(W, D_MIN, np.int64), D]) if base == 0 else np.concatenate([np.zeros(W, np.int64), D])
    idx = np.arange(lo, hi)
    peak = ok[lo:hi].copy()
    for k in range(1, W + 1):
        peak &= D[lo:hi] > Dp[W + lo - k:W + hi - k]       # earlier: strictly
        peak &= D[lo:hi] >= D[lo + k:hi + k]               # later
    return [(int(c) + 5 * base, int(H[c])) for c in idx[peak]]


# ---- the engine -------------------------------------------------------------------------------------------------------
class NeedMore(Exception):
    """a try needs a sample past the end of what has arrived (the RTL waits there)"""


def soft_all(m):
    """S[b] = the soft value of a bit starting at tick b (defined while b // 5 + 3 < len(m))"""
    m = np.asarray(m, np.int64)
    n = max(len(m) - 3, 0)
    S = np.zeros(5 * n, np.int64)
    for ph in range(5):
        w = WS[ph]
        S[ph::5] = w[0] * m[0:n] + w[1] * m[1:n + 1] + w[2] * m[2:n + 2] + w[3] * m[3:n + 3]
    return S


class Samples:
    """the magnitudes and their per-tick soft values"""

    def __init__(self, m, base=0):
        self.m = np.asarray(m, np.int64)
        self.S = soft_all(self.m)
        self.t0 = 5 * base         # the tick of S[0]


def slice_bits(sm, q, nbits, start=0):
    """soft values of bits start..nbits-1 of a message whose preamble starts at tick q"""
    b = q - sm.t0 + SPAN + 12 * np.arange(start, nbits)
    if len(b) and b[-1] >= len(sm.S):
        raise NeedMore()
    return [int(v) for v in sm.S[b]]


def bits_to_bytes(bits):
    out = bytearray()
    for i in range(0, len(bits), 8):
        v = 0
        for b in bits[i:i + 8]:
            v = (v << 1) | b
        out.append(v)
    return bytes(out)


def bytes_to_bits(bs, n=None):
    bits = []
    for v in bs:
        bits += [(v >> (7 - i)) & 1 for i in range(8)]
    return bits[:n] if n else bits


def field(bits, a, n):
    v = 0
    for b in bits[a:a + n]:
        v = (v << 1) | b
    return v


def weakest(soft):
    """the K least confident bit indexes, ascending |v|; a later bit enters only if strictly weaker
    than the list's last (the RTL's insertion)"""
    lst = []                   # (|v|, index)
    for i, v in enumerate(soft):
        a = abs(v)
        if len(lst) < K:
            pos = len(lst)
            while pos > 0 and lst[pos - 1][0] > a:
                pos -= 1
            lst.insert(pos, (a, i))
        elif a < lst[-1][0]:
            pos = K - 1
            while pos > 0 and lst[pos - 1][0] > a:
                pos -= 1
            lst.insert(pos, (a, i))
            lst.pop()
    return [i for _, i in lst]


PAIRS = [(a, b) for a in range(K) for b in range(a + 1, K)]


class Engine:
    """candidates -> accepted messages, with the tracker for the known-address checks"""

    def __init__(self, tracker, cfg=None):
        self.trk = tracker
        self.cfg = cfg or CFG_DEF
        self.acc_end = -1
        self.acc_h = 0
        self.n = dict(cand=0, skip=0, tries=0, acc0=0, acc1=0, acc2=0)

    def one_try(self, m, q, now):
        """-> (kind, bits, corrected) kind: 'clean', 'fix', None; raises NeedMore"""
        self.n["tries"] += 1
        soft = slice_bits(m, q, 5)
        bits = [1 if v > 0 else 0 for v in soft]
        df = field(bits, 0, 5)
        if df not in LONG and df not in SHORT:
            return None
        nb = 112 if df in LONG else 56
        soft += slice_bits(m, q, nb, 5)
        bits = [1 if v > 0 else 0 for v in soft]
        r = residual(bits)
        # clean
        if df in (17, 18) and r == 0:
            return ("clean", bits, 0)
        if df == 11:
            if r == 0:
                return ("clean", bits, 0)
            if (r >> 7) == 0 and self.trk.known(field(bits, 8, 24), now):
                return ("clean", bits, 0)
        if df in AP and self.trk.known(r, now):
            return ("clean", bits, 0)
        return ("dirty", bits, (df, r, soft))

    def fix1(self, bits, df, r, soft=None):
        nb = len(bits)
        wk = weakest(soft) if self.cfg.get("fix_weak") else None
        if nb == 112 and df not in (N17 | N18):
            return None
        if nb == 56 and df not in N11:
            return None
        off = 0 if nb == 112 else 56
        for i in range(nb):
            if SYN[off + i] == r:
                b = list(bits)
                b[i] ^= 1
                d2 = field(b, 0, 5)
                # a bit that wasn't among the least confident: only for an aircraft already known
                if wk is not None and i not in wk and not self.trk.known(field(b, 8, 24), self.now):
                    return None
                if nb == 112 and d2 in (17, 18):
                    return b
                if nb == 56 and d2 == 11 and self.trk.known(field(b, 8, 24), self.now):
                    return b
                return None
        return None

    def chase(self, bits, df, r, soft, now):
        if len(bits) != 112 or df not in (17, 18) or not self.cfg["chase"]:
            return None
        wk = weakest(soft)
        for a, b in PAIRS:
            if a >= len(wk) or b >= len(wk):
                continue
            i, j = wk[a], wk[b]
            if SYN[i] ^ SYN[j] == r:
                nb = list(bits)
                nb[i] ^= 1
                nb[j] ^= 1
                if field(nb, 0, 5) not in (17, 18):
                    return None
                if self.cfg["chase_known"] and not self.trk.known(field(nb, 8, 24), now):
                    return None
                return nb
        return None

    def candidate(self, m, c, h):
        """-> None or dict(tick, bits, corrected, h); raises NeedMore"""
        self.n["cand"] += 1
        cfg = self.cfg
        if c < self.acc_end and (cfg["skip_sh"] != 0xFF) and h < (self.acc_h << cfg["skip_sh"]):
            self.n["skip"] += 1
            return None
        best = None
        now = ((c + TRY[0]) // 5) >> TSH
        for o in TRY:
            q = c + o
            if q < 0:
                continue
            now = (q // 5) >> TSH
            self.now = now
            res = self.one_try(m, q, now)
            if res is None:
                continue
            kind, bits, extra = res
            if kind == "clean":
                best = (q, bits, 0)
                break
            df, r, soft = extra
            if best is None:
                fb = self.fix1(bits, df, r, soft)
                if fb is not None:
                    best = (q, fb, 1)
                    continue
            if best is None:
                cb = self.chase(bits, df, r, soft, now)
                if cb is not None:
                    best = (q, cb, 2)
        if best is None:
            return None
        q, bits, corr = best
        self.n["acc%d" % corr] += 1
        self.acc_end = q + SPAN + 12 * len(bits)
        self.acc_h = h
        return dict(tick=q, bits=bits, corrected=corr, h=h)


# ---- CPR ---------------------------------------------------------------------------------------------------------
# angles are 32-bit binary angles: 2^32 = 360 degrees (latitude signed)
A360 = 1 << 32
RF = 20                        # the reciprocal's fraction bits


def recip(ni):
    """round(2^(15 + RF) / ni): (zone x 2^17 + cpr) x recip >> RF = the angle (2^15 / ni per unit)"""
    return ((1 << (15 + RF)) + ni // 2) // ni


def deg2ang(d):
    return int(round(d / 360.0 * A360)) & 0xFFFFFFFF


def ang2deg(a):
    a &= 0xFFFFFFFF
    if a >= 1 << 31:
        a -= A360
    return a * 360.0 / A360


def s32(a):
    a &= 0xFFFFFFFF
    return a - A360 if a >= 1 << 31 else a


def _nl_table():
    """NL thresholds: NL(lat) = 59 - (number of table entries <= |lat|); entry k is the latitude where
    NL drops from 59 - k to 58 - k (binary angle units, rounded down)"""
    out = []
    nz = 15
    for nl in range(59, 1, -1):
        a = 1 - math.cos(math.pi / (2 * nz))
        b = 1 - math.cos(2 * math.pi / nl)
        lat = math.degrees(math.acos(math.sqrt(a / b)))
        out.append(int(math.floor(lat / 360.0 * A360)))
    return out


NL_TAB = _nl_table()           # 58 entries, increasing; |lat| >= 87 degrees -> 1


def nl(lat):
    a = abs(s32(lat))
    n = 59
    for t in NL_TAB:
        if a >= t:
            n -= 1
    return n


def zone_angle(num, ni):
    """(num x recip(ni)) >> RF, num = zone x 2^17 + cpr (signed)"""
    return (num * recip(ni)) >> RF


def cpr_global(e, o, odd_last):
    """e, o: (lat17, lon17) even/odd; odd_last: the odd frame is the newer -> (lat, lon) or None"""
    le, lo = e[0], o[0]
    j = (59 * le - 60 * lo + (1 << 16)) >> 17
    rle = zone_angle((j % 60) * (1 << 17) + le, 60) & 0xFFFFFFFF
    rlo = zone_angle((j % 59) * (1 << 17) + lo, 59) & 0xFFFFFFFF
    if abs(s32(rle)) > (1 << 30) or abs(s32(rlo)) > (1 << 30):
        return None
    nle, nlo = nl(rle), nl(rlo)
    if nle != nlo:
        return None
    n = nle
    m = (e[1] * (n - 1) - o[1] * n + (1 << 16)) >> 17
    if odd_last:
        ni = max(n - 1, 1)
        lon = zone_angle((m % ni) * (1 << 17) + o[1], ni)
        return rlo, lon & 0xFFFFFFFF
    ni = max(n, 1)
    lon = zone_angle((m % ni) * (1 << 17) + e[1], ni)
    return rle, lon & 0xFFFFFFFF


def cpr_local(ref_lat, ref_lon, f, lat17, lon17):
    """a frame (f: 0 even, 1 odd) decoded near the reference -> (lat, lon) or None"""
    zl = 60 - f
    a = s32(ref_lat) * zl
    j = (a >> 32) + (((a & 0xFFFFFFFF) - (lat17 << 15) + (1 << 31)) >> 32)
    rlat = zone_angle(j * (1 << 17) + lat17, zl)
    if abs(rlat) > (1 << 30):
        return None
    rlat &= 0xFFFFFFFF
    ni = max(nl(rlat) - f, 1)
    b = s32(ref_lon) * ni
    mm = (b >> 32) + (((b & 0xFFFFFFFF) - (lon17 << 15) + (1 << 31)) >> 32)
    rlon = zone_angle(mm * (1 << 17) + lon17, ni)
    return rlat, rlon & 0xFFFFFFFF


# ---- CORDIC: ground speed and track ------------------------------------------------------------------------------
CORDIC_N = 14
ATAN = [int(round(math.atan(2.0 ** -i) / (2 * math.pi) * 65536)) for i in range(CORDIC_N)]
KINV = 39797                   # round(2^16 / 1.64676...)
VSH = 4                        # inputs scaled up by 2^VSH


def cordic(vx, vy):
    """east, north (knots) -> (speed in knots, track in degrees 0..359)"""
    x, y, z = vy << VSH, vx << VSH, 0
    if x < 0:
        x, y, z = -x, -y, 32768
    for i in range(CORDIC_N):
        if y > 0:
            x, y, z = x + (y >> i), y - (x >> i), z + ATAN[i]
        else:
            x, y, z = x - (y >> i), y + (x >> i), z - ATAN[i]
    z &= 0xFFFF
    gs = (x * KINV + (1 << (15 + VSH))) >> (16 + VSH)
    deg = ((z * 360 + (1 << 15)) >> 16) % 360
    return gs, deg


# ---- field decoding ----------------------------------------------------------------------------------------------
def alt12(a):
    """the 12-bit ME altitude -> N (ft = 25 N - 1000) or None (Q = 0, Gillham: not decoded)"""
    if not (a >> 4) & 1:
        return None
    return ((a >> 5) << 4) | (a & 0xF)


def alt13(a):
    """the 13-bit AC field -> N or None (metric or Gillham)"""
    if (a >> 6) & 1 or not (a >> 4) & 1:
        return None
    return ((a >> 7) << 5) | (((a >> 5) & 1) << 4) | (a & 0xF)


def squawk(idf):
    """13-bit ID field -> 12 bits: the four octal digits A B C D"""
    b = [(idf >> (12 - i)) & 1 for i in range(13)]
    c1, a1, c2, a2, c4, a4, _, b1, d1, b2, d2, b4, d4 = b
    A = a4 * 4 + a2 * 2 + a1
    B = b4 * 4 + b2 * 2 + b1
    C = c4 * 4 + c2 * 2 + c1
    D = d4 * 4 + d2 * 2 + d1
    return (A << 9) | (B << 6) | (C << 3) | D


AIS = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######"


# ---- the aircraft table -----------------------------------------------------------------------------------------
def blank_ac():
    return dict(valid=0, icao=0, last=0, msgs=0, call=0, has_call=0, cat=0, alt=0, has_alt=0,
                gs=0, trk=0, vflag=0, vr=0, has_vr=0, sq=0, has_sq=0,
                ecpr=(0, 0), et=0, ev=0, ocpr=(0, 0), ot=0, ov=0,
                lat=0, lon=0, pt=0, has_pos=0, sx=0, sy=0, onmap=0)


def age(now, t):
    return (now - t) & ((1 << TW) - 1)


class Tracker:
    def __init__(self, cfg=None):
        self.cfg = dict(cfg or CFG_DEF)
        self.ac = [blank_ac() for _ in range(NAC)]
        self.trail = np.zeros((MAP_H, MAP_W), np.uint8)
        self.n = dict(pos=0, cprfail=0, created=0, full=0)

    def live(self, a, now):
        return a["valid"] and age(now, a["last"]) < EXP_T

    def find(self, icao):
        for i, a in enumerate(self.ac):
            if a["valid"] and a["icao"] == icao:
                return i
        return None

    def known(self, icao, now):
        i = self.find(icao)
        return i is not None and self.live(self.ac[i], now)

    def screen_xy(self, a):
        c = self.cfg
        dlat = s32(a["lat"] - c["lat0"])
        dlon = s32(a["lon"] - c["lon0"])
        py = ((dlat >> 10) * c["ky"]) >> 16
        px = ((dlon >> 10) * c["kx"]) >> 16
        x, y = MAP_CX + px, MAP_CY - py
        on = 0 <= x < MAP_W and 0 <= y < MAP_H
        a["sx"], a["sy"], a["onmap"] = (x & 0x3FF, y & 0x3FF, 1) if on else (0, 0, 0)
        if on:
            self.trail[y, x] = 1

    def set_cfg(self, cfg, now):
        """a new map centre or scale: the trail is cleared, every live aircraft's position placed
        again (now: the stream's table time)"""
        self.cfg = dict(cfg)
        self.trail[:] = 0
        for a in self.ac:
            if self.live(a, now) and a["has_pos"]:
                self.screen_xy(a)

    def scrub(self, now):
        """clear the slots unheard for GONE_T or more. The RTL does this one slot at a time
        whenever the tracker is idle, at times the model can't know; it can't be seen, because a
        slot that isn't live behaves as an empty one everywhere (apply, known, the screen, dumps,
        set_cfg). It only stops an old slot's age wrapping round to "live" after 7.95 h."""
        for a in self.ac:
            if a["valid"] and age(now, a["last"]) >= GONE_T:
                a["valid"] = 0

    def apply(self, msg):
        """an accepted message (Engine.candidate's dict)"""
        bits = msg["bits"]
        now = (msg["tick"] // 5) >> TSH
        df = field(bits, 0, 5)
        if df in AP:
            icao = residual(bits)
        else:
            icao = field(bits, 8, 24)
        if df == 18 and field(bits, 5, 3) != 0:
            return                              # TIS-B / ADS-R: reported, not tracked
        self.scrub(now)
        i = self.find(icao)
        if df in (11, 17, 18):
            if i is None or not self.live(self.ac[i], now):
                # a gone aircraft's old slot is free like any other: the first slot not live is
                # taken (the old one or an earlier one), so it doesn't matter whether the old
                # slot was scrubbed yet
                if i is not None:
                    self.ac[i]["valid"] = 0
                i = next((k for k, a in enumerate(self.ac) if not self.live(a, now)), None)
                if i is None:
                    self.n["full"] += 1
                    return
                self.ac[i] = blank_ac()
                self.ac[i].update(valid=1, icao=icao)
                self.n["created"] += 1
        elif i is None or not self.live(self.ac[i], now):
            return
        a = self.ac[i]
        a["last"] = now
        a["msgs"] = min(a["msgs"] + 1, 0xFFFF)
        if df in (0, 4, 16, 20):
            n = alt13(field(bits, 19, 13))
            if n is not None:
                a["alt"], a["has_alt"] = n, 1
        elif df in (5, 21):
            a["sq"], a["has_sq"] = squawk(field(bits, 19, 13)), 1
        elif df in (17, 18):
            self.me(a, bits[32:88], now)

    def me(self, a, me, now):
        tc = field(me, 0, 5)
        if 1 <= tc <= 4:
            a["call"], a["has_call"] = field(me, 8, 48), 1
            a["cat"] = (tc << 3) | field(me, 5, 3)
        elif 9 <= tc <= 18 or 20 <= tc <= 22:
            if tc <= 18:
                n = alt12(field(me, 8, 12))
                if n is not None:
                    a["alt"], a["has_alt"] = n, 1
            f = me[21]
            cpr = (field(me, 22, 17), field(me, 39, 17))
            if f:
                a["ocpr"], a["ot"], a["ov"] = cpr, now, 1
            else:
                a["ecpr"], a["et"], a["ev"] = cpr, now, 1
            pos = None
            if a["has_pos"] and age(now, a["pt"]) < LOC_T:
                pos = cpr_local(a["lat"], a["lon"], f, cpr[0], cpr[1])
            elif a["ev"] and a["ov"] and age(now, a["et"] if f else a["ot"]) < PAIR_T:
                pos = cpr_global(a["ecpr"], a["ocpr"], f == 1)
            else:
                return
            if pos is None:
                self.n["cprfail"] += 1
                return
            a["lat"], a["lon"] = pos
            a["pt"], a["has_pos"] = now, 1
            self.n["pos"] += 1
            self.screen_xy(a)
        elif tc == 19:
            st = field(me, 5, 3)
            if st in (1, 2):
                vew, vns = field(me, 14, 10), field(me, 25, 10)
                if vew and vns:
                    sc = 4 if st == 2 else 1
                    vx = (vew - 1) * sc * (-1 if me[13] else 1)
                    vy = (vns - 1) * sc * (-1 if me[24] else 1)
                    a["gs"], a["trk"] = cordic(vx, vy)
                    a["vflag"] = 1
            elif st in (3, 4):
                if me[13]:
                    a["trk"] = (field(me, 14, 10) * 360) >> 10
                    a["vflag"] = 2
                spd = field(me, 25, 10)
                if spd:
                    a["gs"] = (spd - 1) * (4 if st == 4 else 1)
                    a["vflag"] = 2
            vr = field(me, 37, 9)
            if st in (1, 2, 3, 4) and vr:
                a["vr"], a["has_vr"] = (vr - 1) * 64 * (-1 if me[36] else 1), 1

    def live_list(self, now):
        return [k for k, a in enumerate(self.ac) if self.live(a, now)]


# ---- the whole receiver ---------------------------------------------------------------------------------------------
class Receiver:
    """a sample stream in (in pieces), accepted messages out in the RTL's order, the table kept"""

    SAFE = 5 * 320             # ticks past a centre a candidate can need (5 tries of a long message)

    def __init__(self, cfg=None):
        self.cfg = dict(CFG_DEF, **(cfg or {}))
        self.trk = Tracker(self.cfg)
        self.eng = Engine(self.trk, self.cfg)
        self.msgs = []
        self.buf = np.zeros(0, np.int64)
        self.base = 0
        self.total = 0
        self.c_next = 0
        self.stopped = False       # a candidate needed samples past the end (the RTL waits there)
        self.sec_cnt = 0
        self.rate = 0
        self.sec_end = SEC

    def feed(self, m, final=False):
        self.buf = np.concatenate([self.buf, np.asarray(m, np.int64)])
        self.total += len(m)
        if self.stopped:
            return self.msgs
        end = 5 * (self.base + len(self.buf))
        c_to = None if final else end - self.SAFE
        sm = Samples(self.buf, self.base)
        for c, h in candidates(self.buf, self.cfg, self.base, self.c_next, c_to):
            try:
                r = self.eng.candidate(sm, c, h)
            except NeedMore:
                self.stopped = True
                self.c_next = c
                return self.msgs
            self.c_next = c + 1
            if r is not None:
                self.count_rate(r["tick"] // 5)
                self.msgs.append(r)
                self.trk.apply(r)
        if c_to is not None:
            self.c_next = max(self.c_next, c_to)
        self.trk.scrub(self.total >> TSH)
        nb = max(self.base, (self.c_next - W - 5) // 5 - 1)
        self.buf = self.buf[nb - self.base:]
        self.base = nb
        return self.msgs

    def run(self, m):
        """m: the whole stream"""
        return self.feed(m, final=True)

    def count_rate(self, n):
        """messages per second of samples, counted on the accepted messages' own sample index: a
        message past the current second closes it (the count shown), further empty seconds show 0"""
        first = True
        while n >= self.sec_end:
            self.rate = self.sec_cnt if first else 0
            self.sec_cnt = 0
            first = False
            self.sec_end += SEC
        self.sec_cnt += 1


def decode_stream(iq, cfg=None):
    """iq: 8-bit I/Q bytes, or an iterable of pieces of them"""
    rx = Receiver(cfg)
    if isinstance(iq, (bytes, bytearray, np.ndarray)):
        rx.run(magnitude(iq))
    else:
        prev = None
        for piece in iq:
            if prev is not None:
                rx.feed(magnitude(prev))
            prev = piece
        rx.feed(magnitude(prev) if prev is not None else [], final=True)
    return rx


# ---- the network side ------------------------------------------------------------------------------------------------
def sample_datagram(seq, iq):
    assert len(iq) == 2 * SAMPLES_PER_DGRAM
    return b"AB\x00\x00" + seq.to_bytes(4, "big") + bytes(iq)


REC = 24                       # a report record


def report_record(r):
    """ts(6) = tick, level(2) = H, info: corrected(2) len-long(1), 0, message (14, a short one padded)"""
    msg = bits_to_bytes(r["bits"])
    info = r["corrected"] | ((len(r["bits"]) == 112) << 2)
    return (r["tick"] & 0xFFFFFFFFFFFF).to_bytes(6, "big") + min(r["h"], 0xFFFF).to_bytes(2, "big") + \
        bytes([info, 0]) + msg.ljust(14, b"\x00")


def parse_reports(pl):
    """a 'ABR' datagram -> [dict(tick, h, corrected, bits)]"""
    assert pl[:3] == b"ABR"
    n = pl[3]
    out = []
    for k in range(n):
        r = pl[8 + REC * k:8 + REC * (k + 1)]
        info = r[8]
        nb = 112 if info & 4 else 56
        out.append(dict(tick=int.from_bytes(r[0:6], "big"), h=int.from_bytes(r[6:8], "big"),
                        corrected=info & 3, bits=bytes_to_bits(r[10:10 + nb // 8], nb)))
    return out


STATS = ("dgrams", "bad", "lost", "resync", "samples", "cand", "skip", "tries", "acc0", "acc1", "acc2",
         "pos", "cprfail", "created", "full", "reports", "repdrop", "wait", "rate", "stack")


def parse_stats(pl):
    assert pl[:3] == b"ABS"
    return {k: int.from_bytes(pl[3 + 4 * i:7 + 4 * i], "big") for i, k in enumerate(STATS)}


def cfg_bytes(c):
    c = dict(CFG_DEF, **c)
    return bytes([c["ratio"]]) + c["hmin"].to_bytes(2, "big") + bytes([c["skip_sh"], c["chase"] | (c["chase_known"] << 1) | (c["fix_weak"] << 2)]) + \
        (c["lat0"] & 0xFFFFFFFF).to_bytes(4, "big") + (c["lon0"] & 0xFFFFFFFF).to_bytes(4, "big") + \
        c["kx"].to_bytes(2, "big") + c["ky"].to_bytes(2, "big") + c["range_nm"].to_bytes(2, "big")


CFG_LEN = 19

ENT = 36                       # a table entry in a 'ABT' datagram


def entry_bytes(i, a):
    fl = (a["has_call"] << 0) | (a["has_alt"] << 1) | ((a["vflag"] != 0) << 2) | (a["has_vr"] << 3) | \
        (a["has_sq"] << 4) | (a["has_pos"] << 5) | (a["onmap"] << 6) | ((a["vflag"] == 2) << 7)
    return bytes([i]) + a["icao"].to_bytes(3, "big") + bytes([fl, a["cat"]]) + a["call"].to_bytes(6, "big") + \
        a["alt"].to_bytes(2, "big") + a["gs"].to_bytes(2, "big") + a["trk"].to_bytes(2, "big") + \
        (a["vr"] & 0xFFFF).to_bytes(2, "big") + a["sq"].to_bytes(2, "big") + a["lat"].to_bytes(4, "big") + \
        a["lon"].to_bytes(4, "big") + a["msgs"].to_bytes(2, "big") + a["sx"].to_bytes(2, "big") + \
        a["sy"].to_bytes(2, "big")


def table_dump(trk, now, k):
    """the 32 entries of a 'T' k reply: slot | live << 7, then the fields (zeros when not live)"""
    out = []
    for i in range(32 * k, 32 * k + 32):
        a = trk.ac[i]
        if trk.live(a, now):
            e = entry_bytes(i, a)
            out.append(bytes([i | 0x80]) + e[1:])
        else:
            out.append(bytes([i]) + bytes(ENT - 1))
    return out


def parse_table(pl):
    """a 'ABT' datagram -> (k, [32 entries of ENT bytes])"""
    assert pl[:3] == b"ABT" and pl[3] == 32
    return pl[4], [pl[8 + ENT * j:8 + ENT * (j + 1)] for j in range(32)]


def call_str(v):
    return "".join(AIS[(v >> (42 - 6 * k)) & 63] for k in range(8)).replace("#", "?").strip()


def map_scale(lat0_deg, range_nm):
    """(kx, ky) for a map whose outer ring (224 pixels) is range_nm from lat0"""
    units_per_nm = A360 / 21600.0 / 1024.0            # (angle >> 10) per nautical mile of latitude
    ky = 224.0 / range_nm / units_per_nm * 65536
    kx = ky * math.cos(math.radians(lat0_deg))
    return int(round(kx)), int(round(ky))


# ---- the screen ------------------------------------------------------------------------------------------------------
# 80 x 60 cells of 8 x 8 pixels; a cell = (attr, code): code 0 nothing, 1..45 the chesshw font
# (' 0-9A-Z+-.:/#=?>'), 48..55 an aircraft heading N, NE, E, SE, S, SW, W, NW, 56 an aircraft
# without a heading. attr: the colour (TEXT_COL).
TEXT_COL = (0xFFF, 0xFF0, 0x0F0, 0x0CF)
TRAIL_COL = 0x4A8
RING_COL = 0x253
HOME_COL = 0xF80
FONT_ORDER = " 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ+-.:/#=?>"
G_AC, G_NOHDG = 48, 56
GLYPHS = [
    # N
    "...##... ...##... ..####.. .######. ########. ...##... ..####.. ........",
    # NE
    "....#### ......## .....#.# ....#..# ...#.... ..#..... .#...... #.......",
    # E
    "........ ....#... ....##.. ######.# ######.# ....##.. ....#... ........",
    # SE
    "#....... .#...... ..#..... ...#.... ....#..# .....#.# ......## ....####",
    # S
    "........ ..####.. ...##... ######## .######. ..####.. ...##... ...##...",
    # SW
    ".......# ......#. .....#.. ....#... #..#.... #.#..... ##...... ####....",
    # W
    "........ ...#.... ..##.... #.###### #.###### ..##.... ...#.... ........",
    # NW
    "####.... ##...... #.#..... #..#.... ....#... .....#.. ......#. .......#",
    # no heading
    "........ ..####.. .#....#. .#....#. .#....#. .#....#. ..####.. ........",
]


def _glyph_rows():
    out = []
    for g in GLYPHS:
        rows = g.split()
        rows = [r[:8] for r in rows]
        assert len(rows) == 8 and all(len(r) == 8 for r in rows), g
        out.append([int(r.replace("#", "1").replace(".", "0"), 2) for r in rows])
    return out


GLYPH_ROWS = _glyph_rows()
DIR_T = (23, 68, 113, 158, 203, 248, 293, 338)


def code(ch):
    return FONT_ORDER.index(ch)


def ais_code(c6):
    """an identification character (6 bits) -> a font code (0 for space and the unused ones)"""
    ch = AIS[c6]
    if ch == "#":
        return code("#") if c6 != 32 else 0
    return code(ch) if ch != " " else 0


AIS_CODE = [ais_code(c) if AIS[c] != " " else 0 for c in range(64)]


def hexcode(v):
    return v + 1 if v < 10 else v + 1


def digits(v, n):
    """n decimal digits (leading zeros), clipped"""
    v = max(0, min(v, 10 ** n - 1))
    return [code(d) for d in ("%0*d" % (n, v))]


def fl(a):
    """flight level shown: hundreds of feet, (N - 40) / 4, clipped 0..999"""
    return max(0, a["alt"] - 40) >> 2


STATIC = [(0, PANEL, "ADS-B 1090 MHZ", 0), (1, PANEL, "AIRCRAFT", 0), (1, PANEL + 12, "POS", 0),
          (2, PANEL, "MSG/S", 0), (3, PANEL, "RANGE", 0), (3, PANEL + 9, "NM", 0),
          (4, PANEL, "ICAO   CALLSIGN ALT SPD", 1)]


def cells(trk, now, rate, range_nm):
    """the 60 x 80 (attr, code) cells the drawer leaves after a frame's vertical blank"""
    g = [[(0, 0)] * NCOL for _ in range(NROW)]

    def put(r, c, a, cd, lim=NCOL):
        if 0 <= r < NROW and 0 <= c < lim and cd:
            g[r][c] = (a, cd)

    live = trk.live_list(now)
    npos = 0
    for i in range(NAC):
        a = trk.ac[i]
        if not (trk.live(a, now) and a["has_pos"]):
            continue
        npos += 1
        if not a["onmap"]:
            continue
        col, row = a["sx"] >> 3, a["sy"] >> 3
        if a["vflag"]:
            gl = G_AC + (sum(a["trk"] >= t for t in DIR_T) & 7)
        else:
            gl = G_NOHDG
        put(row, col, 0, gl, PANEL)
        lab = ([AIS_CODE[(a["call"] >> (42 - 6 * k)) & 63] for k in range(8)] if a["has_call"] else
               [hexcode((a["icao"] >> (20 - 4 * k)) & 15) for k in range(6)])
        for k, cd in enumerate(lab):
            put(row, col + 1 + k, 1, cd, PANEL)
        if a["has_alt"]:
            for k, cd in enumerate(digits(fl(a), 3)):
                put(row + 1, col + 1 + k, 2, cd, PANEL)
    for r, c, s, at in STATIC:
        for k, ch in enumerate(s):
            put(r, c + k, at, code(ch))
    for k, cd in enumerate(digits(len(live), 2)):
        put(1, PANEL + 9 + k, 1, cd)
    for k, cd in enumerate(digits(npos, 2)):
        put(1, PANEL + 16 + k, 1, cd)
    for k, cd in enumerate(digits(rate, 4)):
        put(2, PANEL + 6 + k, 1, cd)
    for k, cd in enumerate(digits(range_nm, 3)):
        put(3, PANEL + 6 + k, 1, cd)
    for j, i in enumerate(live[:LIST_N]):
        a = trk.ac[i]
        r = LIST_ROW + j
        for k in range(6):
            put(r, PANEL + k, 2, hexcode((a["icao"] >> (20 - 4 * k)) & 15))
        if a["has_call"]:
            for k in range(8):
                put(r, PANEL + 7 + k, 2, AIS_CODE[(a["call"] >> (42 - 6 * k)) & 63])
        if a["has_alt"]:
            for k, cd in enumerate(digits(fl(a), 3)):
                put(r, PANEL + 16 + k, 2, cd)
        if a["vflag"]:
            for k, cd in enumerate(digits(a["gs"], 3)):
                put(r, PANEL + 20 + k, 2, cd)
    return g


def _font_rows():
    import os
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "chesshw", "gfx"))
    import ch_art
    return [[int(r.replace("#", "1").replace(".", "0"), 2) for r in ch_art.font_rows(ch)] for ch in FONT_ORDER]


def ring_mask():
    y, x = np.mgrid[0:MAP_H, 0:MAP_W]
    d2 = (x - MAP_CX) ** 2 + (y - MAP_CY) ** 2
    on = np.zeros((MAP_H, MAP_W), bool)
    for r in RINGS:
        on |= (d2 >= r * r - r) & (d2 < r * r + r)
    return on


def home_mask():
    y, x = np.mgrid[0:MAP_H, 0:MAP_W]
    return ((x == MAP_CX) & (abs(y - MAP_CY) <= 3)) | ((y == MAP_CY) & (abs(x - MAP_CX) <= 3))


def screen(g, trail):
    """(480, 640) 12-bit pixels the VGA pins show for cells g and the trail bitmap"""
    fr = _font_rows()
    out = np.zeros((480, 640), np.int64)
    m = np.zeros((MAP_H, MAP_W), np.int64)
    m[ring_mask()] = RING_COL
    m[home_mask()] = HOME_COL
    m[np.asarray(trail, bool)] = TRAIL_COL
    out[:, :MAP_W] = m
    for r in range(NROW):
        for c in range(NCOL):
            at, cd = g[r][c]
            if not cd:
                continue
            rows = GLYPH_ROWS[cd - G_AC] if cd >= G_AC else fr[cd]
            for yy in range(8):
                for xx in range(8):
                    if (rows[yy] >> (7 - xx)) & 1:
                        out[8 * r + yy, 8 * c + xx] = TEXT_COL[at]
    return out

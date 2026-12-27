"""GPS L1 C/A basics shared by the signal simulator, the receiver model and the tests.

Everything here follows IS-GPS-200 (the GPS interface specification): the C/A codes,
the LNAV navigation message (subframes, words, parity, scale factors) and the user
algorithm that turns a broadcast ephemeris into a satellite position. The receiver's
firmware (fw/gps.c, fw/gps_nav.h) does the same arithmetic in C; tests compare the two.
"""
import math
import numpy as np

# ---- constants (IS-GPS-200 values, used by the receiver too)
C_LIGHT = 299792458.0          # m/s
MU = 3.986005e14               # m^3/s^2, WGS 84 value of Earth's gravitational parameter for GPS
OMEGA_E = 7.2921151467e-5      # rad/s, Earth rotation rate
GPS_PI = 3.1415926535898       # the spec's pi: use it wherever the spec says "semicircles"
F_REL = -4.442807633e-10       # s/m^(1/2), relativistic clock correction constant
F_L1 = 1575.42e6               # Hz
F_CHIP = 1.023e6               # chips/s
CODE_LEN = 1023
WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563

# ---- C/A codes: G2 phase selector taps (IS-GPS-200 table 3-Ia), PRN 1..32
G2_TAPS = {
    1: (2, 6), 2: (3, 7), 3: (4, 8), 4: (5, 9), 5: (1, 9), 6: (2, 10), 7: (1, 8), 8: (2, 9),
    9: (3, 10), 10: (2, 3), 11: (3, 4), 12: (5, 6), 13: (6, 7), 14: (7, 8), 15: (8, 9),
    16: (9, 10), 17: (1, 4), 18: (2, 5), 19: (3, 6), 20: (4, 7), 21: (5, 8), 22: (6, 9),
    23: (1, 3), 24: (4, 6), 25: (5, 7), 26: (6, 8), 27: (7, 9), 28: (8, 10), 29: (1, 6),
    30: (2, 7), 31: (3, 8), 32: (4, 9),
}
# first 10 chips in octal, from the same table: a check on the generator
FIRST10_OCTAL = {1: 0o1440, 2: 0o1620, 3: 0o1710, 4: 0o1744, 5: 0o1133, 6: 0o1455, 7: 0o1131,
                 8: 0o1454, 9: 0o1626, 10: 0o1504, 11: 0o1642, 12: 0o1750, 13: 0o1764,
                 14: 0o1772, 15: 0o1775, 16: 0o1776, 17: 0o1156, 18: 0o1467, 19: 0o1633,
                 20: 0o1715, 21: 0o1746, 22: 0o1763, 23: 0o1063, 24: 0o1706, 25: 0o1743,
                 26: 0o1761, 27: 0o1770, 28: 0o1774, 29: 0o1127, 30: 0o1453, 31: 0o1625,
                 32: 0o1712}


def ca_code_bits(prn):
    """The 1023 chips of a PRN as 0/1 (the logic level; 0 is +1 on the air)."""
    t1, t2 = G2_TAPS[prn]
    g1 = [1] * 10
    g2 = [1] * 10
    out = np.zeros(CODE_LEN, dtype=np.uint8)
    for i in range(CODE_LEN):
        out[i] = g1[9] ^ g2[t1 - 1] ^ g2[t2 - 1]
        f1 = g1[2] ^ g1[9]
        f2 = g2[1] ^ g2[2] ^ g2[5] ^ g2[7] ^ g2[8] ^ g2[9]
        g1 = [f1] + g1[:9]
        g2 = [f2] + g2[:9]
    return out


_CA_CACHE = {}


def ca_code(prn):
    """The chips as +1/-1 (int8)."""
    if prn not in _CA_CACHE:
        _CA_CACHE[prn] = (1 - 2 * ca_code_bits(prn).astype(np.int8)).astype(np.int8)
    return _CA_CACHE[prn]


# ---- LNAV parity (IS-GPS-200 table 20-XIV). d is a list of the 24 source bits d1..d24
_PAR = [
    (29, [1, 2, 3, 5, 6, 10, 11, 12, 13, 14, 17, 18, 20, 23]),
    (30, [2, 3, 4, 6, 7, 11, 12, 13, 14, 15, 18, 19, 21, 24]),
    (29, [1, 3, 4, 5, 7, 8, 12, 13, 14, 15, 16, 19, 20, 22]),
    (30, [2, 4, 5, 6, 8, 9, 13, 14, 15, 16, 17, 20, 21, 23]),
    (30, [1, 3, 5, 6, 7, 9, 10, 14, 15, 16, 17, 18, 21, 22, 24]),
    (29, [3, 5, 6, 8, 9, 10, 11, 13, 15, 19, 22, 23, 24]),
]


def parity(d, d29s, d30s):
    """The six parity bits D25..D30 of a word whose source bits are d (d1..d24)."""
    out = []
    for star, idx in _PAR:
        p = d29s if star == 29 else d30s
        for i in idx:
            p ^= d[i - 1]
        out.append(p)
    return out


def encode_word(d, d29s, d30s):
    """24 source bits -> the 30 transmitted bits (data inverted when D30* is 1)."""
    tx = [b ^ d30s for b in d]
    return tx + parity(d, d29s, d30s)


def decode_word(w, d29s, d30s):
    """30 received bits -> (24 source bits, parity ok)."""
    d = [b ^ d30s for b in w[:24]]
    return d, parity(d, d29s, d30s) == list(w[24:30])


# ---- ephemeris fields: (name, [(first bit, nbits), ...] MSB part first, signed, scale)
# bit numbers are 1-based within the 300-bit subframe, as in IS-GPS-200 figure 20-1
EPH_FIELDS = {
    1: [('wn', [(61, 10)], False, 1.0),
        ('ura', [(73, 4)], False, 1.0),
        ('health', [(77, 6)], False, 1.0),
        ('tgd', [(197, 8)], True, 2.0 ** -31),
        ('iodc', [(83, 2), (211, 8)], False, 1.0),
        ('toc', [(219, 16)], False, 2.0 ** 4),
        ('af2', [(241, 8)], True, 2.0 ** -55),
        ('af1', [(249, 16)], True, 2.0 ** -43),
        ('af0', [(271, 22)], True, 2.0 ** -31)],
    2: [('iode2', [(61, 8)], False, 1.0),
        ('crs', [(69, 16)], True, 2.0 ** -5),
        ('dn', [(91, 16)], True, 2.0 ** -43),
        ('m0', [(107, 8), (121, 24)], True, 2.0 ** -31),
        ('cuc', [(151, 16)], True, 2.0 ** -29),
        ('e', [(167, 8), (181, 24)], False, 2.0 ** -33),
        ('cus', [(211, 16)], True, 2.0 ** -29),
        ('sqrta', [(227, 8), (241, 24)], False, 2.0 ** -19),
        ('toe', [(271, 16)], False, 2.0 ** 4)],
    3: [('cic', [(61, 16)], True, 2.0 ** -29),
        ('omega0', [(77, 8), (91, 24)], True, 2.0 ** -31),
        ('cis', [(121, 16)], True, 2.0 ** -29),
        ('i0', [(137, 8), (151, 24)], True, 2.0 ** -31),
        ('crc', [(181, 16)], True, 2.0 ** -5),
        ('omega', [(197, 8), (211, 24)], True, 2.0 ** -31),
        ('omegadot', [(241, 24)], True, 2.0 ** -43),
        ('iode3', [(271, 8)], False, 1.0),
        ('idot', [(279, 14)], True, 2.0 ** -43)],
}
# fields in semicircles (x pi to get radians)
SEMICIRCLE = {'dn', 'm0', 'omega0', 'i0', 'omega', 'omegadot', 'idot'}


def quantize_eph(eph):
    """Round an ephemeris (dict of floats, angles in radians) to what the message can carry,
    returning (integer fields per subframe, the ephemeris as the receiver will decode it)."""
    ints, out = {}, dict(eph)
    for sf, fields in EPH_FIELDS.items():
        for name, parts, signed, scale in fields:
            src = name[:-1] if name in ('iode2', 'iode3') else name
            v = eph[src]
            if name in SEMICIRCLE:
                v = v / GPS_PI
            n = sum(p[1] for p in parts)
            iv = int(round(v / scale))
            lo, hi = (-(1 << (n - 1)), (1 << (n - 1)) - 1) if signed else (0, (1 << n) - 1)
            assert lo <= iv <= hi, (name, v, iv)
            ints[name] = iv
            fv = iv * scale
            out[src] = fv * GPS_PI if name in SEMICIRCLE else fv
    return ints, out


def _put(bits, first, n, value):
    for k in range(n):
        bits[first - 1 + k] = (value >> (n - 1 - k)) & 1


def _get(bits, first, n):
    v = 0
    for k in range(n):
        v = (v << 1) | bits[first - 1 + k]
    return v


def subframe_data(sfid, tow_next, ints, rng=None):
    """The 240 source bits (10 words x 24) of a subframe before parity. tow_next is the HOW's
    17-bit TOW count: the GPS time of the NEXT subframe's start / 6 s."""
    bits = [0] * 300                       # use 1-based positions of the 300-bit frame
    _put(bits, 1, 8, 0x8B)                 # preamble
    _put(bits, 9, 14, 0x1234 & 0x3FFF)     # TLM message (anything)
    _put(bits, 31, 17, tow_next)
    _put(bits, 50, 3, sfid)
    if sfid in EPH_FIELDS:
        for name, parts, signed, scale in EPH_FIELDS[sfid]:
            n = sum(p[1] for p in parts)
            v = ints[name] & ((1 << n) - 1)
            shift = n
            for first, nb in parts:
                shift -= nb
                _put(bits, first, nb, (v >> shift) & ((1 << nb) - 1))
        if sfid == 2:
            _put(bits, 287, 1, 0)          # fit interval flag
    else:
        # subframes 4/5: almanac pages; the receiver doesn't use them, so filler with a
        # valid data ID / SV ID layout and pseudo-random content
        rng = rng or np.random.default_rng(sfid * 1000 + tow_next)
        _put(bits, 61, 2, 1)
        _put(bits, 63, 6, 0)
        for w in range(3, 11):
            first = 30 * (w - 1) + 1
            for k in range(24):
                if first + k > 68 and not (w == 10 and k >= 22):
                    bits[first - 1 + k] = int(rng.integers(0, 2))
    return bits


def encode_subframe(sfid, tow_next, ints, prev_d29, prev_d30, rng=None):
    """Return the 300 transmitted bits of a subframe; words 2 and 10 get their two 't' bits
    solved so that their D29 and D30 are 0 (as the spec requires)."""
    data = subframe_data(sfid, tow_next, ints, rng)
    out = []
    d29s, d30s = prev_d29, prev_d30
    for w in range(10):
        d = data[30 * w: 30 * w + 24]
        if w in (1, 9):
            for t in range(4):
                d[22], d[23] = t >> 1, t & 1
                p = parity(d, d29s, d30s)
                if p[4] == 0 and p[5] == 0:
                    break
            else:
                raise AssertionError('no t bits')
        tw = encode_word(d, d29s, d30s)
        out += tw
        d29s, d30s = tw[28], tw[29]
    return out


def decode_subframe(bits300, prev_d29, prev_d30):
    """300 received bits (already polarity-corrected so the preamble reads 0x8B) ->
    (dict of fields or None if any parity fails, subframe id, tow_next)."""
    src = [0] * 300
    d29s, d30s = prev_d29, prev_d30
    for w in range(10):
        word = bits300[30 * w: 30 * w + 30]
        d, ok = decode_word(word, d29s, d30s)
        if not ok:
            return None, None, None
        src[30 * w: 30 * w + 24] = d
        d29s, d30s = word[28], word[29]
    if _get(src, 1, 8) != 0x8B:
        return None, None, None
    tow_next = _get(src, 31, 17)
    sfid = _get(src, 50, 3)
    fields = {}
    if sfid in EPH_FIELDS:
        for name, parts, signed, scale in EPH_FIELDS[sfid]:
            v = 0
            n = 0
            for first, nb in parts:
                v = (v << nb) | _get(src, first, nb)
                n += nb
            if signed and v >= (1 << (n - 1)):
                v -= 1 << n
            fv = v * scale
            src_name = name[:-1] if name in ('iode2', 'iode3') else name
            fields[src_name if name not in ('iode2', 'iode3') else name] = \
                fv * GPS_PI if name in SEMICIRCLE else fv
    return fields, sfid, tow_next


# ---- satellite position and clock (IS-GPS-200 table 20-IV)
def wrap_week(dt):
    if dt > 302400.0:
        dt -= 604800.0
    elif dt < -302400.0:
        dt += 604800.0
    return dt


def sat_clock(eph, t_sv):
    """SV clock offset (s) for L1 C/A at SV time t_sv: af0..af2 + relativity - TGD.
    Returns (dt, the relativistic term)."""
    dt = wrap_week(t_sv - eph['toc'])
    _, _, _, ek = sat_pos(eph, t_sv - (eph['af0'] + eph['af1'] * dt))
    a = eph['sqrta'] ** 2
    rel = F_REL * eph['e'] * eph['sqrta'] * math.sin(ek)
    return eph['af0'] + eph['af1'] * dt + eph['af2'] * dt * dt + rel - eph['tgd'], rel


def sat_pos(eph, t):
    """ECEF position (m) of the satellite at GPS time t (seconds of week), in the ECEF frame
    of time t. Returns (x, y, z, eccentric anomaly)."""
    a = eph['sqrta'] ** 2
    n0 = math.sqrt(MU / a ** 3)
    tk = wrap_week(t - eph['toe'])
    n = n0 + eph['dn']
    mk = eph['m0'] + n * tk
    e = eph['e']
    ek = mk
    for _ in range(10):
        ek = mk + e * math.sin(ek)
    vk = math.atan2(math.sqrt(1 - e * e) * math.sin(ek), math.cos(ek) - e)
    phik = vk + eph['omega']
    s2, c2 = math.sin(2 * phik), math.cos(2 * phik)
    uk = phik + eph['cus'] * s2 + eph['cuc'] * c2
    rk = a * (1 - e * math.cos(ek)) + eph['crs'] * s2 + eph['crc'] * c2
    ik = eph['i0'] + eph['idot'] * tk + eph['cis'] * s2 + eph['cic'] * c2
    xp, yp = rk * math.cos(uk), rk * math.sin(uk)
    om = eph['omega0'] + (eph['omegadot'] - OMEGA_E) * tk - OMEGA_E * eph['toe']
    x = xp * math.cos(om) - yp * math.cos(ik) * math.sin(om)
    y = xp * math.sin(om) + yp * math.cos(ik) * math.cos(om)
    z = yp * math.sin(ik)
    return x, y, z, ek


def lla_to_ecef(lat_deg, lon_deg, h):
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    e2 = WGS84_F * (2 - WGS84_F)
    n = WGS84_A / math.sqrt(1 - e2 * math.sin(lat) ** 2)
    return np.array([(n + h) * math.cos(lat) * math.cos(lon),
                     (n + h) * math.cos(lat) * math.sin(lon),
                     (n * (1 - e2) + h) * math.sin(lat)])


def ecef_to_lla(p):
    x, y, z = p
    e2 = WGS84_F * (2 - WGS84_F)
    lon = math.atan2(y, x)
    r = math.hypot(x, y)
    lat = math.atan2(z, r * (1 - e2))
    h = 0.0
    for _ in range(8):
        n = WGS84_A / math.sqrt(1 - e2 * math.sin(lat) ** 2)
        h = r / math.cos(lat) - n
        lat = math.atan2(z, r * (1 - e2 * n / (n + h)))
    return math.degrees(lat), math.degrees(lon), h


def enu_error(p, truth):
    """East, north, up error (m) of ECEF p against ECEF truth."""
    lat, lon, _ = ecef_to_lla(truth)
    la, lo = math.radians(lat), math.radians(lon)
    d = np.asarray(p) - np.asarray(truth)
    e = -math.sin(lo) * d[0] + math.cos(lo) * d[1]
    n = -math.sin(la) * math.cos(lo) * d[0] - math.sin(la) * math.sin(lo) * d[1] + math.cos(la) * d[2]
    u = math.cos(la) * math.cos(lo) * d[0] + math.cos(la) * math.sin(lo) * d[1] + math.sin(la) * d[2]
    return e, n, u


def elevation(sat, rx):
    lat, lon, _ = ecef_to_lla(rx)
    e, n, u = enu_error(sat, rx)
    return math.degrees(math.atan2(u, math.hypot(e, n)))

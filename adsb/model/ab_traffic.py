"""Made-up 1090 MHz traffic as an rtl_sdr would record it: 8-bit unsigned I/Q at 2.4 Msps.

Written apart from ab_model.py (its own CRC, CPR encoder with the float NL formula, message
layouts from the ICAO Annex 10 / DO-260 field tables) so the model is checked against something
it didn't write itself.

The radio: each reply is drawn on a 48 MHz grid (0.5 us pulses with 50 ns edges), turned by the
transponder's carrier offset and a random phase, low-pass filtered (the receiver's +-1.1 MHz),
and picked every 20th point at the reply's own time (so the 2.4 Msps samples fall anywhere in the
pulses); complex Gaussian noise; rounded and clipped to 0..255 round 127.5.

SNR here = the pulse's amplitude squared over the noise power (both I and Q), in dB.

Scenarios:
  single(...)    DF17 messages at one SNR, one at a time (sensitivity)
  pairs(...)     two messages overlapping by a chosen delay and power ratio
  airspace(...)  aircraft flying straight lines round a receiver: position/velocity/identity
                 squitters at their real rates, all-call squitters, replies to interrogations
                 (DF4/5/20/21), Mode A/C replies (fruit), signal from range; with truth
  noise(...)     nothing but noise (and fruit): what a decoder accepts is false
"""
import math

import numpy as np

FS = 2_400_000
OS = 20                        # the drawing grid: 48 MHz
FF = FS * OS
NOISE = 5.0                    # noise standard deviation per I or Q, in LSB
GEN = 0x1FFF409                # x^24 + ... (the 25-bit generator)


# ---- bits ----------------------------------------------------------------------------------------------------
def crc(bits):
    """remainder of bits x^24 mod the Mode S generator (long division, as Annex 10 writes it)"""
    r = list(bits) + [0] * 24
    g = [(GEN >> (24 - i)) & 1 for i in range(25)]
    for i in range(len(bits)):
        if r[i]:
            for j in range(25):
                r[i + j] ^= g[j]
    v = 0
    for b in r[-24:]:
        v = (v << 1) | b
    return v


def tobits(v, n):
    return [(v >> (n - 1 - i)) & 1 for i in range(n)]


def hexs(bits):
    return "".join("%02x" % int("".join(map(str, bits[i:i + 8])), 2) for i in range(0, len(bits), 8))


def with_pi(head, addr_xor=0):
    return head + tobits(crc(head) ^ addr_xor, 24)


def df17(icao, me, ca=5, df=17):
    return with_pi(tobits(df, 5) + tobits(ca, 3) + tobits(icao, 24) + me)


def df11(icao, ca=5):
    return with_pi(tobits(11, 5) + tobits(ca, 3) + tobits(icao, 24))


def df_reply(df, icao, code13, mb=None):
    """DF4/5 (short) or DF20/21 (long, with a 56-bit MB field): AP = parity XOR address"""
    head = tobits(df, 5) + tobits(0, 3) + tobits(0, 5) + tobits(0, 6) + tobits(code13, 13)
    if mb is not None:
        head += mb
    return with_pi(head, icao)


CHARS = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######"


def me_ident(call, cat=3, tc=4):
    call = (call + "        ")[:8]
    return tobits(tc, 5) + tobits(cat, 3) + sum((tobits(CHARS.index(c), 6) for c in call), [])


def enc_alt12(ft):
    n = int(round((ft + 1000) / 25.0))
    n = max(0, min(n, 2047))
    return ((n >> 4) << 5) | (1 << 4) | (n & 0xF)


def enc_alt13(ft):
    n = int(round((ft + 1000) / 25.0))
    n = max(0, min(n, 2047))
    return ((n >> 5) << 7) | (((n >> 4) & 1) << 5) | (1 << 4) | (n & 0xF)


def enc_id13(sq):
    """'7421' -> the 13-bit ID field, C1 A1 C2 A2 C4 A4 X B1 D1 B2 D2 B4 D4"""
    a, b, c, d = (int(x) for x in sq)
    bit = lambda v, k: (v >> k) & 1
    return int("".join(str(x) for x in (bit(c, 0), bit(a, 0), bit(c, 1), bit(a, 1), bit(c, 2), bit(a, 2), 0,
                                        bit(b, 0), bit(d, 0), bit(b, 1), bit(d, 1), bit(b, 2), bit(d, 2))), 2)


def nl_float(lat):
    if abs(lat) >= 87.0:
        return 1
    if lat == 0:
        return 59
    nz = 15
    a = 1 - math.cos(math.pi / (2 * nz))
    b = math.cos(math.radians(lat)) ** 2
    return int(math.floor(2 * math.pi / math.acos(1 - a / b)))


def cpr_encode(lat, lon, odd):
    """airborne CPR (17 bits), the textbook formulas in floating point"""
    i = 1 if odd else 0
    dlat = 360.0 / (60 - i)
    yz = math.floor(131072 * ((lat % dlat) / dlat) + 0.5)
    rlat = dlat * (yz / 131072.0 + math.floor(lat / dlat))
    ni = max(nl_float(rlat) - i, 1)
    dlon = 360.0 / ni
    xz = math.floor(131072 * ((lon % dlon) / dlon) + 0.5)
    return int(yz) & 0x1FFFF, int(xz) & 0x1FFFF


def me_pos(lat, lon, ft, odd, tc=11):
    y, x = cpr_encode(lat, lon, odd)
    return tobits(tc, 5) + tobits(0, 2) + [0] + tobits(enc_alt12(ft), 12) + [0] + [1 if odd else 0] + \
        tobits(y, 17) + tobits(x, 17)


def me_vel(ve, vn, vr_fpm):
    """ground speed subtype 1 (2 above 1000 kt a component): east, north knots; ft/min"""
    st = 2 if max(abs(ve), abs(vn)) > 1000 else 1
    sc = 4 if st == 2 else 1
    vew = min(int(round(abs(ve) / sc)) + 1, 1023)
    vns = min(int(round(abs(vn) / sc)) + 1, 1023)
    vr = min(int(round(abs(vr_fpm) / 64.0)) + 1, 511)
    return tobits(19, 5) + tobits(st, 3) + [0, 0] + tobits(0, 3) + [1 if ve < 0 else 0] + tobits(vew, 10) + \
        [1 if vn < 0 else 0] + tobits(vns, 10) + [0] + [1 if vr_fpm < 0 else 0] + tobits(vr, 9) + [0, 0] + \
        [0] + tobits(0, 7)


def me_air(heading, tas):
    """airspeed subtype 3: magnetic heading, true airspeed"""
    h = int(round(heading / 360.0 * 1024)) % 1024
    return tobits(19, 5) + tobits(3, 3) + [0, 0] + tobits(0, 3) + [1] + tobits(h, 10) + [1] + \
        tobits(min(int(tas) + 1, 1023), 10) + [0, 0] + tobits(0, 9) + [0, 0, 0] + tobits(0, 7)


# ---- the radio -----------------------------------------------------------------------------------------------
def _lowpass(cut=1.1e6, ntap=241):
    n = np.arange(ntap) - (ntap - 1) / 2
    h = np.sinc(2 * cut / FF * n) * np.kaiser(ntap, 6.0)
    return h / h.sum()


LP = _lowpass()
EDGE = 2                       # grid points of each pulse edge (~42 ns)


def pulses_ppm(bits):
    """(start, width) in microseconds of a Mode S reply's pulses"""
    out = [(0.0, 0.5), (1.0, 0.5), (3.5, 0.5), (4.5, 0.5)]
    for k, b in enumerate(bits):
        out.append((8.0 + k + (0.0 if b else 0.5), 0.5))
    return out


def pulses_ac(code12, spi=False):
    """a Mode A/C reply: F1, the 12 code pulses (X left out), F2, each 0.45 us, 1.45 us apart"""
    pos = [0, 1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 12, 13, 14]       # F1 C1 A1 C2 A2 C4 A4 (X) B1 D1 B2 D2 B4 D4
    out = [(0.0, 0.45), (14 * 1.45, 0.45)]
    for k in range(12):
        if (code12 >> (11 - k)) & 1:
            out.append((pos[k + 1] * 1.45, 0.45))
    if spi:
        out.append((24.65, 0.45))
    return out


def envelope(pl, offset_pts):
    """the pulses on the 48 MHz grid, starting offset_pts in"""
    end = max(s + w for s, w in pl)
    n = offset_pts + int(math.ceil(end * 48)) + 4
    e = np.zeros(n, np.float64)
    ramp = np.linspace(0, 1, EDGE + 2)[1:-1]
    for s, w in pl:
        a = offset_pts + int(round(s * 48))
        b = a + int(round(w * 48))
        e[a:b] = 1.0
        e[a:a + EDGE] = ramp
        e[b - EDGE:b] = ramp[::-1]
    return e


def render(pl, t_fine, amp, fofs, phase):
    """a reply at grid point t_fine -> (first sample index, complex samples at 2.4 Msps)"""
    pad = len(LP)
    first = (t_fine - pad) // OS                        # the first output sample
    off = t_fine - first * OS
    e = envelope(pl, off)
    tt = np.arange(len(e)) / FF
    x = amp * e * np.exp(1j * (2 * np.pi * fofs * tt + phase))
    x = np.concatenate([x, np.zeros(pad)])
    y = np.convolve(x, LP, mode="same")[::OS]
    return int(first), y


class Air:
    """the air: replies kept as events, drawn chunk by chunk with noise and the 8-bit converter"""

    CHUNK = 1 << 20

    def __init__(self, seconds, seed=1, noise=NOISE):
        self.n = int(round(seconds * FS))
        self.rng = np.random.default_rng(seed)
        self.noise = noise
        self.ev = []               # (t_fine, pulses, amp, fofs, phase)
        self.truth = []

    def amp_of(self, snr_db):
        return math.sqrt(2) * self.noise * 10 ** (snr_db / 20.0)

    def add(self, t_us, pl, snr_db, fofs=None, kind="S", bits=None, icao=None, extra=None):
        t_fine = int(round(t_us * 48))
        if fofs is None:
            fofs = self.rng.uniform(-150e3, 150e3)
        self.ev.append((t_fine, pl, self.amp_of(snr_db), fofs, self.rng.uniform(0, 2 * np.pi)))
        if kind == "S":
            self.truth.append(dict(tick=t_fine / 4.0, bits=bits, snr=snr_db, icao=icao, **(extra or {})))

    def msg(self, t_us, bits, snr_db, **kw):
        self.add(t_us, pulses_ppm(bits), snr_db, bits=bits, **kw)

    def chunks(self):
        """8-bit I/Q (I first) in pieces of CHUNK samples"""
        ev = sorted(self.ev, key=lambda e: e[0])
        k = 0
        carry = np.zeros(0, np.complex128)
        nrng = np.random.default_rng(self.rng.integers(1 << 62))
        for s0 in range(0, self.n, self.CHUNK):
            s1 = min(s0 + self.CHUNK, self.n)
            buf = np.zeros(s1 - s0 + 8192, np.complex128)
            buf[:len(carry)] += carry
            while k < len(ev) and (ev[k][0] - len(LP)) // OS < s1:
                t, pl, amp, f, ph = ev[k]
                first, y = render(pl, t, amp, f, ph)
                a = first - s0
                if a < 0:
                    y = y[-a:]
                    a = 0
                buf[a:a + len(y)] += y
                k += 1
            carry = buf[s1 - s0:].copy()
            n = s1 - s0
            s = buf[:n] + self.noise * (nrng.standard_normal(n) + 1j * nrng.standard_normal(n))
            out = np.empty(2 * n, np.uint8)
            out[0::2] = np.clip(np.round(127.5 + s.real), 0, 255).astype(np.uint8)
            out[1::2] = np.clip(np.round(127.5 + s.imag), 0, 255).astype(np.uint8)
            yield out

    def iq(self):
        return np.concatenate(list(self.chunks()))


# ---- scenarios ----------------------------------------------------------------------------------------------
def rand_icao(rng):
    return int(rng.integers(0x100000, 0xFFFFFF))


def rand_call(rng):
    al = "".join(rng.choice(list("ABCDEFGHIJKLMNOPQRSTUVWXYZ"), 3))
    return al + str(int(rng.integers(1, 9999)))


def single(snr_db, n=1000, seed=1, spacing_us=400.0, planes=16):
    """n DF17 messages (identity, position, velocity in turn) from a few aircraft, one at a time,
    each at snr_db; every aircraft first sends a clean strong DF11 so its address is known"""
    rng = np.random.default_rng(seed)
    secs = (n + planes + 4) * spacing_us * 1e-6 + 0.002
    air = Air(secs, seed=seed + 1000)
    acs = [dict(icao=rand_icao(rng), call=rand_call(rng), lat=rng.uniform(46, 49), lon=rng.uniform(-124, -120),
                ft=rng.uniform(2000, 40000), ve=rng.uniform(-400, 400), vn=rng.uniform(-400, 400))
           for _ in range(planes)]
    t = 100.0
    for a in acs:
        air.msg(t, df11(a["icao"]), 30.0, icao=a["icao"], kind="S", extra=dict(warm=1))
        t += spacing_us
    for k in range(n):
        a = acs[k % planes]
        w = k // planes % 4
        if w == 0:
            me = me_ident(a["call"])
        elif w in (1, 2):
            me = me_pos(a["lat"], a["lon"], a["ft"], w == 2)
        else:
            me = me_vel(a["ve"], a["vn"], 0)
        air.msg(t + rng.uniform(0, 20), df17(a["icao"], me), snr_db, icao=a["icao"])
        t += spacing_us
    return air


def pairs(delay_us, ratio_db, n=300, seed=3, base_snr=20.0, spacing_us=600.0):
    """n pairs: message A at base_snr, message B delay_us later at base_snr + ratio_db"""
    rng = np.random.default_rng(seed)
    air = Air((n + 2) * spacing_us * 1e-6 + 0.002, seed=seed + 2000)
    t = 100.0
    for k in range(n):
        ia, ib = rand_icao(rng), rand_icao(rng)
        mea = me_pos(rng.uniform(46, 49), rng.uniform(-124, -120), rng.uniform(2000, 40000), k & 1)
        meb = me_vel(rng.uniform(-400, 400), rng.uniform(-400, 400), 0)
        air.msg(t, df17(ia, mea), base_snr, icao=ia, extra=dict(which="A"))
        air.msg(t + delay_us, df17(ib, meb), base_snr + ratio_db, icao=ib, extra=dict(which="B"))
        t += spacing_us
    return air


def noise(seconds, seed=5, fruit_rate=0.0, fruit_snr=(5, 30)):
    rng = np.random.default_rng(seed)
    air = Air(seconds, seed=seed + 3000)
    add_fruit(air, rng, seconds, fruit_rate, fruit_snr)
    return air


def add_fruit(air, rng, seconds, rate, snr_rng):
    nf = rng.poisson(rate * seconds)
    for t in rng.uniform(0, seconds * 1e6 - 30, nf):
        air.add(t, pulses_ac(int(rng.integers(0, 4096)), spi=rng.random() < 0.05), rng.uniform(*snr_rng), kind="AC")


NM = 1852.0


def airspace(seconds, n_ac=100, seed=7, lat0=47.45, lon0=-122.31, r_nm=200.0, ref_snr=45.0,
             fruit_rate=3000.0, interrog=2.0):
    """aircraft round the receiver (lat0, lon0) out to r_nm; amplitude ~ 1 / range, ref_snr at
    10 NM (plus a +-4 dB antenna/aircraft spread); returns (air, aircraft list with paths)"""
    rng = np.random.default_rng(seed)
    air = Air(seconds, seed=seed + 4000)
    acs = []
    for _ in range(n_ac):
        r = r_nm * math.sqrt(rng.uniform(0.002, 1.0))
        b = rng.uniform(0, 2 * math.pi)
        hdg = rng.uniform(0, 360)
        gs = rng.uniform(140, 520)
        ft = float(rng.choice([rng.uniform(1500, 12000), rng.uniform(12000, 41000)]))
        acs.append(dict(icao=rand_icao(rng), call=rand_call(rng), sq="%d%d%d%d" % tuple(rng.integers(0, 8, 4)),
                        lat=lat0 + r * math.cos(b) / 60.0,
                        lon=lon0 + r * math.sin(b) / 60.0 / math.cos(math.radians(lat0)),
                        hdg=hdg, gs=gs, ft=ft, vr=float(rng.choice([0, 0, 0, rng.uniform(-2500, 2500)])),
                        gain=rng.uniform(-4, 4)))

    def state(a, t):
        d = a["gs"] * t / 3600.0                   # NM
        lat = a["lat"] + d * math.cos(math.radians(a["hdg"])) / 60.0
        lon = a["lon"] + d * math.sin(math.radians(a["hdg"])) / 60.0 / math.cos(math.radians(a["lat"]))
        return lat, lon, a["ft"] + a["vr"] * t / 60.0

    def snr(a, lat, lon):
        dn = math.hypot((lat - lat0) * 60, (lon - lon0) * 60 * math.cos(math.radians(lat0)))
        return ref_snr - 20 * math.log10(max(dn, 1.0) / 10.0) + a["gain"]

    def sched(period, jit):
        t = rng.uniform(0, period)
        out = []
        while t < seconds:
            out.append(t)
            t += period + rng.uniform(-jit, jit)
        return out

    for a in acs:
        ve = a["gs"] * math.sin(math.radians(a["hdg"]))
        vn = a["gs"] * math.cos(math.radians(a["hdg"]))
        ev = []
        odd = int(rng.integers(0, 2))
        for t in sched(0.5, 0.1):
            ev.append((t, "pos", odd))
            odd ^= 1
        ev += [(t, "vel", 0) for t in sched(0.5, 0.1)]
        ev += [(t, "id", 0) for t in sched(5.0, 0.2)]
        ev += [(t, "acq", 0) for t in sched(1.0, 0.2)]
        nrep = rng.poisson(interrog * seconds)
        ev += [(float(t), "rep", int(rng.integers(0, 4))) for t in rng.uniform(0, seconds, nrep)]
        for t, kind, x in ev:
            lat, lon, ft = state(a, t)
            if kind == "pos":
                bits = df17(a["icao"], me_pos(lat, lon, ft, x))
            elif kind == "vel":
                bits = df17(a["icao"], me_vel(ve, vn, a["vr"]))
            elif kind == "id":
                bits = df17(a["icao"], me_ident(a["call"]))
            elif kind == "acq":
                bits = df11(a["icao"])
            else:
                df = (4, 5, 20, 21)[x]
                code = enc_alt13(ft) if df in (4, 20) else enc_id13(a["sq"])
                mb = [int(v) for v in rng.integers(0, 2, 56)] if df >= 20 else None
                bits = df_reply(df, a["icao"], code, mb)
            tu = t * 1e6
            if tu + 130 >= seconds * 1e6:
                continue
            air.msg(tu, bits, snr(a, lat, lon), icao=a["icao"], extra=dict(kind=kind, lat=lat, lon=lon, ft=ft))
    add_fruit(air, rng, seconds, fruit_rate, (0, 35))
    for a in acs:
        a["state"] = state
    return air, acs

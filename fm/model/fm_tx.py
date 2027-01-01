"""A made-up FM broadcast band, as the PC streams it to the board (floating point, the "air").

Each station: audio L/R -> 15 kHz low-pass -> pre-emphasis (50 or 75 us) -> stereo multiplex
(L+R, 19 kHz pilot, L-R on 38 kHz, RDS on 57 kHz) -> FM with 75 kHz peak deviation, placed at its
offset in a 2.048 MHz wide band. Stations are summed, each through its own multipath (delayed,
attenuated, optionally moving copies), noise is added, and the lot is quantized to 8-bit unsigned
I/Q (the rtl_sdr format: byte = 127.5 + 127.5 x).

The multiplex is built at 228 kHz (12 samples per pilot cycle, 192 per RDS bit) and resampled to
2.048 MHz before the FM modulator.

RDS (IEC 62106 / EN 50067): 26-bit blocks (16 data + 10 check bits, offset words A B C C' D),
groups 0A (programme service name), 2A (radiotext) and 4A (clock time), differential coding,
biphase symbols shaped by H(f) = cos(pi f td / 4), 1187.5 bit/s, carrier 3 x 19 kHz.
"""
import numpy as np
from scipy import signal

FS = 2_048_000           # the band's sample rate
FS_MPX = 228_000         # the multiplex is built here
F_PILOT = 19_000
RDS_RATE = 1187.5
DEV = 75_000             # peak deviation for a multiplex of 1.0

# ---- RDS -----------------------------------------------------------------------------------------
G_POLY = 0x5B9           # x^10 + x^8 + x^7 + x^5 + x^4 + x^3 + 1
OFFSETS = dict(A=0x0FC, B=0x198, C=0x168, Cp=0x350, D=0x1B4)


def crc10(m16):
    """the 10 check bits of a 16-bit message (before the offset)"""
    r = m16 << 10
    for k in range(25, 9, -1):
        if r >> k & 1:
            r ^= G_POLY << (k - 10)
    return r


def block(m16, off):
    return (m16 << 10) | (crc10(m16) ^ OFFSETS[off])


def rds_text(s, n):
    b = s.encode("latin-1")[:n]
    if len(b) < n:
        b = b + b"\r" if n == 64 else b
        b = b + b" " * (n - len(b))
    return b


class RdsEncoder:
    """the group sequence of one station: 0A x4 (whole PS name), 2A x2, ..., a 4A every ct_every"""

    def __init__(self, pi=0xD3C4, ps="RADIO 1", rt="", pty=10, tp=1, ct=None, ct_every=600, seq=None):
        self.pi, self.pty, self.tp = pi, pty, tp
        self.ps = rds_text(ps, 8)
        self.rt = rds_text(rt, 64) if rt else None
        self.rt_segs = (min(64, len(rt.encode("latin-1")) + 1) + 3) // 4 if rt else 0
        self.ct = ct                      # (mjd, hour, minute, offset in half hours) or None
        self.ct_every = ct_every
        self.seq = seq
        self.n = 0
        self.rt_i = 0
        self.ps_i = 0                     # the next PS segment (its own count: clock time groups don't skip one)
        self.ab = 0
        self.groups = []                  # every group sent: (A, B, C, D, version B)

    def set_rt(self, rt):
        self.rt = rds_text(rt, 64)
        self.rt_segs = (min(64, len(rt.encode("latin-1")) + 1) + 3) // 4
        self.rt_i = 0
        self.ab ^= 1

    def next_group(self):
        k = self.n
        self.n += 1
        b_common = (self.tp << 10) | (self.pty << 5)
        if self.ct is not None and k % self.ct_every == 0:
            mjd, hh, mm, off = self.ct
            sign = 1 if off < 0 else 0
            b = (4 << 12) | b_common | ((mjd >> 15) & 3)
            c = ((mjd & 0x7FFF) << 1) | (hh >> 4)
            d = ((hh & 15) << 12) | (mm << 6) | (sign << 5) | (abs(off) & 31)
        elif self.rt is not None and k % 6 >= 4:
            seg = self.rt_i
            self.rt_i = (self.rt_i + 1) % self.rt_segs
            b = (2 << 12) | b_common | (self.ab << 4) | seg
            t = self.rt[4 * seg:4 * seg + 4]
            c = (t[0] << 8) | t[1]
            d = (t[2] << 8) | t[3]
        else:
            seg = self.ps_i
            self.ps_i = (self.ps_i + 1) % 4
            b = (0 << 12) | b_common | (0 << 4) | (1 << 3) | (0 << 2) | seg   # TA 0, MS music, DI bits 0
            c = 0xE0CD                                                       # AF: no AF list
            d = (self.ps[2 * seg] << 8) | self.ps[2 * seg + 1]
        g = (self.pi, b, c, d)
        self.groups.append(g)
        return g

    def bits(self, n_bits):
        """n_bits data bits (whole groups, then cut), MSB first per block"""
        out = []
        while len(out) < n_bits:
            a, b, c, d = self.next_group()
            for m, off in ((a, "A"), (b, "B"), (c, "C"), (d, "D")):
                w = block(m, off)
                out += [(w >> (25 - i)) & 1 for i in range(26)]
        return np.array(out[:n_bits], np.int8)


def rds_pulse(sps):
    """the impulse response of H(f) = cos(pi f td / 4), |f| < 2/td, at sps samples per bit"""
    n = 8 * sps
    t = (np.arange(n) - n / 2) / sps           # in bits
    f = np.linspace(-2.0, 2.0, 4001)           # in 1/td
    H = np.cos(np.pi * f / 4)
    h = np.trapezoid(H[None, :] * np.cos(2 * np.pi * f[None, :] * t[:, None]), f, axis=1)
    return h / np.abs(h).max()


def rds_wave(bits, n_out, sps=192):
    """the RDS baseband (real, peak about 1) at FS_MPX for the data bits: differential coding, then
    biphase impulses (+1 at the bit start, -1 half a bit later for a 1; the reverse for a 0), shaped"""
    d = np.zeros(len(bits), np.int8)
    prev = 0
    for i, b in enumerate(bits):
        prev ^= int(b)
        d[i] = prev
    imp = np.zeros(len(bits) * sps)
    s = 2.0 * d - 1.0
    imp[0::sps] = s
    imp[sps // 2::sps] = -s
    p = rds_pulse(sps)
    w = signal.fftconvolve(imp, p)[len(p) // 2:]
    w = w[:n_out]
    if len(w) < n_out:
        w = np.concatenate([w, np.zeros(n_out - len(w))])
    return w / 1.0


# ---- audio ---------------------------------------------------------------------------------------
def lowpass15(x, fs=FS_MPX):
    sos = signal.butter(10, 15_000, fs=fs, output="sos")
    return signal.sosfiltfilt(sos, x)


def preemph(x, tau, fs=FS_MPX):
    """1 + s tau (a first difference at 228 kHz: 0.6 % off at 15 kHz)"""
    if not tau:
        return x
    return x + tau * fs * np.diff(x, prepend=x[0])


def tone(n, f, a=1.0, fs=FS_MPX, ph=0.0):
    return a * np.sin(2 * np.pi * f * np.arange(n) / fs + ph)


def music(n, seed, fs=FS_MPX):
    """a made-up stereo programme: plucked notes with harmonics panned across, a bass, hi-hat noise"""
    rng = np.random.default_rng(seed)
    L = np.zeros(n)
    R = np.zeros(n)
    t = np.arange(n) / fs
    beat = int(fs * 0.25)
    scale = [0, 2, 4, 7, 9, 12, 14, 16]
    for k in range(0, n, beat):
        m = min(n - k, int(fs * 0.9))
        tt = t[:m]
        env = np.exp(-tt * 5.0)
        note = 60 + scale[rng.integers(len(scale))]
        f0 = 440 * 2 ** ((note - 69) / 12)
        v = sum(np.sin(2 * np.pi * f0 * h * tt) / h ** 1.3 for h in range(1, 8) if f0 * h < 14_000)
        pan = rng.uniform(0, 1)
        L[k:k + m] += 0.25 * env * v * (1 - pan)
        R[k:k + m] += 0.25 * env * v * pan
        if (k // beat) % 4 == 0:
            fb = 440 * 2 ** ((note - 24 - 69) / 12)
            b = 0.35 * np.exp(-tt * 3) * np.sin(2 * np.pi * fb * tt)
            L[k:k + m] += b
            R[k:k + m] += b
        if (k // beat) % 2 == 1:
            hm = min(m, int(fs * 0.05))
            hh = rng.standard_normal(hm) * np.exp(-np.arange(hm) / fs * 60) * 0.08
            hh = np.diff(hh, prepend=0)
            L[k:k + hm] += hh * 0.7
            R[k:k + hm] += hh
    return L, R


# ---- a station -----------------------------------------------------------------------------------
class Station:
    """one transmitter. audio: (L, R) at FS_MPX, or None for silence. stereo False: mono, no pilot.
    rds: an RdsEncoder or None. level_db: its power at the receiver relative to the others'."""

    def __init__(self, offset, level_db=0.0, audio=None, stereo=True, rds=None, tau=50e-6,
                 audio_gain=0.87, pilot=0.09, rds_lvl=0.04, pilot_phase=0.0, multipath=(), dev=DEV):
        self.offset, self.level_db, self.audio, self.stereo, self.rds = offset, level_db, audio, stereo, rds
        self.tau, self.audio_gain, self.pilot, self.rds_lvl = tau, audio_gain, pilot, rds_lvl
        self.pilot_phase = pilot_phase
        self.multipath = multipath        # [(delay us, gain dB, phase rad, doppler Hz), ...] besides the direct path
        self.dev = dev

    def mpx(self, n):
        """the multiplex at FS_MPX, n samples; peak about audio_gain + pilot + rds_lvl"""
        t = np.arange(n) / FS_MPX
        if self.audio is None:
            L = R = np.zeros(n)
        else:
            L, R = self.audio
            L, R = L[:n], R[:n]
        L = preemph(lowpass15(L), self.tau)
        R = preemph(lowpass15(R), self.tau)
        L = np.clip(L, -1, 1)
        R = np.clip(R, -1, 1)
        th = 2 * np.pi * F_PILOT * t + self.pilot_phase
        g = self.audio_gain
        if self.stereo:
            x = g * ((L + R) / 2 + (L - R) / 2 * np.sin(2 * th)) + self.pilot * np.sin(th)   # ITU-R BS.450 phases
        else:
            x = g * (L + R) / 2
        if self.rds is not None:
            nb = int(np.ceil(n / FS_MPX * RDS_RATE)) + 8
            w = rds_wave(self.rds.bits(nb), n)
            x = x + self.rds_lvl * w * np.sin(3 * th)
        return x

    def iq(self, n_band, t0=0.0):
        """complex baseband at FS, placed at offset, with multipath, unit power for the direct path"""
        n_m = int(np.ceil(n_band * FS_MPX / FS)) + 64
        m = self.mpx(n_m)
        mb = signal.resample_poly(m, 512, 57)[:n_band]
        ph = 2 * np.pi * self.dev * np.cumsum(mb) / FS
        t = t0 + np.arange(n_band) / FS
        z = np.exp(1j * (ph + 2 * np.pi * self.offset * t))
        out = z.copy()
        for dly_us, g_db, p0, fd in self.multipath:
            d = dly_us * 1e-6 * FS
            di = int(np.floor(d))
            fr = d - di
            zz = np.concatenate([np.zeros(di + 1, complex), z])[:n_band + 1]
            zd = (1 - fr) * zz[1:] + fr * zz[:-1]            # linear fractional delay
            # the delayed copy also arrives with the carrier phase it had dly earlier (in the offset term)
            out = out + 10 ** (g_db / 20) * np.exp(1j * (p0 + 2 * np.pi * fd * t)) * zd
        return out * 10 ** (self.level_db / 20)


def band(stations, secs, cnr_db=None, ref=0, noise_dbfs=None, full=None, seed=1, clip=True):
    """the band at FS as complex floats and as 8-bit unsigned I/Q bytes.
    cnr_db: noise so that station `ref` has this carrier-to-noise ratio in 200 kHz.
    full: the complex magnitude that maps to byte full scale (default: 4 x the rms, rtl_sdr-like)."""
    n = int(secs * FS)
    z = np.zeros(n, complex)
    for s in stations:
        z += s.iq(n)
    rng = np.random.default_rng(seed)
    if cnr_db is not None:
        p = 10 ** (stations[ref].level_db / 10)
        n0 = p / 10 ** (cnr_db / 10) / 200e3          # noise density
        sig = np.sqrt(n0 * FS / 2)
        z = z + sig * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    if full is None:
        full = 4.0 * np.sqrt(np.mean(np.abs(z) ** 2))
    x = z / full
    u = np.empty(2 * n, np.uint8)
    qi = np.round(127.5 + 127.5 * x.real)
    qq = np.round(127.5 + 127.5 * x.imag)
    u[0::2] = np.clip(qi, 0, 255)
    u[1::2] = np.clip(qq, 0, 255)
    return z, u, full


def demo_band(secs, seed=7, cnr_db=45.0, rds=True):
    """the demo band: centre 98.0 MHz, seven stations (one mono, one weak, one with multipath)"""
    n = int(secs * FS_MPX) + 64
    st = []
    names = [("-800", "JAZZ FM", "Smooth jazz all night long, commercial free", 5),
             ("-500", "CITY 97", "Traffic: A4 northbound slow near the bridge. More news at ten.", 1),
             ("-200", "ROCK 98", "Now playing: The Lattice Boltzmanns - Wind Tunnel (live)", 10),
             ("+100", "CLASSIC", "Bach: Brandenburg Concerto No. 3 in G major, BWV 1048", 14),
             ("+400", "TALK 98", "Call in now: is fixed point better than floating point?", 3),
             ("+600", "MONO AM", "", 0),
             ("+900", "FPGA FM", "Built in Verilog on a Nexys A7, no CPU inside.", 10)]
    levels = [-6, 0, -3, -10, -20, -8, -14]
    for k, ((off, ps, rt, pty), lv) in enumerate(zip(names, levels)):
        L, R = music(n, seed + k)
        enc = RdsEncoder(pi=0xD300 + k * 0x11, ps=ps, rt=rt, pty=pty, ct=(60676, 12, 34, 2)) if rds else None
        mp = [(3.0, -8.0, 1.0, 0.5)] if k == 4 else []
        st.append(Station(int(off) * 1000, lv, (L, R), stereo=(ps != "MONO AM"), rds=enc, multipath=mp))
    return st, band(st, secs, cnr_db=cnr_db, ref=1, seed=seed)

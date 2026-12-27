"""Bit-exact integer model of the polyphonic synthesizer (synth/rtl). Everything the RTL computes
is computed here the same way, with Python integers (floor shifts, explicit clamps), so the RTL
tests can compare every sample and every audio-pin bit.

Signal chain, one 48.8 kHz sample at a time (FS = 100 MHz / 2048):

  PS/2 bytes -> Keys (scan code set 2 -> note on/off, pedal, panic, octave)
             -> Synth: 16 voices, each  oscillator -> resonant filter -> x envelope  -> sum
             -> volume, clamp -> linear interpolation x32 -> 2nd-order delta-sigma -> AUD_PWM

Numbers: an oscillator's full scale is +-2**16 ("Q16": 65536 = 1.0). A phase is 32 bits, one
cycle = 2**32. The envelope level is 24 bits; its top 16 bits (lvl16) scale the voice.
"""
import math

import numpy as np

CLK = 100_000_000
DIV = 2048                       # clocks per sample
FS = CLK / DIV                   # 48828.125 Hz
NV = 16                          # voices
ONE = 1 << 16                    # Q16 1.0

# ---- note table: phase increment per sample, and the reciprocal for PolyBLEP ---------------
A4 = 440.0


def note_freq(n):
    return A4 * 2.0 ** ((n - 69) / 12.0)


def note_tables():
    inc, sh, rcp = [], [], []
    for n in range(128):
        i = int(round(note_freq(n) / FS * 2 ** 32))
        s = max(0, i.bit_length() - 17)          # i >> s is in [2**16, 2**17)
        inc.append(i)
        sh.append(s)
        rcp.append(int(round(2 ** 33 / (i >> s))))   # (2**16, 2**17]
    return inc, sh, rcp


INC, SH, RCP = note_tables()

# ---- sine table: 4096 points, Q16, read with linear interpolation --------------------------
SIN_LOG2 = 12
SINE = [int(round(math.sin(2 * math.pi * k / (1 << SIN_LOG2)) * ONE)) for k in range(1 << SIN_LOG2)]

# ---- waveforms (SW[2:0]) ---------------------------------------------------------------------
W_SINE, W_TRI, W_SAW, W_SQR, W_PUL, W_FM1, W_FM2, W_FM3 = range(8)
WAVE_NAMES = ["sine", "triangle", "saw", "square", "pulse 25%", "FM e-piano", "FM bell", "FM metal"]
# FM: modulator frequency ratio (Q7) and peak index (modulator swing in phase units per Q16 of the
# modulator: I radians -> I / 2pi * 2**16); the index follows the voice's envelope level
FM_RATIO = [128, 448, 181]                 # 1.0, 3.5, 1.414
FM_INDEX = [int(round(I / (2 * math.pi) * ONE)) for I in (1.5, 3.0, 2.5)]
FM_INC_SH = 7                              # inc2 = (inc >> 7) * ratio_q7

# ---- envelopes (SW[4:3]) ---------------------------------------------------------------------
L_MAX = (1 << 24) - 1
IDLE_TH = 1 << 12                          # a releasing voice below this (-72 dB) is free again
ENV_NAMES = ["organ", "pluck", "pad", "bell"]


def _arate(t):
    return int(math.ceil((1 << 24) / (t * FS)))


#           attack rate      decay shift  sustain                release shift
ENV = [dict(ar=_arate(0.002), kd=10, sus=L_MAX, kr=9),
       dict(ar=_arate(0.001), kd=14, sus=0, kr=11),
       dict(ar=_arate(0.400), kd=14, sus=int(0.7 * L_MAX), kr=15),
       dict(ar=_arate(0.0005), kd=16, sus=0, kr=15)]
ST_IDLE, ST_ATT, ST_DEC, ST_REL = range(4)

# ---- filter (Chamberlin state-variable low-pass) ---------------------------------------------
# SW[8:5] = 0: bypass; 1..15: cutoff from FC_HI down to FC_LO in equal ratios
FC_LO, FC_HI = 80.0, 7000.0
FC_HZ = [FC_HI * (FC_LO / FC_HI) ** ((c - 1) / 14.0) for c in range(1, 16)]
FCUT = [0] + [int(round(2 * math.sin(math.pi * fc / FS) * ONE)) for fc in FC_HZ]
F_MAX = int(0.9 * ONE)                     # stable for every q below ~1.03 (guide 53)
FENV = int(0.6 * ONE)                      # SW[11]: the envelope opens the filter by up to +0.6
QTAB = [int(round(q * ONE)) for q in (math.sqrt(2), 1.0, 0.5, 0.25)]   # SW[10:9] resonance
ST_W = 22                                  # filter states low, band: 22-bit signed
HI_W = 24                                  # high-pass node: 24-bit signed
Y_W = 20                                   # filter output: 20-bit signed

# ---- mixer and output ------------------------------------------------------------------------
VOL_SH = [3, 2, 4, 5]                      # SW[13:12]: normal, loud, soft, softer
OUT_LIM = 24575                            # 0.75 of the delta-sigma's full scale
DS_DIV = 64                                # clocks per delta-sigma step (1.5625 MHz)
DS_OSR = DIV // DS_DIV                     # 32 steps per sample
DS_FS = 32768
DS_W = 24

# ---- PS/2 keyboard ---------------------------------------------------------------------------
# Piano layout on two rows: Z S X D C V G B H N J M , L . ; /  (from C, base octave) and
# Q 2 W 3 E R 5 T 6 Y 7 U I 9 O 0 P [ = ]  (from C an octave up).
LOWER = [0x1A, 0x1B, 0x22, 0x23, 0x21, 0x2A, 0x34, 0x32, 0x33, 0x31, 0x3B, 0x3A,
         0x41, 0x4B, 0x49, 0x4C, 0x4A]
UPPER = [0x15, 0x1E, 0x1D, 0x26, 0x24, 0x2D, 0x2E, 0x2C, 0x36, 0x35, 0x3D, 0x3C,
         0x43, 0x46, 0x44, 0x45, 0x4D, 0x54, 0x55, 0x5B]
KEY_OFS = list(range(len(LOWER))) + [12 + i for i in range(len(UPPER))]   # key id -> semitones
NKEYS = len(KEY_OFS)                       # 37
SC_SPACE, SC_ESC = 0x29, 0x76
SC_LEFT, SC_RIGHT = 0x6B, 0x74             # after E0
K_NONE, K_NOTE, K_SPACE, K_ESC = range(4)
OCT_DEF, OCT_MAX = 3, 6                    # base note = 12 * (octave + 1): 3 -> C3 (MIDI 48)


def scan_map():
    m = [0] * 256
    for k, c in enumerate(LOWER + UPPER):
        m[c] = (K_NOTE << 6) | k
    m[SC_SPACE] = K_SPACE << 6
    m[SC_ESC] = K_ESC << 6
    return m


SCAN_MAP = scan_map()
KEY_OF_CHAR = {}
for _k, _ch in enumerate("zsxdcvgbhnjm,l.;/" + "q2w3er5t6y7ui9o0p[=]"):
    KEY_OF_CHAR[_ch] = _k
SC_OF_KEY = LOWER + UPPER

# engine events
EV_ON, EV_OFF, EV_PDOWN, EV_PUP, EV_PANIC = range(1, 6)


def ps2_frame(byte):
    """11 bits as the keyboard sends them: start 0, data LSB first, odd parity, stop 1."""
    d = [(byte >> i) & 1 for i in range(8)]
    return [0] + d + [1 - (sum(d) & 1)] + [1]


def make_codes(key):
    return [SC_OF_KEY[key]]


def break_codes(key):
    return [0xF0, SC_OF_KEY[key]]


class Keys:
    """Scan code bytes -> engine events. Ignores repeats of a held key (typematic)."""

    def __init__(self):
        self.ext = False
        self.brk = False
        self.held = [False] * NKEYS
        self.space = False
        self.octave = OCT_DEF

    def byte(self, b):
        """Returns a list of events: (EV_*, key, note)."""
        ev = []
        if b == 0xE0:
            self.ext = True
            return ev
        if b == 0xF0:
            self.brk = True
            return ev
        brk, ext = self.brk, self.ext
        self.brk = self.ext = False
        if ext:
            if not brk and b == SC_LEFT and self.octave > 0:
                self.octave -= 1
            if not brk and b == SC_RIGHT and self.octave < OCT_MAX:
                self.octave += 1
            return ev
        kind, k = SCAN_MAP[b] >> 6, SCAN_MAP[b] & 63
        if kind == K_NOTE:
            if not brk and not self.held[k]:
                self.held[k] = True
                ev.append((EV_ON, k, 12 * (self.octave + 1) + KEY_OFS[k]))
            elif brk and self.held[k]:
                self.held[k] = False
                ev.append((EV_OFF, k, 0))
        elif kind == K_SPACE:
            if not brk and not self.space:
                self.space = True
                ev.append((EV_PDOWN, 0, 0))
            elif brk and self.space:
                self.space = False
                ev.append((EV_PUP, 0, 0))
        elif kind == K_ESC and not brk:
            self.held = [False] * NKEYS        # a key stuck by a lost byte plays again at once
            ev.append((EV_PANIC, 0, 0))
        return ev

    def error(self):
        """A bad or cut-short frame: a byte was lost, so a pending E0/F0 prefix no longer
        belongs to the next byte (it would turn the next key press into a release)."""
        self.ext = self.brk = False


def clamp(v, w):
    lim = (1 << (w - 1)) - 1
    return max(-lim, min(lim, v))


def sine_interp(p):
    """sin(2 pi p / 2**32) in Q16, by table + linear interpolation (frac: 16 bits)."""
    i = p >> (32 - SIN_LOG2)
    fr = (p >> (16 - SIN_LOG2)) & 0xFFFF
    a = SINE[i]
    b = SINE[(i + 1) & ((1 << SIN_LOG2) - 1)]
    return a + (((b - a) * fr) >> 16)


def blep(p, inc, sh, rcp):
    """PolyBLEP correction of a saw at phase p (Q16), 0 away from the wrap."""
    nd = (-p) & 0xFFFFFFFF
    if p < inc:
        d, s = p, 1
    elif nd < inc:
        d, s = nd, -1
    else:
        return 0
    x = min(ONE, ((d >> sh) * rcp) >> 17)
    u = ONE - x
    c = (u * u) >> 16
    return c if s > 0 else -c


def saw(p, inc, sh, rcp, aa):
    v = (p >> 15) - ONE
    return v + blep(p, inc, sh, rcp) if aa else v


def osc(wave, aa, p, p2, inc, sh, rcp, lvl16):
    """One oscillator sample (Q16) from carrier phase p and modulator phase p2."""
    if wave == W_SINE:
        return sine_interp(p)
    if wave == W_TRI:
        return abs((p >> 14) - (1 << 17)) - ONE
    if wave == W_SAW:
        return saw(p, inc, sh, rcp, aa)
    if wave in (W_SQR, W_PUL):
        q = (p + (1 << 31 if wave == W_SQR else 1 << 30)) & 0xFFFFFFFF
        return (saw(p, inc, sh, rcp, aa) - saw(q, inc, sh, rcp, aa)) >> 1
    j = wave - W_FM1
    m = sine_interp(p2)
    idx = (FM_INDEX[j] * lvl16) >> 16
    return sine_interp((p + m * idx) & 0xFFFFFFFF)


def decode_sw(sw):
    c = (sw >> 5) & 15
    return dict(wave=sw & 7, env=(sw >> 3) & 3, cut=0 if c == 0 else FCUT[c],
                q=QTAB[(sw >> 9) & 3], fenv=(sw >> 11) & 1, vol=(sw >> 12) & 3,
                aa=not ((sw >> 15) & 1))


class Synth:
    def __init__(self):
        z = lambda: [0] * NV          # noqa: E731
        self.stage, self.ped, self.key, self.note = z(), z(), z(), z()
        self.ph, self.ph2, self.lvl, self.low, self.band = z(), z(), z(), z(), z()
        self.pedal = False
        self.clips = 0

    # ---- events (one per sample at most, before the voices) ----
    def event(self, ev):
        t, k, n = ev
        st = self.stage
        if t == EV_ON:
            v = next((i for i in range(NV) if st[i] != ST_IDLE and self.key[i] == k), None)
            if v is None:
                v = next((i for i in range(NV) if st[i] == ST_IDLE), None)
            if v is None:
                rel = [i for i in range(NV) if st[i] == ST_REL]
                pool = rel if rel else list(range(NV))
                v = min(pool, key=lambda i: (self.lvl[i], i))
            if st[v] == ST_IDLE:
                self.low[v] = self.band[v] = 0
            self.key[v], self.note[v], self.ped[v], st[v] = k, n, 0, ST_ATT
        elif t == EV_OFF:
            for i in range(NV):
                if self.key[i] == k and st[i] in (ST_ATT, ST_DEC) and not self.ped[i]:
                    if self.pedal:
                        self.ped[i] = 1
                    else:
                        st[i] = ST_REL
        elif t == EV_PDOWN:
            self.pedal = True
        elif t == EV_PUP:
            self.pedal = False
            for i in range(NV):
                if self.ped[i]:
                    self.ped[i] = 0
                    if st[i] != ST_IDLE:
                        st[i] = ST_REL
        elif t == EV_PANIC:
            self.pedal = False
            for i in range(NV):
                self.ped[i] = 0
                if st[i] != ST_IDLE:
                    st[i] = ST_REL

    def voice(self, v, c):
        """One voice for one sample: returns its output, updates its state."""
        n = self.note[v]
        inc, sh, rcp = INC[n], SH[n], RCP[n]
        lvl16 = self.lvl[v] >> 8
        x = osc(c["wave"], c["aa"], self.ph[v], self.ph2[v], inc, sh, rcp, lvl16)
        # filter
        if c["cut"] == 0:
            y = x
        else:
            f = c["cut"] + ((FENV * lvl16) >> 16 if c["fenv"] else 0)
            f = min(f, F_MAX)
            low = clamp(self.low[v] + ((f * self.band[v]) >> 16), ST_W)
            high = clamp(x - low - ((c["q"] * self.band[v]) >> 16), HI_W)
            band = clamp(self.band[v] + ((f * high) >> 16), ST_W)
            self.low[v], self.band[v] = low, band
            y = clamp(low, Y_W)
        out = (y * lvl16) >> 16
        # envelope
        e = ENV[c["env"]]
        L, st = self.lvl[v], self.stage[v]
        if st == ST_ATT:
            L += e["ar"]
            if L >= L_MAX:
                L, st = L_MAX, ST_DEC
        elif st == ST_DEC:
            if L > e["sus"]:
                L -= ((L - e["sus"]) >> e["kd"]) + 1
            elif L < e["sus"]:            # sustain raised by a switch change: climb back
                L += ((e["sus"] - L) >> e["kd"]) + 1
            if e["sus"] == 0 and L < IDLE_TH:
                L, st = 0, ST_IDLE
        elif st == ST_REL:
            L -= (L >> e["kr"]) + (1 if L > 0 else 0)
            if L < IDLE_TH:
                L, st = 0, ST_IDLE
        self.lvl[v], self.stage[v] = L, st
        if st == ST_IDLE:
            self.ped[v] = 0
        # phases
        self.ph[v] = (self.ph[v] + inc) & 0xFFFFFFFF
        if c["wave"] >= W_FM1:
            inc2 = (inc >> FM_INC_SH) * FM_RATIO[c["wave"] - W_FM1]
            self.ph2[v] = (self.ph2[v] + inc2) & 0xFFFFFFFF
        return out

    def step(self, sw, ev=None):
        if ev is not None:
            self.event(ev)
        c = decode_sw(sw)
        acc = 0
        for v in range(NV):
            if self.stage[v] != ST_IDLE:
                acc += self.voice(v, c)
        s = acc >> VOL_SH[c["vol"]]
        if s > OUT_LIM or s < -OUT_LIM:
            self.clips += 1
            s = max(-OUT_LIM, min(OUT_LIM, s))
        return s


def run(nsamp, events=None, sw=0, sw_changes=None, synth=None):
    """events: {sample index: event}; sw_changes: {sample index: new sw}. Returns int array."""
    events = events or {}
    sw_changes = sw_changes or {}
    s = synth or Synth()
    out = np.zeros(nsamp, dtype=np.int64)
    for t in range(nsamp):
        sw = sw_changes.get(t, sw)
        out[t] = s.step(sw, events.get(t))
    return out


def interp_ds(y, pre=DS_OSR):
    """Audio pin bits for sample stream y: `pre` zero steps before the first sample tick, then at
    tick t the interpolator holds prev = y[t-2], cur = y[t-1] and makes 32 steps
    x_k = (prev*32 + k*(cur - prev)) >> 5, k = 1..32, into the delta-sigma modulator."""
    ys = np.concatenate([[0, 0], np.asarray(y, dtype=np.int64)])
    xs = [np.zeros(pre, dtype=np.int64)]
    k = np.arange(1, DS_OSR + 1, dtype=np.int64)
    for t in range(len(y)):
        prev, cur = ys[t], ys[t + 1]
        xs.append((prev * DS_OSR + k * (cur - prev)) >> 5)
    return delta_sigma(np.concatenate(xs))


def delta_sigma(x):
    """2nd-order 1-bit delta-sigma; bit 1 = pin released (high)."""
    i1 = i2 = 0
    a = 1
    m = 1 << DS_W
    out = np.empty(len(x), dtype=np.uint8)
    for j, v in enumerate(x.tolist()):
        yfb = DS_FS if a else -DS_FS
        n1 = i1 + v - yfb
        n2 = i2 + n1 - yfb
        n1 = ((n1 + (m >> 1)) % m) - (m >> 1)          # 24-bit wrap, as the RTL
        n2 = ((n2 + (m >> 1)) % m) - (m >> 1)
        i1, i2 = n1, n2
        a = 1 if n2 >= 0 else 0
        out[j] = a
    return out


def analog(bits, fc=15000.0, fs_out=48000):
    """What the jack would play: bits (+-1) through a 4th-order Butterworth low pass (the board's
    filter; its cutoff isn't in Digilent's manual text, 15 kHz is an assumption), resampled."""
    from scipy import signal
    fs_ds = CLK / DS_DIV
    x = bits.astype(np.float64) * 2 - 1
    sos = signal.butter(4, fc, fs=fs_ds, output="sos")
    y = signal.sosfilt(sos, x)
    return signal.resample_poly(y, 384, 12500)[: int(len(y) * fs_out / fs_ds)] \
        if fs_out == 48000 else y

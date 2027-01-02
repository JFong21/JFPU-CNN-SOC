"""Bit-exact model of the talking keyboard's speech chain (tts/rtl): text -> words -> phonemes ->
frames of smoothed synthesizer parameters -> resonator coefficients -> 16,276 Hz samples -> x3 to
48.8 kHz for the audio jack.

  Front       characters in, phrases out: words, numbers, letter names, the exceptions dictionary,
              the letter-to-sound tree (tt_front.sv, tt_lts.sv, tt_dict.sv)
  Prosody     a phrase -> one frame of parameters every 80 samples: segment targets, durations,
              pitch, smoothing (tt_prosody.sv)
  coefs()     a frame -> the DSP's coefficient bank: resonator A, B, C from the frequency and
              bandwidth tables, gains from the dB table (tt_coef.sv)
  Dsp         the sample engine: a 24-bit register file, one multiplier, a microprogram
              (gen.program()) run once a sample (tt_dsp.sv)
  Up3         x3 polyphase interpolator to 48.8 kHz (tt_up.sv)

Every number here is an integer with the RTL's widths and rounding; tables come from gen.py.
"""
import numpy as np

import gen as G
import phonemes as P
import tables as T

FS = G.FS
SPF = G.SPF                           # samples per frame (80)


# ---- front end ------------------------------------------------------------------------------------
BT_NONE, BT_COMMA, BT_STOP, BT_QUEST = 0, 1, 2, 3
WMAX = 20                             # letters of a word (longer: cut into pieces)
DMAX = 6                              # digits of a number run
PMAX = G.PMAX                         # phonemes of a phrase


class Front:
    """bytes -> phrases. A phrase: dict(ph=[(code, word_start, function)], bt=boundary type, words=[...]).
    Bytes: ASCII; 0x80|c speaks c's letter (or digit) name; 0x0D / 0x0A end a sentence."""

    def __init__(self, tree=None, dic=None):
        if tree is None:
            tree, dic = T.shipped()
        self.tree, self.dic = tree, dic
        self.w, self.dg = [], []
        self.cur = []
        self.words = []
        self.out = []
        self.trace = []               # (word key, source 'D'/'T', phoneme codes) as tt_front reports them

    # -- pieces
    def _emit_word(self, key, letters):
        if key in self.dic:
            ph, fw = self.dic[key]
            codes = [T.code(p) for p in ph]
            src = "D"
        else:
            codes = [T.code(p) for p in T.lts_word(self.tree, letters)]
            fw, src = 0, "T"
        self.trace.append((key, src, codes))
        first = True
        for c in codes:
            if len(self.cur) >= PMAX:
                self._phrase(BT_COMMA)
            self.cur.append((c, 1 if first else 0, fw))
            first = False
        if codes:
            self.words.append(key)

    def _phrase(self, bt):
        if self.cur:
            self.out.append(dict(ph=self.cur, bt=bt, words=self.words))
        self.cur, self.words = [], []

    def _flush_word(self):
        w = "".join(self.w).rstrip("'")
        self.w = []
        if not w:
            return
        key = w if (len(w) > 1 or w in ("a", "i")) else "#" + w
        self._emit_word(key, w)

    def _flush_digits(self):
        d, self.dg = self.dg, []
        if not d:
            return
        if len(d) <= 4 and (d[0] != 0 or len(d) == 1):
            for w in number_words(d):
                self._emit_word(w, w)
        else:
            for k in d:
                self._emit_word(T.NUMBER_WORDS[k], T.NUMBER_WORDS[k])

    # -- the byte interface
    def feed(self, b):
        c = chr(b & 0x7F)
        if b & 0x80:
            self._flush_word()
            self._flush_digits()
            lc = c.lower()
            if "a" <= lc <= "z":
                self._emit_word("#" + lc, lc)
            elif "0" <= c <= "9":
                w = T.NUMBER_WORDS[ord(c) - 48]
                self._emit_word(w, w)
            self._phrase(BT_STOP)
            return
        if "A" <= c <= "Z":
            c = c.lower()
        if "a" <= c <= "z" or (c == "'" and self.w):
            if self.dg:
                self._flush_digits()
            if len(self.w) >= WMAX:
                self._flush_word()
            self.w.append(c)
        elif c == "'":
            self._flush_digits()
        elif "0" <= c <= "9":
            if self.w:
                self._flush_word()
            if len(self.dg) >= DMAX:
                self._flush_digits()
            self.dg.append(ord(c) - 48)
        else:
            self._flush_word()
            self._flush_digits()
            if c in ",;:":
                self._phrase(BT_COMMA)
            elif c in ".!\r\n":
                self._phrase(BT_STOP)
            elif c == "?":
                self._phrase(BT_QUEST)

    def text(self, s, end=True):
        for ch in s.encode("latin-1", "replace"):
            self.feed(ch)
        if end:
            self.feed(0x0D)
        out, self.out = self.out, []
        return out


def number_words(d):
    """digits (1..4, no leading zero unless alone) -> number words, without 'and'"""
    ones = T.NUMBER_WORDS
    d = [0] * (4 - len(d)) + list(d)
    th, h, t, o = d
    out = []
    if th == 0 and h == 0 and t == 0 and o == 0:
        return ["zero"]
    if th:
        out += [ones[th], "thousand"]
    if h:
        out += [ones[h], "hundred"]
    if t == 1:
        out.append(ones[10 + o])
    else:
        if t:
            out.append(ones[18 + t])          # twenty = index 20
        if o:
            out.append(ones[o])
    return out


# ---- prosody --------------------------------------------------------------------------------------
TRK = ["av", "ah", "af", "f1", "f2", "f3", "b1", "b2", "b3", "fz", "a2", "a3", "a4", "a5", "a6", "ab", "f0"]
RATE = dict(av=1, ah=0, af=0, f1=2, f2=2, f3=2, b1=1, b2=1, b3=1, fz=1, a2=0, a3=0, a4=0, a5=0, a6=0,
            ab=0, f0=2)
IDLE = dict(P.ZERO)
VOICED_C = ("B", "D", "G", "V", "DH", "Z", "ZH", "JH", "M", "N", "NG", "L", "R")
VOICELESS_C = ("P", "T", "K", "F", "TH", "S", "SH", "CH")
REST = dict(f1=500, f2=1400, f3=2500, b1=80, b2=100, b3=150, fz=272)     # the tracks at reset


def segs_of(code):
    """the segment list of a phoneme code (AH0 is the schwa)"""
    if code == T.code("AH0"):
        return P.SCHWA
    return P.PH[T.PHONES[code & 63]]


class Prosody:
    """frame engine. step() gives one frame of parameters (dict of TRK ints); phrases start at a frame
    boundary when the last one (and its pause) has finished. Switch settings: spd (frames x spd / 8),
    f0top (Hz at the start of a phrase)."""

    def __init__(self, spd=8, f0top=125):
        self.spd, self.f0top = spd, f0top
        self.queue = []
        self.tgt = dict(IDLE)
        self.tgt.update(REST)
        self.tgt["f0"] = f0top
        self.x = {k: (self.tgt[k] << 4) if k in REST else 0 for k in TRK}
        self.x["f0"] = 125 << 4                     # (the RTL resets to 125 Hz, whatever the switches)
        self.ph = None
        self.busy = False

    def push(self, phrase):
        self.queue.append(phrase)

    def abort(self):
        """Esc: the queue is dropped and the phrase stops at once; the tracks glide to rest"""
        self.queue = []
        self.busy = False

    # -- per phrase
    def _start(self, phrase):
        ph = phrase["ph"]
        n = len(ph)
        vow = [k for k, (c, _, _) in enumerate(ph) if T.PHONES[c & 63] in T.L.VOWELS]
        lv = vow[-1] if vow else n - 1
        acc = [k for k in vow if (ph[k][0] >> 6) == 1 and not ph[k][2]]
        nuc = acc[-1] if acc else (lv if vow else -1)
        self.ph, self.bt, self.n = ph, phrase["bt"], n
        self.l_spd, self.l_f0 = self.spd, self.f0top      # switches, latched for the phrase
        self.lv, self.nuc, self.acc = lv, nuc, set(acc)
        self.pi, self.si, self.left = -1, 0, 0       # phoneme, segment, frames left
        self.t = 0                                     # frames since the phrase started
        self.since_nuc = 0
        self.busy = True

    def _dur(self, k, s):
        d = s["d"]
        if not s["s"]:
            return d
        c = self.ph[k][0] if k < self.n else 0
        fs = 8
        if k < self.n and T.PHONES[c & 63] in T.L.VOWELS and c != T.code("AH0"):
            fs = 8 if (c >> 6) == 1 else (6 if (c >> 6) == 2 else 4)
            # before a voiced consonant in the same word a vowel is longer, before a voiceless one shorter
            if k + 1 < self.n and not self.ph[k + 1][1]:
                nc = T.PHONES[self.ph[k + 1][0] & 63]
                if nc in VOICED_C:
                    fs += fs >> 2
                elif nc in VOICELESS_C:
                    fs -= 0
        ff = 12 if (self.lv <= k < self.n) else 8
        return max(1, (d * fs * ff * self.l_spd) >> 9)

    def _segs(self, k):
        if k < self.n:
            return segs_of(self.ph[k][0])
        # the pause after the phrase
        return [dict(P.PH["PAU"][0], d=P.ms(150) if self.bt == BT_COMMA else P.ms(300))]

    def _load(self):
        """next segment's targets (frames left == 0)"""
        while True:
            if self.pi >= 0:
                segs = self._segs(self.pi)
                if self.si + 1 < len(segs):
                    self.si += 1
                    break
            self.pi += 1
            self.si = 0
            if self.pi > self.n:
                self.busy = False
                return
            break
        s = self._segs(self.pi)[self.si]
        self.left = self._dur(self.pi, s)
        self.cur_nx = s["nx"]
        for f in P.FIELDS:
            if f in ("d", "s", "nx"):
                continue
            if f in ("f1", "f2", "f3") and s[f] == 0:
                continue
            self.tgt[f] = s[f]
        if s["nx"]:
            nxt = self._segs(self.pi + 1)[0] if self.pi + 1 < self.n else None
            if nxt is not None:
                for f in ("f1", "f2", "f3"):
                    if nxt[f]:
                        self.tgt[f] = nxt[f]
        self.seg_pi = self.pi

    def _f0_target(self):
        base = max(self.l_f0 * 16 - 4 * self.t, (self.l_f0 - 30) * 16)
        k = self.pi
        if k < 0 or k >= self.n:
            return base
        if k == self.nuc:
            if self.bt == BT_QUEST:
                return base
            return base + 18 * 16
        if self.nuc >= 0 and k > self.nuc:
            if self.bt == BT_QUEST:
                return base + 10 * 16 + min(60 * 16, 48 * self.since_nuc)
            if self.bt == BT_COMMA:
                return base + 8 * 16
            return base - 20 * 16
        if k in self.acc:
            return base + 20 * 16
        return base

    def step(self):
        if not self.busy and self.queue:
            self._start(self.queue.pop(0))
        if self.busy:
            if self.left == 0:
                self._load()
            if self.busy:
                self.left -= 1
        if not self.busy:
            for f in ("av", "ah", "af", "a2", "a3", "a4", "a5", "a6", "ab"):
                self.tgt[f] = 0
            self.tgt["fz"] = 272
            f0t = self.f0top * 16
        else:
            f0t = self._f0_target()
            self.t += 1
            if self.nuc >= 0 and self.pi > self.nuc:
                self.since_nuc += 1
        for k in TRK:
            t16 = f0t if k == "f0" else self.tgt[k] << 4
            r = RATE[k]
            self.x[k] = t16 if r == 0 else self.x[k] + ((t16 - self.x[k]) >> r)
        fr = {k: self.x[k] >> 4 for k in TRK}
        fr["f0"] = self.x["f0"]                        # Q4 Hz
        fr["busy"] = int(self.busy)
        fr["pi"] = self.pi if self.busy else -1
        return fr


# ---- coefficients ---------------------------------------------------------------------------------
def rnd(x, s):
    return (x + (1 << (s - 1))) >> s


def res_abc(f, b):
    """A (unity gain at DC), B, C of a cascade resonator, and A of a parallel one (unity peak), Q15"""
    f = min(max(f, G.FMIN), G.FMAX)
    n = (f * G.KF) >> 16                               # 0 .. 2047: theta over 0 .. pi
    cs = G.COS[n] if n <= 1024 else -G.COS[2048 - n]
    sn = G.COS[abs(1024 - n)]
    b = min(max(b, G.BMIN), 1023)
    r, r2 = G.RTAB[b], G.R2TAB[b]
    B = rnd(r * cs, 18)
    C = -rnd(r2, 2)
    A = 32768 - B - C
    Ap = rnd((131072 - r) * sn, 18)
    return A, B, C, Ap


def coefs(fr):
    """frame -> coefficient bank (list of G.NK signed 18-bit ints) and the phase increment"""
    K = [0] * G.NK
    rs = [("R1", fr["f1"], fr["b1"]), ("R2", fr["f2"], fr["b2"]), ("R3", fr["f3"], fr["b3"]),
          ("R4", G.F4, G.B4), ("R5", G.F5, G.B5), ("NP", G.FNP, G.BNP),
          ("P2", fr["f2"], fr["b2"]), ("P3", fr["f3"], fr["b3"]), ("P4", G.F4, G.B4),
          ("P5", G.F5, G.B5), ("P6", G.F6, G.B6)]
    for name, f, b in rs:
        A, B, C, Ap = res_abc(f, b)
        k = G.KIX[name]
        K[k], K[k + 1], K[k + 2] = (Ap if name[0] == "P" else A), B, C
    z = G.NZTAB[min(fr["fz"] >> 4, 127)]
    k = G.KIX["NZ"]
    K[k], K[k + 1], K[k + 2] = z
    for name, f in (("GAV", "av"), ("GAH", "ah"), ("GAF", "af"), ("G2", "a2"), ("G3", "a3"),
                    ("G4", "a4"), ("G5", "a5"), ("G6", "a6"), ("GAB", "ab")):
        v = G.DB[min(fr[f], 63)]
        K[G.KIX[name]] = -v if name in G.NEGATED else v
    K[G.KIX["ONE"]] = 32768
    inc = (fr["f0"] * G.KP) >> G.KP_SH
    return K, inc


# ---- the sample engine ----------------------------------------------------------------------------
def sat(x, w):
    lo, hi = -(1 << (w - 1)), (1 << (w - 1)) - 1
    return lo if x < lo else hi if x > hi else x


class Dsp:
    """one sample: source step (glottal table, xorshift noise), then the microprogram"""

    def __init__(self):
        self.R = [0] * G.NR
        self.phase = 0
        self.seed = G.SEED
        self.sat_count = 0

    def sample(self, K, inc):
        R = self.R
        R[G.R_GLOT] = G.GLOT[self.phase >> 16]
        self.phase = (self.phase + inc) & 0xFFFFFF
        s = self.seed
        s ^= (s << 13) & 0xFFFFFFFF
        s ^= s >> 17
        s ^= (s << 5) & 0xFFFFFFFF
        self.seed = s
        R[G.R_NOISE] = (s >> 16) - 65536 if s >> 31 else s >> 16
        acc, out = 0, 0
        for op in G.PROGRAM:
            t = op[0]
            if t == G.OP_MAC:
                p = K[op[1]] * R[op[2]]
                acc = p if op[3] else acc + p
            elif t == G.OP_ST:
                v = rnd(acc, op[2])
                sv = sat(v, 24)
                if sv != v:
                    self.sat_count += 1
                R[op[1]] = sv
            elif t == G.OP_MV:
                R[op[1]] = R[op[2]]
            elif t == G.OP_OUT:
                v = rnd(acc, op[1])
                out = sat(v, 16)
                if out != v:
                    self.sat_count += 1
        return out


class Up3:
    """x3 interpolator: each input sample gives three outputs (phases 0, 1, 2)"""

    def __init__(self):
        self.hist = [0] * G.UP_TAPS

    def push(self, x):
        self.hist = [x] + self.hist[:-1]
        out = []
        for p in range(3):
            acc = 0
            for m in range(G.UP_TAPS):
                acc += G.UP_H[3 * m + p] * self.hist[m]
            out.append(sat(rnd(acc, 15), 16))
        return out


# ---- the whole chain ------------------------------------------------------------------------------
def render(phrases, sched=None, frames=None, spd=8, f0top=125, lead=4, tail=40, trace=None, aborts=(), live=None):
    """phrases -> 16,276 Hz samples (int16 array), as tt_synth makes them after reset: first a frame of
    zeros (the coefficient banks are cleared while frame 0 is computed), then frame 0, 1, ...
    sched: the frame at which each phrase reaches the queue (default: all at frame lead).
    frames: how many frames (default: until the last phrase and its pause are done, + tail).
    aborts: frames before whose step an Esc arrives. live: {frame: (spd, f0top)}, the switches from that
    frame on (latched at a phrase's start, followed while idle)."""
    pr = Prosody(spd, f0top)
    dsp = Dsp()
    out = [dsp.sample([0] * G.NK, 0) for _ in range(SPF)]
    sched = list(sched) if sched is not None else [lead] * len(phrases)
    pend = sorted(zip(sched, range(len(phrases))))
    nfr, idle_after = 0, 0
    while True:
        if live and nfr in live:
            pr.spd, pr.f0top = live[nfr]
        if nfr in aborts:
            pr.abort()
        while pend and pend[0][0] <= nfr:
            pr.push(phrases[pend.pop(0)[1]])
        fr = pr.step()
        if trace is not None:
            trace.append(fr)
        K, inc = coefs(fr)
        for _ in range(SPF):
            out.append(dsp.sample(K, inc))
        nfr += 1
        if frames is not None:
            if nfr >= frames:
                break
        elif not pend and not pr.busy and not pr.queue:
            idle_after += 1
            if idle_after >= tail:
                break
    return np.array(out, np.int16), dsp


def speak(text, **kw):
    f = Front()
    ph = f.text(text)
    return render(ph, **kw)[0]


def up48(x):
    u = Up3()
    out = []
    for v in x:
        out += u.push(int(v))
    return np.array(out, np.int16)

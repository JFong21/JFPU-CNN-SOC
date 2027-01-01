"""Bit-exact model of the song recognizer (songid/rtl). This file is the specification: the RTL
must do exactly this, integer for integer, and the PC builds the library with it.

  audio, 16-bit at FS = 8138.02 Hz (from the board mic: PDM -> CIC -> FIR /4 -> decim /3 here;
  or straight from the PC over Ethernet)
    -> frame every HOP = 256 samples: the last N = 512 samples x Hann (Q15)
    -> 512-point FFT (spectro/'s sp_fft, 26-bit, Q16 twiddles)       bins 15.9 Hz apart
    -> L[b] = log2 of the power, 3 fraction bits (spectro's log2q), bins 0..255
    -> peaks: L[c][b] is the largest in a box of +-PF bins x +-PT frames around it, ties going to
       the earlier frame and then the lower bin; inside the band BLO..BHI; L >= THR;
       at most K a frame (the strongest, then lowest bin), kept in rising bin order
    -> pairs: each new peak (t2, f2) is joined to earlier peaks (t1, f1) with
       1 <= t2 - t1 <= DT and |f2 - f1| <= DF, oldest first, while the earlier peak has been
       joined fewer than FAN times
    -> key = f1 | (f2 - f1 + DF) | (t2 - t1 - 1), 19 bits; mixed (times an odd constant mod 2^19):
       bucket = top HB bits, tag = the rest
    -> library: bucket index (start of each bucket's run) + entries {song, t1, tag}
    -> every entry with the same bucket and tag votes for (song, offset = t_lib - t_query) in
       bins of 4 frames; the best count per song is kept as the votes come in
    -> decision: best song with >= MINV votes and >= 2nd-best song's votes + MARGIN, else none.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "spectro", "model"))
import spmodel as SP   # noqa: E402  (FFT, window and log2q are the spectrogram's, bit for bit)

FS = 50e6 / 32 / 16 / 4 / 3
N, HOP, NBIN = 512, 256, 256
W, TW_FRAC = SP.W, SP.TW_FRAC

# ---- fingerprint parameters (rtl/si_cfg.svh is written from these by gen.py) ----------------
P = dict(BLO=6, BHI=250, PF=10, PT=12, THR=160, K=3, DT=32, DF=31, FAN=4, HB=14, MIXK=0x2C9E5,
         MINV=8, MARGIN=4, OBIN=2, NOFF=2048, SONGS=32, MAXE=65536, TB=13, REP=4)
# REP is the PC's alone (Library.add): a song keeps at most REP entries of any one key, so a bass
# note or drum figure repeated all through a song can't pile votes onto a song that shares it


def keybits(p=P):
    return 8 + (2 * p["DF"] + 1).bit_length() + (p["DT"] - 1).bit_length()


# ---- front end --------------------------------------------------------------------------------
_HANN = SP.hann()
_WR, _WI = SP.twiddles()
_BR = np.array([SP.bitrev(i) for i in range(N)])


def frames_of(x):
    """x: int16 samples (numpy) -> (nf, 512) windowed frames, frame k = samples k*HOP .. +511"""
    x = np.asarray(x, np.int64)
    nf = 0 if len(x) < N else 1 + (len(x) - N) // HOP
    idx = np.arange(N)[None, :] + HOP * np.arange(nf)[:, None]
    fr = x[idx]
    return np.clip((fr * _HANN[None, :] + (1 << 14)) >> 15, -32768, 32767)


def fft_frames(xw):
    """the RTL FFT (spmodel.fft) on many frames at once, numpy int64 -> (re, im) (nf, 512)"""
    nf = xw.shape[0]
    re = np.zeros((nf, N), np.int64)
    im = np.zeros((nf, N), np.int64)
    re[:, _BR] = xw
    for s in range(9):
        h = 1 << s
        j = np.arange(N // 2)
        pos = j & (h - 1)
        ia = ((j >> s) << (s + 1)) | pos
        ib = ia + h
        k = pos << (8 - s)
        br, bi = re[:, ib], im[:, ib]
        wr, wi = _WR[k][None, :], _WI[k][None, :]
        tr = (br * wr - bi * wi + (1 << (TW_FRAC - 1))) >> TW_FRAC
        ti = (br * wi + bi * wr + (1 << (TW_FRAC - 1))) >> TW_FRAC
        ar, ai = re[:, ia], im[:, ia]
        re[:, ia], im[:, ia] = ar + tr, ai + ti
        re[:, ib], im[:, ib] = ar - tr, ai - ti
    return re, im


def log2q(p):
    """spmodel.log2q on an int64 array (exact: float64 holds these integers exactly)"""
    p = np.asarray(p, np.int64)
    m = np.frexp(np.maximum(p, 1).astype(np.float64))[1] - 1
    hi = np.where(m >= 3, p >> np.maximum(m - 3, 0), p << np.maximum(3 - m, 0)) & 7
    return np.where(p > 0, 8 * m + hi, 0)


def spectra(x):
    """int16 samples -> (nf, 256) log values L"""
    re, im = fft_frames(frames_of(x))
    re, im = re[:, :NBIN], im[:, :NBIN]
    return log2q(re * re + im * im)


# ---- peaks ------------------------------------------------------------------------------------
def _sliding_max(a, r, axis):
    """max over a window of +-r along axis, clipped at the edges"""
    out = a.copy()
    n = a.shape[axis]
    for d in range(1, r + 1):
        s1 = [slice(None)] * a.ndim
        s2 = [slice(None)] * a.ndim
        s1[axis], s2[axis] = slice(d, None), slice(None, n - d)
        out[tuple(s2)] = np.maximum(out[tuple(s2)], a[tuple(s1)])   # a[i + d] into out[i]
        out[tuple(s1)] = np.maximum(out[tuple(s1)], a[tuple(s2)])   # a[i - d] into out[i]
    return out


def peaks(L, p=P):
    """L: (nf, 256) -> list over centre frames c = PT .. nf-1-PT of [(bin, L)] rising bin order.
    Also the frame index: peaks()[i] belongs to frame i + PT."""
    nf = L.shape[0]
    PT, PF = p["PT"], p["PF"]
    if nf < 2 * PT + 1:
        return []
    b = np.arange(NBIN)[None, :]
    t = np.arange(nf)[:, None]
    # frequency max of (L, -b): key1 = L * 256 + (255 - b)
    k1 = _sliding_max(L * 256 + (255 - b), PF, 1)
    # time max of (L, -t, -b'): t only compared inside the window, so use (nf - t) as the key
    k2 = ((k1 >> 8) << 30) | ((nf - t) << 8) | (k1 & 255)
    m2 = _sliding_max(k2, PT, 0)
    own = (L << 30) | ((nf - t) << 8) | (255 - b)
    pk = (m2 == own) & (b >= p["BLO"]) & (b <= p["BHI"]) & (L >= p["THR"])
    out = []
    for c in range(PT, nf - PT):
        bs = np.nonzero(pk[c])[0]
        if len(bs) > p["K"]:
            order = sorted(bs, key=lambda q: (-int(L[c, q]), int(q)))[:p["K"]]
            bs = np.array(sorted(order))
        out.append([(int(q), int(L[c, q])) for q in bs])
    return out


# ---- pairs and keys ---------------------------------------------------------------------------
def pairs(pk, p=P):
    """pk from peaks() -> list of (key, t1, t2, f1, f2) in the order the RTL makes them.
    Times are frame numbers (frame 0 = the first FFT frame)."""
    DT, DF, FAN, PT = p["DT"], p["DF"], p["FAN"], p["PT"]
    dfb = (2 * DF + 1).bit_length()
    dtb = (DT - 1).bit_length()
    ring = []          # [t, f, fan] oldest first
    out = []
    for i, fr in enumerate(pk):
        t2 = i + PT
        ring = [e for e in ring if t2 - e[0] <= DT]
        for (f2, _l) in fr:
            for e in ring:
                t1, f1 = e[0], e[1]
                if t1 < t2 and abs(f2 - f1) <= DF and e[2] < FAN:
                    e[2] += 1
                    key = (f1 << (dfb + dtb)) | ((f2 - f1 + DF) << dtb) | (t2 - t1 - 1)
                    out.append((key, t1, t2, f1, f2))
        for (f2, _l) in fr:
            ring.append([t2, f2, 0])
    return out


def mix(key, p=P):
    kb = keybits(p)
    m = (key * p["MIXK"]) & ((1 << kb) - 1)
    return m >> (kb - p["HB"]), m & ((1 << (kb - p["HB"])) - 1)


def fingerprint(x, p=P):
    """int16 samples -> (keys, anchor times) as arrays, plus the peaks"""
    L = spectra(x)
    pk = peaks(L, p)
    pr = pairs(pk, p)
    keys = np.array([q[0] for q in pr], np.int64)
    t1 = np.array([q[1] for q in pr], np.int64)
    return keys, t1, pk, L


# ---- library ----------------------------------------------------------------------------------
class LibraryFull(Exception):
    pass


class Library:
    """The board's library memories, built on the PC:
      index[b]  = end (exclusive) of bucket b's run of entries, b = 0 .. 2^HB - 1 (17 bits)
      entry[i]  = song (5 bits) | t1 (13 bits) | tag (5 bits), sorted by bucket, then in the
                  order the songs and their pairs were added; a song keeps the first REP of
                  each key (a key repeated through a song, a bass note or a drum figure, would
                  otherwise pile votes onto any other song with the same figure: evaluate.py)
      title[s]  = 16 font codes (chesshw font: space, 0-9, A-Z, + - . : / #)"""

    def __init__(self, p=P):
        self.p = p
        self.items = []        # (bucket, tag, song, t1)
        self.titles = {}
        self.per_song = {}

    def add(self, song, keys, t1, title=""):
        assert 0 <= song < self.p["SONGS"]
        b, tag = mix(np.asarray(keys, np.int64), self.p)
        n = 0
        seen = {}
        for i in range(len(keys)):
            k = int(keys[i])
            seen[k] = seen.get(k, 0) + 1
            if int(t1[i]) < (1 << self.p["TB"]) and seen[k] <= self.p.get("REP", 1 << 30):
                self.items.append((int(b[i]), int(tag[i]), song, int(t1[i])))
                n += 1
        self.titles[song] = title
        self.per_song[song] = n
        return n

    def add_song(self, song, samples, title=""):
        keys, t1, _, _ = fingerprint(samples, self.p)
        return self.add(song, keys, t1, title)

    def build(self):
        if len(self.items) > self.p["MAXE"]:
            raise LibraryFull("%d entries, the board holds %d" % (len(self.items), self.p["MAXE"]))
        self.items.sort(key=lambda e: e[0])            # stable: keeps the adding order
        nb = 1 << self.p["HB"]
        cnt = np.bincount(np.array([e[0] for e in self.items], np.int64), minlength=nb)
        self.end = np.cumsum(cnt).astype(np.int64)
        self.start = np.concatenate([[0], self.end[:-1]]).astype(np.int64)
        self.e_song = np.array([e[2] for e in self.items], np.int64)
        self.e_t = np.array([e[3] for e in self.items], np.int64)
        self.e_tag = np.array([e[1] for e in self.items], np.int64)
        tb = keybits(self.p) - self.p["HB"]
        self.words = (self.e_song << (self.p["TB"] + tb)) | (self.e_t << tb) | self.e_tag
        return self

    def title_codes(self, song):
        return text_codes(self.titles.get(song, "").upper().ljust(16)[:16])


def vote(lib, keys, t1, p=P):
    """every library entry whose bucket and tag equal a query pair's votes for
    (song, offset bin = (t_lib - t_query + 2^OBIN / 2) >> OBIN) when 0 <= bin < NOFF.
    Counters saturate at 255; best[s] / bbin[s] = the first bin of song s to reach its top count.
    Returns dict(best, bbin, hits = tag matches, votes = counted)"""
    S, NOFF, OB = p["SONGS"], p["NOFF"], p["OBIN"]
    cnt = {}
    best = np.zeros(S, np.int64)
    bbin = np.zeros(S, np.int64)
    hits = votes = 0
    if len(keys):
        b, tag = mix(np.asarray(keys, np.int64), p)
    for i in range(len(keys)):
        lo, hi = lib.start[b[i]], lib.end[b[i]]
        for e in range(lo, hi):
            if lib.e_tag[e] != tag[i]:
                continue
            hits += 1
            off = int(lib.e_t[e]) - int(t1[i]) + (1 << OB) // 2
            if off < 0 or (off >> OB) >= NOFF:
                continue
            votes += 1
            s = int(lib.e_song[e])
            k = (s, off >> OB)
            c = min(255, cnt.get(k, 0) + 1)
            cnt[k] = c
            if c > best[s]:
                best[s], bbin[s] = c, off >> OB
    return dict(best=best, bbin=bbin, hits=hits, votes=votes)


def decide(v, minv, margin, p=P):
    """best song (most votes, lowest number on a tie), the best of the others; a match when
    c1 >= minv and c1 >= c2 + margin. off = where the clip starts in the song, in frames."""
    best = v["best"]
    s1 = int(np.argmax(best))                   # argmax takes the first on a tie
    rest = best.copy()
    rest[s1] = -1
    s2 = int(np.argmax(rest))
    c1, c2 = int(best[s1]), int(best[s2])
    ok = c1 >= minv and c1 >= c2 + margin
    off = int(v["bbin"][s1]) << p["OBIN"]
    return dict(match=ok, s1=s1, c1=c1, s2=s2, c2=c2, off=off, secs=(off * SECK) >> 16)


SECK = 2062                                     # frames -> seconds: x 256 / FS = x 2062 / 2^16


def recognize(lib, samples, p=P, minv=None, margin=None):
    keys, t1, pk, L = fingerprint(samples, p)
    v = vote(lib, keys, t1, p)
    d = decide(v, p["MINV"] if minv is None else minv, p["MARGIN"] if margin is None else margin, p)
    d.update(frames=L.shape[0], peaks=sum(len(f) for f in pk), pairs=len(keys), hits=v["hits"],
             votes=v["votes"], best=v["best"])
    return d


# ---- microphone path ------------------------------------------------------------------------------
DEC_TAPS, DEC_SHIFT = 96, 15
FS_MIC = 50e6 / 32 / 16 / 4                     # 24414 Hz out of the beamformer's front end at 50 MHz


def dec3_coeffs():
    """low-pass for the /3: 96 taps, Q15, cut-off 3.55 kHz (Kaiser beta 6), sum = 32768"""
    n = np.arange(DEC_TAPS) - (DEC_TAPS - 1) / 2
    fc = 3550.0 / FS_MIC
    h = 2 * fc * np.sinc(2 * fc * n) * np.kaiser(DEC_TAPS, 6.0)
    h = h / h.sum()
    q = np.round(h * 32768).astype(np.int64)
    q[DEC_TAPS // 2] += 32768 - q.sum()
    return q


def dec3(x):
    """24.4 kHz 16-bit samples -> 8.14 kHz: output k uses inputs up to 3k + 2 (history 0)"""
    h = dec3_coeffs()
    x = np.asarray(x, np.int64)
    n = len(x) // 3
    xp = np.concatenate([np.zeros(DEC_TAPS - 1, np.int64), x])
    idx = (3 * np.arange(n) + 2 + DEC_TAPS - 1)[:, None] - np.arange(DEC_TAPS)[None, :]
    acc = (xp[idx] * h[None, :]).sum(axis=1)
    return np.clip((acc + (1 << (DEC_SHIFT - 1))) >> DEC_SHIFT, -32768, 32767)


def mic_chain(bits2, ch=1):
    """PDM bits (n, 2) at 1.5625 MHz (column 0 = the high-phase mic) -> 8.14 kHz samples: the
    beamformer front end (CIC /16, FIR /4, DC blocker) on both, then channel ch through dec3"""
    sys.path.insert(0, os.path.join(HERE, "..", "..", "beamformer", "model"))
    import bfmodel as BF
    a = BF.dc_block(BF.fir_decim(BF.cic(np.asarray(bits2))))
    return dec3(a[:, ch])


# ---- text, display --------------------------------------------------------------------------------
FONT_CHARS = " 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ+-.:/#"


def text_codes(s):
    return [FONT_CHARS.index(c) if c in FONT_CHARS else 0 for c in s]


NCOL = 320                                      # spectrogram columns on screen (2 pixels each)
CFG_DEF = dict(thr=P["THR"], minv=P["MINV"], margin=P["MARGIN"], dfloor=128, dshift=4, nsongs=0, win=320)
CFG_REGS = ["thr", "minv", "margin", "dfloor", "dshift", "nsongs", "win"]
CFG_BITS = dict(thr=9, minv=8, margin=8, dfloor=9, dshift=3, nsongs=6, win=13)


def pixel(L, dfloor, dshift):
    return np.minimum(14, np.maximum(0, np.asarray(L, np.int64) - dfloor) >> dshift)


class Engine:
    """What the board does with a stream of clips (the RTL's observable state): per clip the
    frames, peaks, pairs, votes and decision; the spectrogram column RAM with the peak marks;
    the last result. Config is taken when a clip starts (after reset and after every cut)."""

    def __init__(self, lib, p=P):
        self.lib = lib
        self.p = p
        self.cfg = dict(CFG_DEF)
        self.ram = np.zeros((NCOL, NBIN), np.int64)
        self.dcol = 0
        self.results = []
        self.last = None
        self.clip_cfg = dict(self.cfg)

    def set_cfg(self, **kw):
        for k, v in kw.items():
            self.cfg[k] = v & ((1 << CFG_BITS[k]) - 1)

    def clip(self, samples, report=True):
        """one clip: its samples, then the cut; returns the result dict"""
        cc, p = self.clip_cfg, dict(self.p)
        p["THR"] = cc["thr"]
        keys, t1, pk, L = fingerprint(samples, p)
        for t in range(L.shape[0]):
            self.ram[self.dcol] = pixel(L[t], cc["dfloor"], cc["dshift"])
            c = t - p["PT"]
            if c >= p["PT"] and c - p["PT"] < len(pk):
                col = (self.dcol - p["PT"]) % NCOL
                for (b, _l) in pk[c - p["PT"]]:
                    self.ram[col, b] = 15
            self.dcol = (self.dcol + 1) % NCOL
        v = vote(self.lib, keys, t1, p)
        d = decide(v, cc["minv"], cc["margin"], p)
        d.update(frames=L.shape[0], peaks=sum(len(f) for f in pk), pairs=len(keys), hits=v["hits"],
                 votes=v["votes"], best=v["best"].copy(), report=report, keys=keys, t1=t1)
        self.results.append(d)
        self.last = d
        self.clip_cfg = dict(self.cfg)
        return d


# ---- the screen (rtl/si_vga.sv, rtl/si_text.sv) ---------------------------------------------------
# 640 x 480: text in 80 x 30 cells of 8 x 16 (chesshw's 8 x 8 font, lines doubled);
#   y  32..287  the spectrogram, bin 255 at the top, x = 2 pixels a column, oldest column at the left
#   y 320..447  32 vote bars, song s at x 64 + 16 s .. + 11, height min(votes, 127) up from y 447
HEAD, LAB, VAL, OKC = 0, 1, 2, 3                # text classes: yellow, grey, white, green
TCOL = {HEAD: 0xEE2, LAB: 0xCCC, VAL: 0xFFF, OKC: 0x0F0}
SPEC_Y, BAR_Y0, BAR_Y1, BAR_X = 32, 320, 447, 64
BAR_OK, BAR_COL, PEAK_COL = 0x0F0, 0x48F, 0xFFF


def heat():
    """16 colours: 0 black .. 14 yellow-white, 15 = a peak (white)"""
    keys = [(0, (0, 0, 0)), (3, (0, 0, 9)), (6, (8, 0, 10)), (9, (14, 2, 3)), (12, (15, 10, 0)), (14, (15, 15, 8))]
    out = []
    for i in range(15):
        for (a, ca), (b, cb) in zip(keys, keys[1:]):
            if a <= i <= b:
                f = (i - a) / (b - a)
                c = [int(round(x + (y - x) * f)) for x, y in zip(ca, cb)]
                break
        out.append((c[0] << 8) | (c[1] << 4) | c[2])
    return np.array(out + [PEAK_COL], np.int64)


HEAT = heat()

# dynamic fields: name -> (row, col, length)
F_SRC, F_FRAME, F_SONGS = (0, 31, 3), (0, 44, 5), (0, 58, 2)
F_STAT, F_TITLE, F_MM, F_SS, F_C1, F_C2 = (1, 1, 8), (1, 10, 16), (1, 31, 2), (1, 34, 2), (1, 44, 3), (1, 51, 3)
F_NUMS = [(29, 8, 5), (29, 21, 5), (29, 34, 5), (29, 46, 6), (29, 60, 6)]   # frames peaks pairs hits votes


def static_text():
    t = [(0, 1, "SONG RECOGNIZER", HEAD), (0, 24, "SOURCE", LAB), (0, 38, "FRAME", LAB), (0, 52, "SONGS", LAB),
         (1, 28, "AT", LAB), (1, 33, ":", LAB), (1, 38, "VOTES", LAB), (1, 48, "VS", LAB),
         (18, 1, "SPECTROGRAM 0 TO 4 KHZ, 10 S ACROSS, PEAKS IN WHITE", LAB),
         (19, 1, "VOTES FOR EACH SONG AT ITS BEST OFFSET, LAST CLIP", LAB),
         (29, 1, "FRAMES", LAB), (29, 15, "PEAKS", LAB), (29, 28, "PAIRS", LAB), (29, 41, "HITS", LAB),
         (29, 54, "VOTES", LAB)]
    for s in range(0, 32, 4):
        t.append((28, 8 + 2 * s, str(s), LAB))
    return t


def num(v, digits, zero=False):
    v = min(int(v), 10 ** digits - 1)
    return ("%0*d" % (digits, v)) if zero else ("%d" % v).rjust(digits)


def dynamic_text(live, res, title_codes):
    """live = dict(mic, frame, nsongs); res = the last result (or None); title_codes(s) -> 16 codes.
    [(row, col, codes, class)]"""
    out = [(F_SRC[0], F_SRC[1], text_codes("MIC" if live["mic"] else "ETH"), VAL),
           (F_FRAME[0], F_FRAME[1], text_codes(num(live["frame"], 5)), VAL),
           (F_SONGS[0], F_SONGS[1], text_codes(num(live["nsongs"], 2)), VAL)]
    if res is not None:
        m = res["match"]
        out.append((F_STAT[0], F_STAT[1], text_codes("MATCH   " if m else "NO MATCH"), OKC if m else VAL))
        out.append((F_TITLE[0], F_TITLE[1], title_codes(res["s1"]) if m else [0] * 16, VAL))
        out.append((F_MM[0], F_MM[1], text_codes(num(res["secs"] // 60, 2, True) if m else "  "), VAL))
        out.append((F_SS[0], F_SS[1], text_codes(num(res["secs"] % 60, 2, True) if m else "  "), VAL))
        out.append((F_C1[0], F_C1[1], text_codes(num(res["c1"], 3)), VAL))
        out.append((F_C2[0], F_C2[1], text_codes(num(res["c2"], 3)), VAL))
        for (r, c, n), v in zip(F_NUMS, (res["frames"], res["peaks"], res["pairs"], res["hits"], res["votes"])):
            out.append((r, c, text_codes(num(v, n)), VAL))
    return out


def text_grid(live=None, res=None, title_codes=None):
    g = [[(0, 0)] * 80 for _ in range(30)]
    for row, col, s, cl in static_text():
        for i, ch in enumerate(text_codes(s)):
            g[row][col + i] = (ch, cl)
    if live is not None:
        for row, col, codes, cl in dynamic_text(live, res, title_codes):
            for i, ch in enumerate(codes):
                g[row][col + i] = (ch, cl)     # a dynamic cell covers the fixed text (even a blank)
    return g


def _font():
    sys.path.insert(0, os.path.join(HERE, "..", "..", "chesshw", "gfx"))
    import ch_art
    return ch_art


def screen(ram, dcol, bars, res, live, title_codes):
    """(480, 640) 12-bit pixels as the VGA pins show them"""
    A = _font()
    out = np.zeros((480, 640), np.int64)
    g = text_grid(live, res, title_codes)
    for row in range(30):
        for col in range(80):
            ch, cl = g[row][col]
            if ch == 0:
                continue
            rows = A.font_rows(FONT_CHARS[ch])
            for gy in range(8):
                for gx in range(8):
                    if rows[gy][gx] == "#":
                        out[16 * row + 2 * gy:16 * row + 2 * gy + 2, 8 * col + gx] = TCOL[cl]
    cols = (dcol + np.arange(640) // 2) % NCOL
    img = HEAT[np.asarray(ram, np.int64)[cols][:, ::-1].T]               # (256 bins top = 255, 640)
    out[SPEC_Y:SPEC_Y + 256, :] = img
    out[BAR_Y0:BAR_Y1 + 1, :] = 0
    for s in range(32):
        h = min(int(bars[s]), 127)
        if h:
            c = BAR_OK if (res is not None and res["match"] and res["s1"] == s) else BAR_COL
            out[BAR_Y1 - h + 1:BAR_Y1 + 1, BAR_X + 16 * s:BAR_X + 16 * s + 12] = c
    return out


# ---- datagrams (songid/README.md "Protocol"; rtl/si_udp.sv) -------------------------------------------
PORT = 29000
UNIT = {0: 3, 1: 3, 2: 1, 3: 2}                  # bytes a word, by region
REGION_SIZE = {0: 1 << 14, 1: 1 << 16, 2: 512, 3: 7}
STATS = ["dgrams", "bad", "eth_samples", "mic_samples", "overruns", "clips", "matches", "frames", "pairs",
         "replies", "dropped", "lib_words", "last_cycles", "cfg", "switches", "stack"]
AUDIO_MAX = 700                                  # samples a datagram (1,403 bytes)
WORDS_MAX = 480                                  # 3-byte words a write datagram


def _seq(seq):
    return bytes([(seq >> 8) & 255, seq & 255])


def dg_audio(seq, samples):
    return b"A" + _seq(seq) + np.asarray(samples, np.int64).astype(">i2").tobytes()


def dg_end(seq):
    return b"E" + _seq(seq)


def dg_start(seq):
    return b"S" + _seq(seq)


def dg_query(seq):
    return b"Q" + _seq(seq)


def dg_write(seq, region, addr, words):
    u = UNIT[region]
    body = b"".join(int(w).to_bytes(u, "big") for w in words)
    return b"W" + _seq(seq) + bytes([region]) + int(addr).to_bytes(3, "big") + body


def cfg_words(cfg):
    c = dict(CFG_DEF, **cfg)
    return [c[k] for k in CFG_REGS]


def lib_writes(lib):
    """[(region, addr, [words])] that load lib into the board: every bucket end, the entries, the
    titles of its songs"""
    out = []
    nb = 1 << lib.p["HB"]
    for a in range(0, nb, WORDS_MAX):
        out.append((0, a, [int(v) for v in lib.end[a:a + WORDS_MAX]]))
    for a in range(0, len(lib.words), WORDS_MAX):
        out.append((1, a, [int(v) for v in lib.words[a:a + WORDS_MAX]]))
    codes = []
    for s in range(max(lib.titles) + 1 if lib.titles else 0):
        codes += lib.title_codes(s)
    for a in range(0, len(codes), WORDS_MAX):
        out.append((2, a, codes[a:a + WORDS_MAX]))
    return out


def audio_chunks(samples):
    s = np.asarray(samples, np.int64)
    return [s[i:i + AUDIO_MAX] for i in range(0, len(s), AUDIO_MAX)]


def parse_reply(pl):
    k = chr(pl[0])
    seq = int.from_bytes(pl[1:3], "big")
    if k == "K":
        return dict(kind="K", seq=seq, status=pl[3])
    if k == "T":
        return dict(kind="T", seq=seq, **{n: int.from_bytes(pl[3 + 4 * i:7 + 4 * i], "big") for i, n in enumerate(STATS)})
    assert k == "R" and len(pl) == 30, pl[:4]
    g = lambda a, n: int.from_bytes(pl[a:a + n], "big")
    return dict(kind="R", seq=seq, match=bool(pl[3] & 1), mic=bool(pl[3] & 2), s1=pl[4], c1=pl[5], s2=pl[6],
                c2=pl[7], off=g(8, 2), secs=g(10, 2), frames=g(12, 2), peaks=g(14, 2), pairs=g(16, 2),
                hits=g(18, 4), votes=g(22, 4), cycles=g(26, 4))

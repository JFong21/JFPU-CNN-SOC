"""Synthesized songs for the song recognizer: every song is made from a seed, so nothing
copyrighted is ever needed or committed, and any song can be made again exactly.

A song has a tempo, a key, a scale, a chord progression, sections (intro, verse, chorus,
bridge, outro) that repeat like a pop song's, and five parts:
  lead   a melody on an additive-synthesis instrument (random harmonic mix, vibrato, ADSR)
  pad    the chords, three detuned voices
  bass   root notes with a little second harmonic
  drums  kick (swept sine), snare (band-passed noise), hi-hat (high noise)
  arp    a broken-chord pattern on a bell-like tone (FM), in some songs
Everything is computed at the recognizer's own audio rate (FS = 8138.02 Hz, the rate the board's
microphone path produces), or at any other rate for the microphone simulation.

    song(seed, seconds=120, fs=FS) -> float32 samples in [-1, 1]
    title(seed)                    -> a made-up title, at most 16 characters
"""
import numpy as np

FS = 50e6 / 32 / 16 / 4 / 3          # 8138.02 Hz: 50 MHz clock, PDM /32, CIC /16, FIR /4, /3

SCALES = {"major": [0, 2, 4, 5, 7, 9, 11], "minor": [0, 2, 3, 5, 7, 8, 10],
          "dorian": [0, 2, 3, 5, 7, 9, 10], "mixo": [0, 2, 4, 5, 7, 9, 10]}
PROGS = [[0, 4, 5, 3], [0, 5, 3, 4], [0, 3, 4, 4], [5, 3, 0, 4], [0, 0, 3, 4], [0, 5, 1, 4],
         [1, 4, 0, 0], [0, 3, 5, 4], [5, 4, 3, 4], [0, 6, 5, 4]]
WORDS_A = ["Amber", "Silver", "Paper", "Neon", "Quiet", "Velvet", "Broken", "Golden", "Lost",
           "Electric", "Midnight", "Winter", "Hollow", "Crystal", "Wild", "Distant", "Little",
           "Burning", "Shallow", "Secret", "Empty", "Faded", "Rusty", "Open", "Northern"]
WORDS_B = ["Road", "River", "Sky", "Light", "Heart", "Train", "Rain", "City", "Dream", "Shore",
           "Fire", "Night", "Signal", "Garden", "Echo", "Ocean", "Window", "Summer", "Story",
           "Radio", "Mirror", "Stone", "Harbor", "Lantern", "Song"]


def title(seed):
    r = np.random.default_rng(10_000 + seed)
    return ("%s %s" % (WORDS_A[r.integers(len(WORDS_A))], WORDS_B[r.integers(len(WORDS_B))]))[:16]


def _hz(midi):
    return 440.0 * 2.0 ** ((midi - 69) / 12.0)


def _env(n, fs, a, d, s, r):
    """ADSR envelope over n samples (a, d, r in seconds, s level)."""
    t = np.arange(n) / fs
    e = np.where(t < a, t / max(a, 1e-4), s + (1 - s) * np.exp(-(t - a) / max(d, 1e-4)))
    rel = max(1, int(r * fs))
    if n > rel:
        e[-rel:] *= np.linspace(1, 0, rel)
    return e


class _Voice:
    """an additive-synthesis instrument made from the song's random generator"""

    def __init__(self, r, bright):
        nh = int(r.integers(3, 9))
        self.amp = r.uniform(0.1, 1.0, nh) * (1.0 / np.arange(1, nh + 1)) ** r.uniform(0.3, 1.2 - 0.6 * bright)
        self.amp[0] = 1.0
        self.vib = r.uniform(0, 0.006)
        self.vrate = r.uniform(4, 6.5)
        self.adsr = (r.uniform(0.005, 0.06), r.uniform(0.05, 0.4), r.uniform(0.3, 0.8), r.uniform(0.03, 0.15))

    def note(self, f0, n, fs):
        t = np.arange(n) / fs
        ph = 2 * np.pi * f0 * t + f0 * self.vib / self.vrate * np.sin(2 * np.pi * self.vrate * t)
        x = np.zeros(n)
        for k, a in enumerate(self.amp, 1):
            if f0 * k < fs * 0.45:
                x += a * np.sin(k * ph)
        return x * _env(n, fs, *self.adsr)


def song(seed, seconds=120.0, fs=FS):
    r = np.random.default_rng(seed)
    bpm = float(r.uniform(78, 150))
    beat = 60.0 / bpm
    root = int(r.integers(43, 56))                  # bass octave root, G2 .. G#3
    scale = SCALES[list(SCALES)[r.integers(len(SCALES))]]
    n = int(seconds * fs)
    out = np.zeros(n + int(4 * fs))
    lead, pad, bell = _Voice(r, 0.8), _Voice(r, 0.3), r.uniform(1.5, 3.5)
    arp_on = r.random() < 0.6
    lead_oct = int(r.choice([12, 24, 24]))
    # sections: 8 bars each, chorus uses its own progression and a higher melody
    progs = [PROGS[r.integers(len(PROGS))], PROGS[r.integers(len(PROGS))], PROGS[r.integers(len(PROGS))]]
    plan = ["intro", "verse", "chorus", "verse", "chorus", "bridge", "chorus", "chorus", "outro"]
    melodies = {}
    for sec in ("verse", "chorus", "bridge"):        # a melody per section: (beat offset, length, degree)
        notes, b = [], 0.0
        while b < 32:
            ln = float(r.choice([0.5, 0.5, 1, 1, 1, 1.5, 2]))
            if r.random() < 0.15:
                b += ln
                continue
            notes.append((b, min(ln, 32 - b), int(r.integers(0, 10)) + (3 if sec == "chorus" else 0)))
            b += ln
        melodies[sec] = notes
    kick_pat = [0, 2] if r.random() < 0.5 else [0, 1.5, 2]
    gain = dict(lead=r.uniform(0.25, 0.45), pad=r.uniform(0.08, 0.18), bass=r.uniform(0.25, 0.4),
                drums=r.uniform(0.2, 0.45), arp=r.uniform(0.08, 0.16))
    noise = np.random.default_rng(seed + 777)

    def deg(d, base):
        o, i = divmod(d, 7)
        return base + 12 * o + scale[i]

    t0 = 0.0
    while t0 < seconds:
        for sec in plan:
            prog = progs[{"verse": 0, "chorus": 1, "bridge": 2}.get(sec, 0)]
            for bar in range(8):
                bt = t0 + bar * 4 * beat
                if bt >= seconds:
                    break
                ch = prog[bar % 4]
                i0 = int(bt * fs)
                nb = int(4 * beat * fs)
                # pad: triad on scale degrees ch, ch+2, ch+4
                if sec != "intro" or bar >= 4:
                    for k, dd in enumerate((0, 2, 4)):
                        f = _hz(deg(ch + dd, root + 12)) * (1 + 0.003 * (k - 1))
                        out[i0:i0 + nb] += gain["pad"] * pad.note(f, nb, fs) / 3
                # bass: root on beats 1 and 3 (and eighths in the chorus)
                steps = [0, 1, 2, 3] if sec == "chorus" else [0, 2]
                for s in steps:
                    j = i0 + int(s * beat * fs)
                    m = int(beat * fs * (1 if sec == "chorus" else 2) * 0.9)
                    f = _hz(deg(ch, root))
                    tt = np.arange(m) / fs
                    out[j:j + m] += gain["bass"] * (np.sin(2 * np.pi * f * tt) + 0.3 * np.sin(4 * np.pi * f * tt)) * _env(m, fs, 0.01, 0.3, 0.5, 0.05)
                # drums
                if sec not in ("intro", "outro") or bar % 2:
                    for s in kick_pat:
                        j = i0 + int(s * beat * fs)
                        m = int(0.18 * fs)
                        tt = np.arange(m) / fs
                        fk = 50 + 90 * np.exp(-tt * 30)
                        out[j:j + m] += gain["drums"] * np.sin(2 * np.pi * np.cumsum(fk) / fs) * np.exp(-tt * 18)
                    for s in (1, 3):
                        j = i0 + int(s * beat * fs)
                        m = int(0.15 * fs)
                        w = noise.normal(0, 1, m)
                        w = np.convolve(w, [1, 0, -1], "same")                   # band-pass-ish
                        out[j:j + m] += 0.5 * gain["drums"] * w * np.exp(-np.arange(m) / fs * 25)
                    for s in np.arange(0, 4, 0.5):
                        j = i0 + int(s * beat * fs)
                        m = int(0.04 * fs)
                        w = np.diff(noise.normal(0, 1, m + 1))                  # high-pass
                        out[j:j + m] += 0.15 * gain["drums"] * w * np.exp(-np.arange(m) / fs * 80)
                # arpeggio
                if arp_on and sec in ("verse", "bridge", "chorus"):
                    for s in range(8):
                        j = i0 + int(s * 0.5 * beat * fs)
                        m = int(0.5 * beat * fs)
                        f = _hz(deg(ch + (0, 2, 4, 7)[s % 4], root + 24))
                        tt = np.arange(m) / fs
                        out[j:j + m] += gain["arp"] * np.sin(2 * np.pi * f * tt + 1.5 * np.sin(2 * np.pi * f * bell * tt)) * np.exp(-tt * 8)
            # melody over the 8 bars
            if sec in melodies:
                for (b, ln, d) in melodies[sec]:
                    st = t0 + b * beat
                    if st >= seconds:
                        continue
                    j = int(st * fs)
                    m = int(ln * beat * fs)
                    out[j:j + m] += gain["lead"] * lead.note(_hz(deg(d, root + lead_oct)), m, fs)
            t0 += 32 * beat
            if t0 >= seconds:
                break
    x = out[:n]
    x = x / (np.max(np.abs(x)) + 1e-9) * 0.7
    return x.astype(np.float32)


def to_int16(x):
    return np.clip(np.round(np.asarray(x) * 32767), -32768, 32767).astype(np.int64)

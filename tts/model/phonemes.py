"""Acoustic targets of each phoneme: one to three segments, each held for some frames (a frame is
80 samples, 4.92 ms at 16,276 Hz). The frame engine (tts_model.Prosody, tts/rtl/tt_prosody.sv) moves
smoothed tracks towards a segment's targets, so the formant transitions between phonemes come from the
smoothing, not from a table of transitions.

Values are my own, rounded from textbook averages for an adult male voice (Peterson and Barney's
vowel formants, the usual consonant loci and fricative spectra). Fields of a segment:

  d        frames at normal speed         s    1: the duration rules stretch it (0: fixed, a burst)
  av ah af voicing / aspiration / frication amplitude, dB on the 0..63 scale (0 = off; 6 dB = x2)
  f1 f2 f3 formants, Hz (0 = keep the previous segment's)   b1 b2 b3  bandwidths, Hz
  fz       nasal zero, Hz (272 = no nasal: it cancels the fixed 272 Hz nasal pole)
  a2..a6 ab  parallel (frication) formant amplitudes, dB (ab: the bypass, a flat spectrum)
  nx       1: formant targets are the next phoneme's first segment's (HH: aspiration shaped by the vowel)
"""
FRAME_MS = 80 / (100e6 / 6144) * 1000          # 4.915 ms

ZERO = dict(d=1, s=1, av=0, ah=0, af=0, f1=0, f2=0, f3=0, b1=0, b2=0, b3=0, fz=272,
            a2=0, a3=0, a4=0, a5=0, a6=0, ab=0, nx=0)
FIELDS = list(ZERO)


def ms(x):
    return max(1, round(x / FRAME_MS))


def seg(**kw):
    s = dict(ZERO)
    s.update(kw)
    return s


def vowel(f1, f2, f3, dur, b=(70, 100, 150), av=60, end=None, split=0.55):
    """a monophthong, or a diphthong moving to end=(f1, f2, f3) after split of its time"""
    if end is None:
        return [seg(d=ms(dur), av=av, f1=f1, f2=f2, f3=f3, b1=b[0], b2=b[1], b3=b[2])]
    d1 = ms(dur * split)
    return [seg(d=d1, av=av, f1=f1, f2=f2, f3=f3, b1=b[0], b2=b[1], b3=b[2]),
            seg(d=max(1, ms(dur) - d1), av=av - 1, f1=end[0], f2=end[1], f3=end[2], b1=b[0], b2=b[1], b3=b[2])]


def sonorant(f1, f2, f3, dur, av=56, b=(80, 120, 160), fz=272):
    return [seg(d=ms(dur), av=av, f1=f1, f2=f2, f3=f3, b1=b[0], b2=b[1], b3=b[2], fz=fz)]


def fric(dur, f1, f2, f3, amps, af=60, av=0):
    a2, a3, a4, a5, a6, ab = amps
    return [seg(d=ms(dur), av=av, af=af, f1=f1, f2=f2, f3=f3, b1=200, b2=150, b3=200,
                a2=a2, a3=a3, a4=a4, a5=a5, a6=a6, ab=ab)]


def stop(locus, amps, voiced, clos=55, asp=35):
    """closure (silence, or a low voice bar), a one-frame burst, then aspiration (voiceless) or a short
    voiced release"""
    f1, f2, f3 = locus
    a2, a3, a4, a5, a6, ab = amps
    c = seg(d=ms(clos), av=40 if voiced else 0, f1=200, f2=f2, f3=f3, b1=150, b2=200, b3=250)
    b = seg(d=1, s=0, af=60, f1=f1, f2=f2, f3=f3, b1=150, b2=150, b3=200,
            a2=a2, a3=a3, a4=a4, a5=a5, a6=a6, ab=ab)
    if voiced:
        r = seg(d=ms(10), s=0, av=54, af=44, f1=f1, f2=f2, f3=f3, b1=100, b2=120, b3=170,
                a2=a2 - 6 if a2 else 0, a3=a3 - 6 if a3 else 0, a4=a4 - 6 if a4 else 0,
                a5=a5 - 6 if a5 else 0, a6=a6 - 6 if a6 else 0, ab=ab - 6 if ab else 0)
    else:
        r = seg(d=ms(asp), ah=54, f1=f1 + 150, f2=f2, f3=f3, b1=200, b2=150, b3=200, nx=1)
    return [c, b, r]


PH = {
    "PAU": [seg(d=ms(60), f1=500, f2=1400, f3=2500, b1=80, b2=100, b3=150)],
    # vowels: (F1, F2, F3), stressed duration in ms
    "IY": vowel(290, 2250, 2900, 160, b=(60, 90, 150)),
    "IH": vowel(400, 1900, 2550, 110),
    "EY": vowel(480, 1950, 2550, 180, end=(330, 2200, 2800)),
    "EH": vowel(550, 1750, 2450, 130),
    "AE": vowel(680, 1680, 2400, 190, b=(80, 100, 150)),
    "AA": vowel(730, 1100, 2450, 180, b=(80, 90, 150)),
    "AO": vowel(590, 900, 2400, 180, b=(80, 90, 150)),
    "OW": vowel(540, 1000, 2400, 180, end=(400, 800, 2300)),
    "UH": vowel(450, 1100, 2300, 110),
    "UW": vowel(340, 1100, 2250, 170, end=(300, 900, 2200), split=0.4),
    "AH": vowel(620, 1220, 2500, 130, b=(80, 100, 150)),
    "ER": vowel(470, 1350, 1700, 170, b=(70, 100, 100)),
    "AY": vowel(700, 1200, 2500, 220, end=(350, 2050, 2650)),
    "AW": vowel(700, 1250, 2500, 230, end=(420, 900, 2350)),
    "OY": vowel(550, 850, 2400, 240, end=(380, 1950, 2650)),
    # sonorants
    "W": sonorant(290, 700, 2200, 70),
    "Y": sonorant(260, 2100, 2900, 60),
    "R": sonorant(330, 1150, 1500, 70),
    "L": sonorant(330, 1050, 2600, 70, av=55),
    "M": sonorant(280, 1000, 2200, 70, av=52, b=(80, 200, 200), fz=752),
    "N": sonorant(280, 1700, 2600, 65, av=52, b=(80, 200, 200), fz=1456),
    "NG": sonorant(280, 2300, 2750, 80, av=52, b=(80, 200, 200), fz=2000),
    # fricatives: (a2, a3, a4, a5, a6, ab)
    "S": fric(110, 320, 1400, 2700, (0, 0, 0, 40, 54, 0)),
    "Z": fric(80, 250, 1400, 2700, (0, 0, 0, 38, 50, 0), af=56, av=46),
    "SH": fric(110, 300, 1850, 2500, (0, 56, 50, 48, 44, 0)),
    "ZH": fric(80, 250, 1850, 2500, (0, 52, 46, 44, 40, 0), af=56, av=46),
    "F": fric(100, 340, 1000, 2300, (0, 0, 0, 0, 30, 48), af=54),
    "V": fric(60, 250, 1000, 2300, (0, 0, 0, 0, 28, 44), af=50, av=48),
    "TH": fric(90, 320, 1400, 2700, (0, 0, 0, 0, 36, 44), af=54),
    "DH": fric(50, 250, 1400, 2700, (0, 0, 0, 0, 30, 40), af=48, av=50),
    "HH": [seg(d=ms(70), ah=56, b1=250, b2=150, b3=200, nx=1)],
    # stops: locus (F1 at release, F2, F3), burst spectrum
    "P": stop((300, 800, 2200), (0, 0, 0, 0, 0, 46), False),
    "B": stop((250, 800, 2200), (0, 0, 0, 0, 0, 44), True),
    "T": stop((300, 1750, 2700), (0, 0, 0, 44, 50, 0), False),
    "D": stop((250, 1750, 2700), (0, 0, 0, 42, 48, 0), True),
    "K": stop((300, 1900, 2400), (0, 52, 46, 40, 0, 0), False),
    "G": stop((250, 1900, 2400), (0, 50, 44, 38, 0, 0), True),
    "CH": stop((300, 1850, 2500), (0, 0, 0, 44, 50, 0), False, asp=0)[:2]
          + fric(80, 300, 1850, 2500, (0, 56, 50, 48, 44, 0)),
    "JH": stop((250, 1850, 2500), (0, 0, 0, 42, 48, 0), True)[:2]
          + fric(60, 250, 1850, 2500, (0, 52, 46, 44, 40, 0), af=54, av=48),
}

# schwa and the reduced vowels: an unstressed AH (AH0) is a schwa, shorter and central
SCHWA = vowel(500, 1400, 2500, 70, b=(80, 100, 160), av=56)

# The table above is the textbook voice. The voice that ships adds the changes model/tune.py found by
# listening with speech recognizers (voice.py, voice_tuned.json); TTS_VOICE=textbook keeps the table
# as written.
import copy as _copy  # noqa: E402

import voice as _voice  # noqa: E402

PH_TEXTBOOK, SCHWA_TEXTBOOK = _copy.deepcopy(PH), _copy.deepcopy(SCHWA)
_voice.apply(PH, SCHWA, _voice.state(), _voice.specs(PH_TEXTBOOK))

"""The tuned voice: changes to the textbook segment table (phonemes.py) and to the glottal pulse
(gen.py), found by model/tune.py, which listens with two speech recognizers (Whisper tiny.en and
Moonshine tiny) to 150 tuning sentences. The changes live in voice_tuned.json as offsets from the
textbook values, so the two voices can be compared:

    TTS_VOICE=textbook python3 ...      the hand-written table, as first shipped
    (default)                           textbook + voice_tuned.json

A parameter changes one field of one phoneme's segments (or a group of fields): a formant by a
factor, a duration by a factor, a level in dB steps, a stop's burst length in frames. Every value stays
inside its ROM field, so the RTL reads the tuned table with no change at all.
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
TUNED = os.path.join(HERE, "voice_tuned.json")

VOWELS = ["AA", "AE", "AH", "AO", "AW", "AY", "EH", "ER", "EY", "IH", "IY", "OW", "OY", "UH", "UW"]
SON = ["W", "Y", "R", "L", "M", "N", "NG"]
FRIC = ["S", "Z", "SH", "ZH", "F", "V", "TH", "DH"]
STOP = ["P", "B", "T", "D", "K", "G"]
AFF = ["CH", "JH"]
WID = dict(d=6, av=6, ah=6, af=6, f1=12, f2=12, f3=12, b1=10, b2=10, b3=10, fz=12,
           a2=6, a3=6, a4=6, a5=6, a6=6, ab=6)
GLOT_TP, GLOT_TN = 0.40, 0.16               # the textbook pulse: flow rising 40 %, falling 16 % of a period


def specs(PH):
    """the tunable parameters: dict(name, phones, kind, step, lo, hi, init). PH: the textbook table
    (only used to see which fricatives are voiced)"""
    out = []

    def add(name, phones, kind, step, lo, hi, init=0.0):
        out.append(dict(name=name, phones=phones, kind=kind, step=step, lo=lo, hi=hi, init=init))
    for v in VOWELS + ["SCHWA"]:
        n = 2 if v in ("EY", "OW", "UW", "AY", "AW", "OY") else 1
        for k in range(n):
            for f in ("f1", "f2", "f3"):
                add("%s.%d.%s" % (v, k, f), [v], ("fmul", k, f), 0.06, -0.4, 0.4)
        add(v + ".dur", [v], ("dmul", None), 0.15, -0.6, 0.8)
        add(v + ".av", [v], ("add", None, "av"), 2, -12, 6)
        add(v + ".b1", [v], ("fmul", None, "b1"), 0.2, -0.6, 1.0)
        add(v + ".b2", [v], ("fmul", None, "b2"), 0.2, -0.6, 1.0)
    for s in SON:
        for f in ("f1", "f2", "f3"):
            add("%s.%s" % (s, f), [s], ("fmul", 0, f), 0.06, -0.4, 0.4)
        add(s + ".dur", [s], ("dmul", None), 0.15, -0.6, 0.8)
        add(s + ".av", [s], ("add", None, "av"), 2, -12, 8)
        add(s + ".b2", [s], ("fmul", None, "b2"), 0.2, -0.6, 1.0)
        if s in ("M", "N", "NG"):
            add(s + ".fz", [s], ("fmul", 0, "fz"), 0.1, -0.5, 0.5)
    for s in FRIC:
        add(s + ".dur", [s], ("dmul", None), 0.15, -0.6, 0.8)
        add(s + ".af", [s], ("add", None, "af"), 2, -12, 3)
        if PH[s][0]["av"]:
            add(s + ".av", [s], ("add", None, "av"), 2, -12, 8)
        add(s + ".hi", [s], ("amp_hi", None), 2, -12, 9)     # a5, a6, ab
        add(s + ".lo", [s], ("amp_lo", None), 2, -12, 9)     # a2, a3, a4
        add(s + ".f2", [s], ("fmul", None, "f2"), 0.06, -0.4, 0.4)
    for s in STOP + AFF:
        add(s + ".clos", [s], ("dmul", 0), 0.2, -0.7, 0.8)
        add(s + ".burst", [s], ("amp_all", 1), 2, -12, 9)
        add(s + ".bd", [s], ("dset", 1), 1, 1, 4, init=1)
        add(s + ".rel", [s], ("dmul", 2), 0.2, -0.7, 1.0)
        add(s + ".f2", [s], ("fmul", None, "f2"), 0.06, -0.4, 0.4)
        add(s + ".f3", [s], ("fmul", None, "f3"), 0.06, -0.4, 0.4)
        if s in ("B", "D", "G", "JH"):
            add(s + ".vbar", [s], ("add", 0, "av"), 3, -40, 12)
        if s in ("P", "T", "K"):
            add(s + ".asp", [s], ("add", 2, "ah"), 2, -12, 8)
    add("HH.dur", ["HH"], ("dmul", None), 0.15, -0.6, 0.8)
    add("HH.ah", ["HH"], ("add", None, "ah"), 2, -12, 6)
    add("glot.tp", ["*"], ("glot",), 0.04, 0.2, 0.6, init=GLOT_TP)
    add("glot.tn", ["*"], ("glot",), 0.03, 0.05, 0.4, init=GLOT_TN)
    return out


def _clamp(f, v):
    lo = 1 if f == "d" else 20 if f in ("b1", "b2", "b3") else 272 if f == "fz" else 0
    return int(max(lo, min((1 << WID[f]) - 1, round(v))))


def apply(PH, SCHWA, state, sp):
    """change PH / SCHWA (the textbook table, copied by the caller) in place by state {name: value}"""
    for s in sp:
        v = state.get(s["name"], s["init"])
        kd = s["kind"]
        if kd[0] == "glot" or v == s["init"]:
            continue
        for p in s["phones"]:
            segs = SCHWA if p == "SCHWA" else PH[p]
            idx = range(len(segs)) if kd[1] is None else [kd[1]] if kd[1] < len(segs) else []
            for k in idx:
                g = segs[k]
                if kd[0] == "fmul":
                    if g[kd[2]]:
                        g[kd[2]] = _clamp(kd[2], g[kd[2]] * (1 + v))
                elif kd[0] == "dmul":
                    if g["s"] or kd[1] is not None:
                        g["d"] = _clamp("d", g["d"] * (1 + v))
                elif kd[0] == "dset":
                    g["d"] = _clamp("d", v)
                elif kd[0] == "add":
                    f = kd[2]
                    if g[f] or (f == "av" and kd[1] is not None and v > 0):
                        g[f] = _clamp(f, g[f] + v)
                else:
                    fl = {"amp_hi": ("a5", "a6", "ab"), "amp_lo": ("a2", "a3", "a4"),
                          "amp_all": ("a2", "a3", "a4", "a5", "a6", "ab")}[kd[0]]
                    for f in fl:
                        if g[f]:
                            g[f] = _clamp(f, g[f] + v)


def state():
    """the voice in use: {} for the textbook one"""
    if os.environ.get("TTS_VOICE", "tuned") == "textbook" or not os.path.exists(TUNED):
        return {}
    return json.load(open(TUNED))["state"]


def glot_shape(st=None):
    st = state() if st is None else st
    return st.get("glot.tp", GLOT_TP), st.get("glot.tn", GLOT_TN)

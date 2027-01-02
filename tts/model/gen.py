"""Constants and tables of the talking keyboard, shared by the model (tts_model.py) and the RTL:
`python3 gen.py` writes tts/rtl/tt_cfg.svh and the ROM images in tts/mem/ (--check: compare only).
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

CLK = 100_000_000
DIV = 6144                            # clocks per speech sample
FS = CLK / DIV                        # 16,276.04 Hz
SPF = 80                              # samples per frame (4.92 ms)
PMAX = 128                            # phonemes in a phrase

# ---- resonators ---------------------------------------------------------------------------------
FMAX = 8000
FMIN = 100                            # resonator frequency and bandwidth clamps
BMIN = 20
KF = round(4096 / FS * 65536)         # Hz -> angle index (2048 = pi), >> 16
COS = [round(131072 * math.cos(math.pi * i / 2048)) for i in range(1025)]
RTAB = [round(131072 * math.exp(-math.pi * b / FS)) for b in range(1024)]
R2TAB = [round(131072 * math.exp(-2 * math.pi * b / FS)) for b in range(1024)]
F4, B4 = 3300, 250
F5, B5 = 3850, 300
F6, B6 = 4900, 400
FNP, BNP = 272, 100                   # fixed nasal pole; the zero at FZ cancels it at 272 Hz
BNZ = 100
NZ_MIN = 17                           # fz index clamp (16 Hz steps): 272 Hz


def _rnd(x, s):
    return (x + (1 << (s - 1))) >> s


def _abc(f, b):
    n = (min(f, FMAX) * KF) >> 16
    cs = COS[n] if n <= 1024 else -COS[2048 - n]
    r, r2 = RTAB[b], R2TAB[b]
    B = _rnd(r * cs, 18)
    C = -_rnd(r2, 2)
    return 32768 - B - C, B, C


def _nz(i):
    """antiresonator coefficients for FZ = 16 i Hz: the inverse of that resonator, Q9"""
    A, B, C = _abc(16 * max(i, NZ_MIN), BNZ)
    return (round((1 << 24) / A), round(-B * 512 / A), round(-C * 512 / A))


NZTAB = [_nz(i) for i in range(128)]

# dB (0..63) -> Q15 gain; 0 is off, 6 dB doubles
DB = [0] + [round(32767 * 2 ** ((d - 63) / 6)) for d in range(1, 64)]

# phase increment per sample from F0 in Q4 Hz: 2^24 / (16 FS)
KP_SH = 10
KP = round((1 << 24) / (16 * FS) * (1 << KP_SH))


# ---- glottal source: a Rosenberg pulse's derivative (flow rising tp, falling tn of the period) ----
def glot_table(tp, tn):
    N = 256
    g = []
    for i in range(N):
        t = i / N
        if t < tp:
            v = 0.5 * (1 - math.cos(math.pi * t / tp))
        elif t < tp + tn:
            v = math.cos(math.pi * (t - tp) / (2 * tn))
        else:
            v = 0.0
        g.append(v)
    d = [g[(i + 1) % N] - g[i] for i in range(N)]
    m = max(abs(x) for x in d)
    return [round(GLOT_PEAK * x / m) for x in d]


def _glot():
    import voice
    return glot_table(*voice.glot_shape())    # textbook 0.40 / 0.16; the tuned voice's from voice_tuned.json


GLOT_PEAK = 8192
GLOT = _glot()
SEED = 0x2545F491

# ---- coefficient bank and the microprogram --------------------------------------------------------
NK = 64
KIX = {}
for _k, _n in enumerate(["R1", "R2", "R3", "R4", "R5", "NP", "NZ", "P2", "P3", "P4", "P5", "P6"]):
    KIX[_n] = 3 * _k
for _k, _n in enumerate(["GAV", "GAH", "GAF", "G2", "G3", "G4", "G5", "G6", "GAB", "ONE"]):
    KIX[_n] = 36 + _k
NEGATED = ("G3", "G5")                # Klatt's alternating signs on the parallel formants

OP_MAC, OP_ST, OP_MV, OP_OUT = 0, 1, 2, 3
REGS = ["GLOT", "NOISE", "CIN", "FIN", "ZX1", "ZX2", "ZO", "NP1", "NP2"] + \
       ["%s%d" % (r, k) for r in ("R1", "R2", "R3", "R4", "R5", "P2", "P3", "P4", "P5", "P6") for k in (1, 2)]
RIX = {n: k for k, n in enumerate(REGS)}
NR = 32
R_GLOT, R_NOISE = RIX["GLOT"], RIX["NOISE"]
OUT_SH = 15


def _program():
    p = []

    def mac(k, r, clr=0):
        p.append((OP_MAC, KIX[k] if isinstance(k, str) else k, RIX[r], clr))

    def st(r, sh=15):
        p.append((OP_ST, RIX[r], sh))

    def mv(d, s):
        p.append((OP_MV, RIX[d], RIX[s]))

    def reson(name, x):
        k = KIX[name]
        mac(k, x, 1)
        mac(k + 1, name + "1")
        mac(k + 2, name + "2")
        mv(name + "2", name + "1")
        st(name + "1")
        return name + "1"

    mac("GAV", "GLOT", 1)
    mac("GAH", "NOISE")
    st("CIN")
    mac("GAF", "NOISE", 1)
    st("FIN")
    k = KIX["NZ"]                      # the nasal zero first: it lifts the highs the pole then lowers
    mac(k, "CIN", 1)
    mac(k + 1, "ZX1")
    mac(k + 2, "ZX2")
    mv("ZX2", "ZX1")
    mv("ZX1", "CIN")
    st("ZO", 9)
    k = KIX["NP"]
    mac(k, "ZO", 1)
    mac(k + 1, "NP1")
    mac(k + 2, "NP2")
    mv("NP2", "NP1")
    st("NP1")
    x = "NP1"
    for r in ("R1", "R2", "R3", "R4", "R5"):
        x = reson(r, x)
    for r in ("P2", "P3", "P4", "P5", "P6"):
        reson(r, "FIN")
    mac("G2", "P21", 1)
    mac("G3", "P31")
    mac("G4", "P41")
    mac("G5", "P51")
    mac("G6", "P61")
    mac("GAB", "FIN")
    mac("ONE", x)
    p.append((OP_OUT, OUT_SH))
    return p


PROGRAM = _program()


# ---- x3 interpolator ------------------------------------------------------------------------------
UP_TAPS = 16                          # per phase


def _up():
    N = 3 * UP_TAPS
    fc = 7200 / (3 * FS)              # cycles per output sample
    h = []
    for n in range(N):
        t = n - (N - 1) / 2
        s = 2 * fc * (math.sin(2 * math.pi * fc * t) / (2 * math.pi * fc * t) if t else 1.0)
        w = 0.42 - 0.5 * math.cos(2 * math.pi * n / (N - 1)) + 0.08 * math.cos(4 * math.pi * n / (N - 1))
        h.append(s * w)
    g = sum(h) / 3
    return [round(32768 * x / g) for x in h]


UP_H = _up()


# ---- ROM images and tt_cfg.svh --------------------------------------------------------------------
def seg_fields():
    """(name, width) of a segment ROM word, most significant first"""
    return [("d", 6), ("s", 1), ("av", 6), ("ah", 6), ("af", 6), ("f1", 12), ("f2", 12), ("f3", 12),
            ("b1", 10), ("b2", 10), ("b3", 10), ("fz", 12), ("a2", 6), ("a3", 6), ("a4", 6), ("a5", 6),
            ("a6", 6), ("ab", 6), ("nx", 1)]


def seg_rom():
    """segment list (the 40 phonemes by index, then the schwa) and (first, count) per entry"""
    import phonemes as P
    import tables as T
    segs, ix = [], []
    for p in T.PHONES + ["SCHWA"]:
        lst = P.SCHWA if p == "SCHWA" else P.PH[p]
        ix.append((len(segs), len(lst)))
        segs += lst
    return segs, ix


def pack(vals, widths):
    w = 0
    for v, n in zip(vals, widths):
        assert 0 <= v < (1 << n), (v, n)
        w = (w << n) | v
    return w


def images():
    """file name -> (width in bits, list of values)"""
    import tables as T
    import ui as U
    tree, dic = T.shipped()
    nodes = T.flat_tree(tree)
    cls = [0xFFFF] * 512
    for c, k in tree.classes.items():
        ph = [T.code(p) for p in c] + [0xFF, 0xFF]
        cls[k] = (ph[0] << 8) | ph[1]
    keys, index, data = T.dict_rom(dic)
    segs, _ = seg_rom()
    sf = seg_fields()
    u = lambda v, n: v & ((1 << n) - 1)
    img = {
        "tt_tree.hex": (36, [pack(n, (5, 9, 16, 6)) for n in nodes]),
        "tt_cls.hex": (16, cls),
        "tt_didx.hex": (15, index),
        "tt_dict.hex": (8, data),
        "tt_seg.hex": (sum(w for _, w in sf), [pack([s[f] for f, _ in sf], [w for _, w in sf]) for s in segs]),
        "tt_glot.hex": (16, [u(v, 16) for v in GLOT]),
        "tt_cos.hex": (18, COS),
        "tt_rtab.hex": (18, RTAB),
        "tt_r2tab.hex": (18, R2TAB),
        "tt_nz.hex": (54, [pack([u(a, 18), u(b, 18), u(c, 18)], (18, 18, 18)) for a, b, c in NZTAB]),
        "tt_prog.hex": (23, [prog_word(op) for op in PROGRAM]),
        "tt_kbd.hex": (8, U.KBD),
        "tt_font.hex": (8, [int(U.FONT[c, r]) for c in range(128) for r in range(8)]),
        "tt_tmpl.hex": (10, [(a << 7) | (ch & 127) for ch, a in U.template()]),
        "tt_stat.hex": (8, stat_rom() + [0x20] * (128 - len(stat_rom()))),
    }
    return img, keys


def stat_rom():
    import ui as U
    """the status row: literal characters, or 0x80 | field << 4 | digit (numbers: 0 = ones; mode:
    the letter's place). Fields: 0 mode, 1 speed (%2d), 2 pitch (%3d), 3 words, 4 from rules (%05d)"""
    fmt = U.status_text(False, False, 88, 888, 88888, 88888)
    marks = {"MODE ": (0, 8), "SPEED ": (1, 2), "PITCH ": (2, 3), "WORDS ": (3, 5), "RULES ": (4, 5)}
    out, k = [], 0
    while k < len(fmt):
        hit = None
        for m, (f, n) in marks.items():
            if fmt.startswith(m, k - len(m)) and k >= len(m) and (f, n) and not out[-1:] == ["F"]:
                hit = (f, n)
        if hit and (fmt[k] in "8S"):
            f, n = hit
            for j in range(n):
                out.append(0x80 | (f << 4) | (j if f == 0 else n - 1 - j))
            k += n
        else:
            out.append(ord(fmt[k]))
            k += 1
    return out


def prog_word(op):
    t = op[0]
    k = ra = rb = clr = sh = 0
    if t == OP_MAC:
        k, ra, clr = op[1], op[2], op[3]
    elif t == OP_ST:
        ra, sh = op[1], op[2]
    elif t == OP_MV:
        ra, rb = op[1], op[2]
    else:
        sh = op[1]
    return (sh << 19) | (clr << 18) | (rb << 13) | (ra << 8) | (k << 2) | t


def svh():
    import ui as U  # noqa: F401
    import phonemes as P
    import tables as T
    tree, dic = T.shipped()
    keys, _, _ = T.dict_rom(dic)
    kix = {k: n for n, k in enumerate(keys)}
    _, six = seg_rom()
    nodes = T.flat_tree(tree)
    L = ["// generated by tts/model/gen.py: do not edit", ""]
    def lp(name, v, w=32):
        L.append("localparam int %s = %d;" % (name, v))
    for n, v in [("TT_DIV", DIV), ("TT_SPF", SPF), ("TT_PMAX", PMAX), ("TT_NNODE", len(nodes)),
                 ("TT_NDATA", len(T.dict_rom(dic)[2])), ("TT_NSEG", len(seg_rom()[0])),
                 ("TT_KF", KF), ("TT_FMAX", FMAX), ("TT_FMIN", FMIN), ("TT_BMIN", BMIN),
                 ("TT_KP", KP), ("TT_KP_SH", KP_SH), ("TT_NPROG", len(PROGRAM)), ("TT_OUT_SH", OUT_SH),
                 ("TT_SEED", SEED), ("TT_NZ_MIN", NZ_MIN), ("TT_UP_TAPS", UP_TAPS),
                 ("TT_PAUSE_C", P.ms(150)), ("TT_PAUSE_S", P.ms(300)), ("TT_AH0", T.code("AH0")),
                 ("TT_SCHWA", len(T.PHONES))]:
        lp(n, v)
    L.append("localparam logic [3:0] TT_ORDER [9] = '{%s};" % ", ".join("4'd%d" % o for o in tree.order))
    L.append("localparam logic [10:0] TT_NUMIX [30] = '{%s};" %
             ", ".join("11'd%d" % kix[w] for w in T.NUMBER_WORDS))
    L.append("localparam logic [10:0] TT_LETIX [27] = '{%s};" %
             ", ".join("11'd%d" % kix["#" + c] for c in "abcdefghijklmnopqrstuvwxyz'"))
    L.append("localparam logic [7:0] TT_SEGIX [%d] = '{%s};" % (len(six), ", ".join("8'd%d" % a for a, _ in six)))
    L.append("localparam logic [1:0] TT_SEGN [%d] = '{%s};" % (len(six), ", ".join("2'd%d" % n for _, n in six)))
    L.append("localparam logic [15:0] TT_DB [64] = '{%s};" % ", ".join("16'd%d" % v for v in DB))
    L.append("localparam logic signed [17:0] TT_UPH [%d] = '{%s};" %
             (len(UP_H), ", ".join(("-18'sd%d" % -v) if v < 0 else "18'sd%d" % v for v in UP_H)))
    # resonator constants (frequency, bandwidth) and the bank layout
    for n in ("F4", "B4", "F5", "B5", "F6", "B6", "FNP", "BNP"):
        lp("TT_" + n, globals()[n])
    for n, v in KIX.items():
        lp("TT_K_" + n, v)
    for n in ("GLOT", "NOISE"):
        lp("TT_R_" + n, RIX[n])
    # phoneme classes the prosody needs: vowel 1..15; voiced / voiceless consonants
    vm = vl = 0
    for k, p in enumerate(T.PHONES):
        if p in ("B", "D", "G", "V", "DH", "Z", "ZH", "JH", "M", "N", "NG", "L", "R"):
            vm |= 1 << k
        if p in ("P", "T", "K", "F", "TH", "S", "SH", "CH"):
            vl |= 1 << k
    L.append("localparam logic [39:0] TT_VOICED_C = 40'h%010x;" % vm)
    nm = []
    for p in T.PHONES + ["PAU"] * (64 - len(T.PHONES)):
        q = p if p != "PAU" else "  "
        nm.append("16'h%02x%02x" % (ord(q[0]), ord(q[1]) if len(q) > 1 else 0))
    L.append("localparam logic [15:0] TT_PNAME [64] = '{%s};" % ", ".join(nm))
    L.append("localparam logic [63:0] TT_MODE [3] = '{%s};" % ", ".join(
        "64'h" + "".join("%02x" % ord(c) for c in m) for m in ("SENTENCE", "WORD    ", "SPELL   ")))
    L.append("localparam int TT_NSTAT = %d;" % len(stat_rom()))
    L.append("localparam logic [39:0] TT_VOICELESS_C = 40'h%010x;" % vl)
    return "\n".join(L) + "\n"


def write(check=False):
    img, _ = images()
    out = {os.path.join(ROOT, "mem", f): "".join("%0*x\n" % ((w + 3) // 4, v) for v in vals)
           for f, (w, vals) in img.items()}
    out[os.path.join(ROOT, "rtl", "tt_cfg.svh")] = svh()
    bad = []
    for path, txt in out.items():
        if check:
            if not os.path.exists(path) or open(path).read() != txt:
                bad.append(path)
        else:
            open(path, "w").write(txt)
    if bad:
        print("out of date:", *bad)
        sys.exit(1)
    print("checked" if check else "wrote", len(out), "files")


if __name__ == "__main__":
    write("--check" in sys.argv)

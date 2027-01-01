"""The screen, bit exact: spectra, the text panel and the 640x480 picture (fm/rtl/fm_spec.sv,
fm_text.sv and fm_disp.sv draw the same thing; the board test compares a captured VGA frame).

Spectra (fm_spec): one 512-point complex FFT, used in turn for
  the band      512 consecutive raw I/Q samples (x = 2u - 255, << 6) at 2.048 Msps: 4 kHz a bin
  the multiplex 512 consecutive 256 kHz multiplex samples (imaginary part 0): 500 Hz a bin, bins 0..255
each windowed (Hann: w = 16384 - cos(2 pi n / 512) in Q14 from the shared sine table, x w >> 15),
loaded in bit-reversed order, 9 radix-2 stages in place (27-bit words: 16 bits in + 9 of growth + 2
spare), then per bin  p = re^2 + im^2,  L = log2q(p) (16 x log2, Mitchell),  and a running average in
Q3:  a += ((L << 3) - a) >> AV_SH.  The RTL starts a load at the first sample after it got ready;
the test reads back which sample that was.

Text (fm_text): the panel is a template of 60 rows x 80 cells. A cell is a fixed character, or one
of 64 radiotext characters, 8 PS characters, or a "slot" that a field wrote: every field turns one
number into characters (decimal with leading blanks, signed, hex, or a name from a table).

The font is Daniel Hepper's font8x8_basic (public domain, after the IBM VGA fonts; font8x8_basic.h
here), the printable ASCII characters 0x20..0x7E.
"""
import os
import re

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

N = 512
W = 27                       # FFT word
AV_SH = 3                    # spectrum averaging: 1/8 of the new frame
BASE_B, BASE_M = 270, 330    # the bottom of the two plots, in L units (1/16 octave of power, 0.188 dB)
SH_B, SH_M = 1, 2            # a pixel is 2 (band: 0.38 dB) or 4 (multiplex: 0.75 dB) L units
H_B, H_M = 128, 96           # plot heights (pixels)
SEEK_L = 350                 # seek stops at a channel whose band level (a >> 3) is at least this (the demo
                             # band: empty channels ~300, stations 380..480 at their centre bin)

# ---- layout (pixels) -------------------------------------------------------------------------------
PX0, PX1 = 64, 576           # both plots: x 64..575
BY0, BY1 = 24, 152           # band plot rows
MY0, MY1 = 168, 264          # multiplex plot rows
PSX, PSY = 64, 280           # the big PS (2x: 16 x 16 a character)
CH_HALF = 24                 # the channel filter (+-96 kHz) in band bins
MPX_MARK = (38, 76, 114)     # 19, 38, 57 kHz in multiplex bins

# colours, 12-bit RGB
C_BG, C_PLOT, C_CHAN = 0x000, 0x112, 0x223
C_BAND, C_TUNED, C_MARK, C_MPX, C_GRID = 0x0C4, 0xFD0, 0xF22, 0x0BE, 0x444
C_TEXT = (0xDDD, 0xFD0, 0x6CF, 0x777)     # template colour classes: white, yellow, cyan, grey
C_PS = 0xFD0


def load_font():
    """-> (96, 8) rows, leftmost pixel in bit 7; index = ASCII - 0x20 (95: a filled box)"""
    txt = open(os.path.join(HERE, "font8x8_basic.h")).read()
    rows = re.findall(r"\{\s*((?:0x[0-9A-Fa-f]{2},?\s*){8})\}", txt)
    f = np.zeros((96, 8), np.int64)
    for ch in range(0x20, 0x7F):
        b = [int(x, 16) for x in re.findall(r"0x[0-9A-Fa-f]{2}", rows[ch])]
        for r in range(8):
            v = b[r]
            f[ch - 0x20, r] = int("{:08b}".format(v)[::-1], 2)      # bit 0 leftmost -> bit 7 leftmost
    f[95, :] = 0xFF
    return f


FONT = load_font()


def glyph_row(ch, r):
    """the font row for any byte: 0x20..0x7F drawn (0x7F a box), everything else blank"""
    return int(FONT[ch - 0x20, r]) if 0x20 <= ch <= 0x7F else 0


# ---- spectra ---------------------------------------------------------------------------------------
def _sin():
    import fm_model as M
    return M.SIN


def log2q(x):
    if x <= 0:
        return 0
    m = int(x).bit_length() - 1
    return 16 * m + (((x << 4) >> m) & 15)


def bitrev(i, n=9):
    return int("{:0{}b}".format(i, n)[::-1], 2)


def hann():
    s = _sin()
    return np.array([16384 - int(s[(8 * n + 1024) & 4095]) for n in range(N)], np.int64)


def band_in(u8pairs):
    """512 (I, Q) byte pairs -> windowed complex input"""
    u = np.asarray(u8pairs, np.int64).reshape(-1, 2)
    w = hann()
    xi = ((2 * u[:, 0] - 255) << 6) * w >> 15
    xq = ((2 * u[:, 1] - 255) << 6) * w >> 15
    return xi, xq


def mpx_in(m):
    w = hann()
    return (np.asarray(m, np.int64) * w) >> 15, np.zeros(N, np.int64)


def fft(xr, xi):
    """the RTL's transform, integer for integer"""
    s = _sin()
    re_, im_ = np.zeros(N, np.int64), np.zeros(N, np.int64)
    for i in range(N):
        re_[bitrev(i)], im_[bitrev(i)] = xr[i], xi[i]
    lim = 1 << (W - 1)
    for st in range(9):
        half = 1 << st
        bf = np.arange(N // 2)
        j = bf & (half - 1)
        ia = ((bf >> st) << (st + 1)) | j
        ib = ia + half
        k = j << (8 - st)
        wr = np.array([s[(8 * kk + 1024) & 4095] for kk in k], np.int64)
        wi = -np.array([s[(8 * kk) & 4095] for kk in k], np.int64)
        br, bi = re_[ib], im_[ib]
        tr = (br * wr - bi * wi + 8192) >> 14
        ti = (br * wi + bi * wr + 8192) >> 14
        ar, ai = re_[ia].copy(), im_[ia].copy()
        re_[ia], im_[ia] = ar + tr, ai + ti
        re_[ib], im_[ib] = ar - tr, ai - ti
        assert np.all(np.abs(re_) < lim) and np.all(np.abs(im_) < lim), "FFT word overflow"
    return re_, im_


class Spectrum:
    """the averaged band (512 bins) and multiplex (256 bins) spectra"""

    def __init__(self):
        self.band = np.zeros(N, np.int64)
        self.mpx = np.zeros(N // 2, np.int64)

    @staticmethod
    def levels(re_, im_):
        return np.array([log2q(int(a) * int(a) + int(b) * int(b)) for a, b in zip(re_, im_)], np.int64)

    def add(self, which, xr, xi):
        L = self.levels(*fft(xr, xi))
        if which == 0:
            self.band += ((L << 3) - self.band) >> AV_SH
        else:
            self.mpx += ((L[:N // 2] << 3) - self.mpx) >> AV_SH


def spectra(u8, mpx, starts):
    """replay the RTL's frames: starts = [(which, first sample index), ...] in order"""
    sp = Spectrum()
    u = np.asarray(u8, np.int64)
    for which, s0 in starts:
        if which == 0:
            sp.add(0, *band_in(u[2 * s0:2 * s0 + 2 * N]))
        else:
            sp.add(1, *mpx_in(mpx[s0:s0 + N]))
    return sp


def seek(band, tune_khz, d):
    """the next channel (100 kHz steps, -1000..+1000 wrapping) whose level reaches SEEK_L; else tune"""
    t = tune_khz
    for _ in range(20):
        t += 100 * d
        if t > 1000:
            t -= 2100
        elif t < -1000:
            t += 2100
        if (int(band[(t >> 2) & 511]) >> 3) >= SEEK_L:
            return t
    return tune_khz


# ---- text panel -----------------------------------------------------------------------------------
PTY_NAMES = ["None", "News", "Current Affairs", "Information", "Sport", "Education", "Drama", "Culture",
             "Science", "Varied", "Pop Music", "Rock Music", "Easy Listening", "Light Classical",
             "Serious Classic", "Other Music", "Weather", "Finance", "Children's Progs", "Social Affairs",
             "Religion", "Phone-In", "Travel", "Leisure", "Jazz Music", "Country Music", "National Music",
             "Oldies Music", "Folk Music", "Documentary", "Alarm Test", "Alarm"]
TABLES = dict(
    pty=(16, PTY_NAMES),
    st=(6, ["MONO", "STEREO"]),
    tp=(2, ["  ", "TP"]),
    ta=(2, ["  ", "TA"]),
    sync=(7, ["search", "locked"]),
    run=(4, ["wait", "run"]),
    mode=(6, ["auto", "mono", "stereo", "auto"]),
    de=(4, ["off", "50us", "75us", "off"]),
)


def _tables():
    """one text ROM: every table's strings, padded to its width -> (bytes, {name: base})"""
    rom, base = [], {}
    for k, (w, names) in TABLES.items():
        base[k] = len(rom)
        for s in names:
            rom += list(s.ljust(w)[:w].encode())
    return rom, base


TEXT_ROM, TEXT_BASE = _tables()

# the numbers the panel shows, in the order of the RTL's value select (fm_text.sv "src"): each is
# (name, function of the raw state -> (value, valid))
def _cnr(s):
    v = s["q_var"]
    c16 = 2 * log2q(s["q_m1"] >> 4) - log2q(2 * v) if v > 0 else 640
    return (c16 * 1927) >> 10                 # tenths of a dB (1/16 octave = 0.188 dB)


SRC = [
    ("freq", lambda s: (s["centre"] + s["tune"], 1)),
    ("tune", lambda s: (s["tune"], 1)),
    ("vol", lambda s: (s["vol"], 1)),
    ("pi", lambda s: (s["pi"], s["pi_v"])),
    ("pty", lambda s: (s["pty"], s["pi_v"])),
    ("tp", lambda s: (s["tp"], 1)),
    ("ta", lambda s: (s["ta"], 1)),
    ("cth", lambda s: (s["ct_h"], s["ct_v"])),
    ("ctm", lambda s: (s["ct_m"], s["ct_v"])),
    ("ctoff", lambda s: (s["ct_off"] * 5, s["ct_v"])),
    ("mjd", lambda s: (s["ct_mjd"], s["ct_v"])),
    ("level", lambda s: ((log2q(s["q_pw"]) * 193) >> 10, 1)),
    ("cnr", lambda s: (_cnr(s), 1)),
    ("psnr", lambda s: ((s["p_snr"] * 1927) >> 10, 1)),
    ("st", lambda s: (s["stereo"], 1)),
    ("blend", lambda s: (s["blend"], 1)),
    ("rdsok", lambda s: ((s["rds_q"] * 100) >> 16, 1)),
    ("sync", lambda s: (s["sync"], 1)),
    ("nsync", lambda s: (s["n_sync"], 1)),
    ("ngrp", lambda s: (s["n_grp"], 1)),
    ("dgram", lambda s: (s["n_dgram"], 1)),
    ("lost", lambda s: (s["n_lost"], 1)),
    ("resync", lambda s: (s["n_resync"], 1)),
    ("asent", lambda s: (s["n_asent"], 1)),
    ("drops", lambda s: ((s["n_adrop"] + s["n_gdrop"]) & 0xFFFFFFFF, 1)),
    ("ppm", lambda s: ((s["as_step"] * 238418) >> 26, 1)),      # tenths of a ppm: step x 1e7 / STEP0
    ("fill", lambda s: (s["as_fill"], 1)),
    ("under", lambda s: (s["as_under"], 1)),
    ("asres", lambda s: (s["as_resync"], 1)),
    ("run", lambda s: (s["as_run"], 1)),
    ("mode", lambda s: (s["mode"], 1)),
    ("de", lambda s: (s["deemph"], 1)),
    ("maxb", lambda s: (s["maxb"], 1)),
]
SRC_ID = {n: k for k, (n, _) in enumerate(SRC)}

# fields: name -> (source, format, width, minimum digits); format D decimal, S signed, X hex, T table
FIELDS = [
    ("freq", "D", 6, 4), ("tune", "S", 6, 1), ("vol", "D", 2, 1), ("pi", "X", 4, 0), ("pty", "D", 2, 1),
    ("ptyn:pty", "T", 16, 0), ("tp", "T", 2, 0), ("ta", "T", 2, 0), ("cth", "D", 2, 2), ("ctm", "D", 2, 2),
    ("ctoff", "S", 4, 2), ("mjd", "D", 5, 1), ("level", "D", 3, 1), ("cnr", "S", 5, 2), ("psnr", "S", 5, 2),
    ("st", "T", 6, 0), ("blend", "D", 2, 1), ("rdsok", "D", 3, 1), ("sync", "T", 7, 0), ("nsync", "D", 5, 1),
    ("ngrp", "D", 7, 1), ("dgram", "D", 9, 1), ("lost", "D", 7, 1), ("resync", "D", 5, 1), ("asent", "D", 7, 1),
    ("drops", "D", 5, 1), ("ppm", "S", 7, 2), ("fill", "D", 4, 1), ("under", "D", 5, 1), ("asres", "D", 3, 1),
    ("run", "T", 4, 0), ("mode", "T", 6, 0), ("de", "T", 4, 0), ("maxb", "D", 1, 1),
]
SLOT0 = 72                    # slots 0..63 radiotext, 64..71 PS, 72.. fields


def _field_table():
    t, slot = [], SLOT0
    for spec, fmt, w, mind in FIELDS:
        name, _, src = spec.partition(":")
        src = src or name
        tb = TEXT_BASE[src] if fmt == "T" else 0
        t.append(dict(name=name, src=SRC_ID[src], fmt=fmt, w=w, mind=mind, slot=slot, tbase=tb))
        slot += w
    assert slot <= 256, slot
    return t


FTAB = _field_table()
FBY = {f["name"]: f for f in FTAB}
FMT_ID = dict(D=0, S=1, X=2, T=3)


def field_chars(f, v, valid):
    w, fmt = f["w"], f["fmt"]
    if not valid:
        return [ord("-")] * w
    if fmt == "T":
        return [TEXT_ROM[f["tbase"] + (v & 63) * w + i] for i in range(w)]
    if fmt == "X":
        return [ord("0123456789ABCDEF"[(v >> (4 * (w - 1 - i))) & 15]) for i in range(w)]
    neg = fmt == "S" and v < 0
    mag = (-v if neg else v) & 0xFFFFFFFF
    nd = w - 1 if fmt == "S" else w
    d = [(mag // 10 ** (nd - 1 - j)) % 10 for j in range(nd)]
    b, blank = True, []
    for j in range(nd):
        b = b and d[j] == 0 and j < nd - f["mind"]
        blank.append(b)
    out = []
    if fmt == "D":
        for j in range(nd):
            out.append(ord(" ") if blank[j] else ord("0") + d[j])
        return out
    for i in range(w):                       # S: slot i shows digit i - 1; the sign floats left
        if i == 0 or blank[i - 1]:
            nxt_blank = blank[i] if i < nd else False
            out.append(ord(" ") if nxt_blank else ord("-" if neg else "+"))
        else:
            out.append(ord("0") + d[i - 1])
    return out


def slots(state):
    """all field slots for a raw state -> {slot: char}"""
    r = {}
    for f in FTAB:
        v, ok = SRC[f["src"]][1](state)
        for i, c in enumerate(field_chars(f, v, ok)):
            r[f["slot"] + i] = c
    return r


# the template: rows of (colour class, text) pieces; {name} = every slot of a field, {name:a:b} = its
# slots a..b-1, {rt} = the 64 radiotext characters, {ps} = the 8 PS characters (small)
TEMPLATE = {
    1: [(1, " FM RADIO"), (0, "   tuned {freq:0:3}.{freq:3:6} MHz   offset {tune} kHz   "), (1, "{st}"),
        (0, "   blend {blend}/16")],
    3: [(3, " BAND")],
    19: [(3, "      -1 MHz                           0                             +1 MHz")],
    21: [(3, " MPX")],
    33: [(3, "        0        19k       38k      57k                             128 kHz")],
    35: [(3, " PS"), (0, "                      PI {pi}  PTY {pty} {ptyn}")],
    36: [(0, "                          {tp} {ta}")],
    38: [(3, " RT     "), (2, "{rt}")],
    40: [(3, " CT     "), (0, "{cth}:{ctm} UTC   local offset {ctoff:0:3}.{ctoff:3:4} h   MJD {mjd}")],
    42: [(3, " SIGNAL "), (0, "level {level} dB   CNR {cnr:0:4}.{cnr:4:5} dB   pilot SNR {psnr:0:4}.{psnr:4:5} dB")],
    44: [(3, " RDS    "), (0, "{sync}   blocks ok {rdsok} %   syncs {nsync}   groups {ngrp}")],
    46: [(3, " STREAM "), (0, "datagrams {dgram}  lost {lost}  resyncs {resync}")],
    47: [(3, "        "), (0, "audio datagrams out {asent}  dropped {drops}")],
    49: [(3, " CLOCK  "), (0, "{run} {ppm:0:6}.{ppm:6:7} ppm   fill {fill}   underruns {under}   restarts {asres}")],
    51: [(3, " MODE   "), (0, "{mode}   de-emphasis {de}   volume {vol}/16   RDS fixes {maxb}-bit bursts")],
    54: [(3, " keys: Left/Right tune 100 kHz   Up/Down seek   M mode   D de-emphasis")],
    55: [(3, "       +/- volume   R clear RDS")],
}
ROWS, COLS = 60, 80


def build_template():
    """-> array [60, 80] of 11-bit cells: {colour (2), dynamic (1), code (8)}"""
    t = np.zeros((ROWS, COLS), np.int64)
    t[:, :] = 0x20
    for r, pieces in TEMPLATE.items():
        col = 0
        for cc, text in pieces:
            k = 0
            while k < len(text):
                if text[k] == "{":
                    e = text.index("}", k)
                    spec = text[k + 1:e].split(":")
                    k = e + 1
                    if spec[0] == "rt":
                        cells = [(1, i) for i in range(64)]
                    elif spec[0] == "ps":
                        cells = [(1, 64 + i) for i in range(8)]
                    else:
                        f = FBY[spec[0]]
                        a, b = (int(spec[1]), int(spec[2])) if len(spec) == 3 else (0, f["w"])
                        cells = [(1, f["slot"] + i) for i in range(a, b)]
                else:
                    cells = [(0, ord(text[k]))]
                    k += 1
                for dyn, code in cells:
                    assert col < COLS, (r, text)
                    t[r, col] = (cc << 9) | (dyn << 8) | code
                    col += 1
    return t


TMPL = build_template()


def cell_char(cell, sl, ps, rt):
    code = cell & 255
    if not (cell >> 8) & 1:
        return code
    if code < 64:
        return rt[code]
    if code < 72:
        return ps[code - 64]
    return sl.get(code, 0x20)


def text_rows(state, ps, rt):
    """the panel as strings (for a look)"""
    sl = slots(state)
    out = []
    for r in range(ROWS):
        out.append("".join(chr(cell_char(int(c), sl, ps, rt)) if 0x20 <= cell_char(int(c), sl, ps, rt) < 0x7F
                           else " " for c in TMPL[r]))
    return out


# ---- the picture -----------------------------------------------------------------------------------
def bar(a, base, sh, h):
    v = ((int(a) >> 3) - base) >> sh
    return 0 if v < 0 else h if v > h else v


def render(state, band, mpx, ps, rt):
    """-> [480, 640] 12-bit RGB, exactly what fm_disp puts on the pins"""
    img = np.zeros((480, 640), np.int64)
    sl = slots(state)
    tx = 256 + (state["tune"] >> 2)
    hb = [bar(band[(bx + 256) & 511], BASE_B, SH_B, H_B) for bx in range(512)]
    hm = [bar(mpx[bx >> 1], BASE_M, SH_M, H_M) for bx in range(512)]
    chars = [[cell_char(int(TMPL[r, c]), sl, ps, rt) for c in range(COLS)] for r in range(ROWS)]
    for y in range(480):
        for x in range(640):
            img[y, x] = pixel(x, y, state, hb, hm, tx, chars, ps)
    return img


def pixel(x, y, state, hb, hm, tx, chars, ps):
    if PX0 <= x < PX1 and BY0 <= y < BY1:
        bx = x - PX0
        if bx == tx:
            return C_MARK
        inch = abs(bx - tx) <= CH_HALF
        if BY1 - 1 - y < hb[bx]:
            return C_TUNED if inch else C_BAND
        return C_CHAN if inch else C_PLOT
    if PX0 <= x < PX1 and MY0 <= y < MY1:
        bx = x - PX0
        if MY1 - 1 - y < hm[bx]:
            return C_MPX
        return C_GRID if (bx >> 1) in MPX_MARK else C_PLOT
    if PSX <= x < PSX + 128 and PSY <= y < PSY + 16:
        ch = ps[(x - PSX) >> 4]
        g = glyph_row(ch, (y - PSY) >> 1)
        return C_PS if (g >> (7 - (((x - PSX) & 15) >> 1))) & 1 else C_BG
    r, c = y >> 3, x >> 3
    ch = chars[r][c]
    g = glyph_row(ch, y & 7)
    if (g >> (7 - (x & 7))) & 1:
        return C_TEXT[(int(TMPL[r, c]) >> 9) & 3]
    return C_BG


def to_png(img, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rgb = np.stack([(img >> 8) & 15, (img >> 4) & 15, img & 15], -1) / 15.0
    plt.imsave(path, rgb)


# ---- ROMs for the RTL --------------------------------------------------------------------------------
def gen_svh(rom):
    vals = []
    for c in range(128):
        for r in range(8):
            vals.append(FONT[c, r] if c < 96 else 0)
    s = rom("fm_font", vals, 10, 8, signed=False,
            comment="8x8 font (font8x8_basic, public domain): a = {ASCII - 32 (7), row (3)}, leftmost pixel in bit 7")
    s += rom("fm_tmpl", [int(v) for v in TMPL.reshape(-1)], 13, 11, signed=False,
             comment="the text panel: a = row x 80 + column -> {colour (2), dynamic (1), code (8)}")
    s += rom("fm_txt", TEXT_ROM, 10, 8, signed=False, comment="names for the table fields")
    ft = []
    for f in FTAB:
        ft.append((f["src"] << 30) | (FMT_ID[f["fmt"]] << 28) | (f["w"] << 23) | (f["mind"] << 19)
                  | (f["slot"] << 11) | f["tbase"])
    s += rom("fm_fld", ft, 6, 36, signed=False,
             comment="fields: {source (6), format (2: D S X T), width (5), min digits (4), first slot (8), table base (11)}")
    s += "localparam int FM_NFLD = %d;\n" % len(FTAB)
    s += ("localparam int FM_SC_AV_SH = %d, FM_SC_BASE_B = %d, FM_SC_BASE_M = %d, FM_SC_SH_B = %d, FM_SC_SH_M = %d, "
          "FM_SC_H_B = %d, FM_SC_H_M = %d, FM_SC_SEEK_L = %d;\n" % (AV_SH, BASE_B, BASE_M, SH_B, SH_M, H_B, H_M, SEEK_L))
    return s


if __name__ == "__main__":
    st = dict(centre=98000, tune=100, vol=8, pi=0xD311, pi_v=1, pty=10, tp=1, ta=0, ct_h=12, ct_m=34, ct_off=2,
              ct_mjd=60676, ct_v=1, q_pw=5000, q_m1=60000, q_var=200, p_snr=400, stereo=1, blend=16, rds_q=65000,
              sync=1, n_sync=1, n_grp=123, n_dgram=4000, n_lost=0, n_resync=0, n_asent=100, n_adrop=0, n_gdrop=0,
              as_step=-12345678, as_fill=1024, as_under=0, as_resync=1, as_run=1, mode=0, deemph=1, maxb=2)
    for row in text_rows(st, list(b"RADIO 1 "), list(b"Now playing: a made-up song".ljust(64))):
        if row.strip():
            print(row)

"""The talking keyboard's user side, as the RTL does it: keyboard scan codes -> ASCII (tt_kbd), the line
editor (tt_edit), the screen's text (tt_con) and the picture (tt_vga).

Screen (640 x 480, 80 x 30 cells of 8 x 16: the 8 x 8 font, each row twice):
  row 0        title                                  row 1   status (mode, speed, pitch, word counts)
  rows 3..9    what was typed (scrolls)               row 11  label
  rows 12..16  the phonemes of the phrase being spoken: cyan from the dictionary, yellow from the rules;
               the one being spoken drawn inverted
  row 17       label
  y 288..319   pitch track (F0 70..197 Hz, 4 Hz a pixel)   y 320..479  F1 red, F2 green, F3 blue
               (32 Hz a pixel, 0..5 kHz, grid every kHz); a column a frame, newest at the right
The font is Daniel Hepper's font8x8_basic (public domain), shared with fm/ (fm/model/font8x8_basic.h).
"""
import os
import re

import numpy as np

import tables as T

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
COLS, TROWS = 80, 18                         # text cells (rows 18..29 are the chart)
TXT0, TXT1 = 3, 9                            # typed text rows
PH0, NPH = 12 * COLS, 5 * COLS               # phoneme area: first cell, cells
PW = 40                                      # pending word buffer (the editor)

# ---- keyboard: scan code set 2 -> ASCII (unshifted, shifted) ------------------------------------------
SCAN = {0x1C: "aA", 0x32: "bB", 0x21: "cC", 0x23: "dD", 0x24: "eE", 0x2B: "fF", 0x34: "gG", 0x33: "hH",
        0x43: "iI", 0x3B: "jJ", 0x42: "kK", 0x4B: "lL", 0x3A: "mM", 0x31: "nN", 0x44: "oO", 0x4D: "pP",
        0x15: "qQ", 0x2D: "rR", 0x1B: "sS", 0x2C: "tT", 0x3C: "uU", 0x2A: "vV", 0x1D: "wW", 0x22: "xX",
        0x35: "yY", 0x1A: "zZ", 0x16: "1!", 0x1E: "2@", 0x26: "3#", 0x25: "4$", 0x2E: "5%", 0x36: "6^",
        0x3D: "7&", 0x3E: "8*", 0x46: "9(", 0x45: "0)", 0x29: "  ", 0x52: "'\"", 0x41: ",<", 0x49: ".>",
        0x4A: "/?", 0x4C: ";:", 0x4E: "-_", 0x55: "=+", 0x54: "[{", 0x5B: "]}", 0x5D: "\\|", 0x0E: "`~"}
SPECIAL = {0x5A: 0x0D, 0x66: 0x08, 0x76: 0x1B}
SHIFTS = (0x12, 0x59)


def kbd_rom():
    """512 entries: {shift, code} -> ASCII (0: no key)"""
    rom = [0] * 512
    for c, s in SCAN.items():
        rom[c], rom[256 + c] = ord(s[0]), ord(s[1])
    for c, a in SPECIAL.items():
        rom[c] = rom[256 + c] = a
    return rom


KBD = kbd_rom()


class Kbd:
    """PS/2 bytes -> ASCII keys; E0-prefixed keys are ignored, F0 marks a release (shift tracking)"""

    def __init__(self):
        self.e0 = self.f0 = False
        self.shift = 0

    def byte(self, b):
        if b == 0xE0:
            self.e0 = True
            return None
        if b == 0xF0:
            self.f0 = True
            return None
        e0, f0 = self.e0, self.f0
        self.e0 = self.f0 = False
        if e0:
            return None
        if b in SHIFTS:
            bit = 1 if b == 0x12 else 2
            self.shift = (self.shift & ~bit) if f0 else (self.shift | bit)
            return None
        if f0:
            return None
        a = KBD[(256 if self.shift else 0) + b]
        return a or None


def ps2_bytes(text):
    """the scan codes a keyboard sends for text (shift around capitals and shifted symbols)"""
    inv = {}
    for c, s in SCAN.items():
        inv.setdefault(s[0], (c, 0))
        inv.setdefault(s[1], (c, 1))
    inv["\r"], inv["\b"], inv["\x1b"] = (0x5A, 0), (0x66, 0), (0x76, 0)
    out = []
    for ch in text:
        c, sh = inv[ch]
        if sh:
            out += [0x12]
        out += [c, 0xF0, c]
        if sh:
            out += [0xF0, 0x12]
    return out


# ---- the line editor --------------------------------------------------------------------------------
def is_wordch(a):
    return (0x61 <= (a | 0x20) <= 0x7A) or 0x30 <= a <= 0x39 or a == 0x27


class Editor:
    """keys -> bytes committed to the front end (out) and screen operations (con: ('ch', a), ('bs',),
    ('nl',)); ('abort',) in out for Esc. Modes: word (speak each word when it ends), spell (say each
    letter/digit key's name)."""

    def __init__(self):
        self.p = []
        self.out = []
        self.con = []

    def key(self, a, word=False, spell=False):
        if a == 0x1B:
            self.p = []
            self.out.append("abort")
        elif a == 0x08:
            if self.p:
                self.p.pop()
                self.con.append(("bs",))
        elif a == 0x0D:
            self.out += self.p + [0x0D]
            self.p = []
            self.con.append(("nl",))
        elif 0x20 <= a <= 0x7E:
            self.con.append(("ch", a))
            if spell and ((0x61 <= (a | 0x20) <= 0x7A) or 0x30 <= a <= 0x39):
                self.out.append(0x80 | a)
            elif is_wordch(a):
                self.p.append(a)
                if len(self.p) == PW:
                    self.out += self.p
                    self.p = []
            else:
                self.out += self.p + [a]
                self.p = []
                if word:
                    self.out.append(0x0D)


# ---- the screen's text ------------------------------------------------------------------------------
A_DIM, A_WHITE, A_TITLE, A_DICT, A_RULE, A_LABEL = 0, 1, 2, 3, 4, 5
PAL = {A_DIM: 0x888, A_WHITE: 0xEEE, A_TITLE: 0x4E6, A_DICT: 0x4DF, A_RULE: 0xFD2, A_LABEL: 0x69F}
C_BG, C_CHART, C_GRID, C_F0 = 0x000, 0x011, 0x133, 0xFE0
C_F1, C_F2, C_F3 = (0xF44, 0x822), (0x4F4, 0x282), (0x48F, 0x248)      # (sounding, silent)

TITLE = " TALKING KEYBOARD   text to speech in RTL, no CPU   Nexys A7"
LABEL_PH = " PHONEMES (cyan: dictionary, yellow: letter-to-sound rules)"
LABEL_CH = " PITCH 70-197 Hz (yellow)   FORMANTS F1 red  F2 green  F3 blue   0-5 kHz"


def template():
    """the text RAM at reset: (char, attr) per cell, 18 x 80"""
    t = [(0x20, A_DIM)] * (TROWS * COLS)

    def put(row, s, a):
        for k, ch in enumerate(s):
            t[row * COLS + k] = (ord(ch), a)
    put(0, TITLE, A_TITLE)
    put(2, "-" * 80, A_DIM)
    put(10, "-" * 80, A_DIM)
    put(11, LABEL_PH, A_LABEL)
    put(17, LABEL_CH, A_LABEL)
    return t


STATUS_COL = 1


def status_text(word, spell, spd, f0top, n_words, n_rules):
    mode = "SPELL   " if spell else "WORD    " if word else "SENTENCE"
    return "MODE %s  SPEED %2d  PITCH %3d HZ  WORDS %05d  FROM RULES %05d" % (
        mode, spd, f0top, n_words % 100000, n_rules % 100000)


class Console:
    """the text RAM: typed text, the phoneme panel, the status row"""

    def __init__(self):
        self.t = template()
        self.row, self.col = TXT0, 0
        self.pos = []                          # (first cell, length) of each shown phoneme

    def op(self, o):
        t = self.t
        if o[0] == "ch":
            t[self.row * COLS + self.col] = (o[1], A_WHITE)
            self.col += 1
            if self.col == COLS:
                self._nl()
        elif o[0] == "nl":
            self._nl()
        elif o[0] == "bs":
            if self.col == 0:
                if self.row > TXT0:
                    self.row -= 1
                    self.col = COLS - 1
                else:
                    return
            else:
                self.col -= 1
            t[self.row * COLS + self.col] = (0x20, A_WHITE)

    def _nl(self):
        self.col = 0
        if self.row == TXT1:
            for r in range(TXT0, TXT1):
                for c in range(COLS):
                    self.t[r * COLS + c] = self.t[(r + 1) * COLS + c]
            for c in range(COLS):
                self.t[TXT1 * COLS + c] = (0x20, A_DIM)
        else:
            self.row += 1

    def phrase(self, toks):
        """a phrase starts: its phonemes into the panel. toks: (code, word start, function, src)"""
        for k in range(NPH):
            self.t[PH0 + k] = (0x20, A_DIM)
        self.pos = []
        cell = 0
        for k, (c, ws, fw, src) in enumerate(toks):
            if ws and k > 0:
                cell += 1
            nm = T.name(c)
            if cell + len(nm) > NPH:
                break
            for j, ch in enumerate(nm):
                self.t[PH0 + cell + j] = (ord(ch), A_DICT if src else A_RULE)
            self.pos.append((cell, len(nm)))
            cell += len(nm) + 1

    def status(self, *a):
        s = status_text(*a)
        for k, ch in enumerate(s):
            self.t[1 * COLS + STATUS_COL + k] = (ord(ch), A_WHITE)

    def hl(self, busy, pi):
        """the inverted cells [lo, hi) of the phoneme being spoken"""
        if busy and pi < len(self.pos):
            a, n = self.pos[pi]
            return PH0 + a, PH0 + a + n
        return 0, 0


# ---- the chart ----------------------------------------------------------------------------------
NCOL = 640


def chart_col(fr):
    """a frame -> the chart RAM word: f1, f2, f3 pixels (f >> 5, 7 bits), pitch pixel (5 bits),
    sounding (voiced or noise)"""
    f0 = fr["f0"] >> 4
    p = min(max((f0 - 70) >> 2, 0), 31)
    snd = 1 if (fr["av"] or fr["af"] or fr["ah"]) else 0
    v = 1 if fr["av"] else 0
    return (min(fr["f1"] >> 5, 127), min(fr["f2"] >> 5, 127), min(fr["f3"] >> 5, 127), p, v, snd)


def pack_col(c):
    f1, f2, f3, p, v, snd = c
    return (f1 << 19) | (f2 << 12) | (f3 << 5) | (p << 0) | (v << 26) | (snd << 27)


def unpack_col(w):
    return ((w >> 19) & 127, (w >> 12) & 127, (w >> 5) & 127, w & 31, (w >> 26) & 1, (w >> 27) & 1)


# ---- the picture ----------------------------------------------------------------------------------
def load_font():
    txt = open(os.path.join(REPO, "fm", "model", "font8x8_basic.h")).read()
    rows = re.findall(r"\{\s*((?:0x[0-9A-Fa-f]{2},?\s*){8})\}", txt)
    f = np.zeros((128, 8), np.int64)
    for ch in range(0x20, 0x7F):
        b = [int(x, 16) for x in re.findall(r"0x[0-9A-Fa-f]{2}", rows[ch])]
        for r in range(8):
            f[ch, r] = int("{:08b}".format(b[r])[::-1], 2)      # leftmost pixel in bit 7
    return f


FONT = load_font()
GRID = {31, 62, 93, 125, 156}                  # 1..5 kHz at 32 Hz a pixel


def pixel_chart(x, y, cols, wptr):
    c = unpack_col(cols[(wptr + 1 + x) % NCOL])
    f1, f2, f3, p, v, snd = c
    if y < 320:
        return C_F0 if (v and 319 - y == p) else C_CHART
    h = 479 - y
    if h == f1:
        return C_F1[0 if snd else 1]
    if h == f2:
        return C_F2[0 if snd else 1]
    if h == f3:
        return C_F3[0 if snd else 1]
    return C_GRID if h in GRID else C_CHART


def render(text, lo, hi, cols, wptr):
    """text: 18 x 80 (char, attr); [lo, hi) inverted; cols: 640 chart words; wptr: newest column"""
    img = np.zeros((480, 640), np.int64)
    for y in range(480):
        for x in range(640):
            if y < 16 * TROWS:
                cell = (y >> 4) * COLS + (x >> 3)
                ch, a = text[cell]
                bit = (int(FONT[ch & 127, (y & 15) >> 1]) >> (7 - (x & 7))) & 1
                inv = lo <= cell < hi
                fg = PAL[a]
                img[y, x] = (C_BG if bit else fg) if inv else (fg if bit else C_BG)
            else:
                img[y, x] = pixel_chart(x, y, cols, wptr)
    return img


def to_rgb(img):
    r = ((img >> 8) & 15) * 17
    g = ((img >> 4) & 15) * 17
    b = (img & 15) * 17
    return np.stack([r, g, b], -1).astype(np.uint8)

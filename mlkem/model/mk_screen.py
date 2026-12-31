"""The VGA status and speed screen: 640 x 480, 80 x 30 text cells of 8 x 16 (chesshw's 8 x 8 font,
lines doubled). gen.py writes the fixed text, the field table and the strings into
rtl/mk_tables.svh; rtl/mk_text.sv fills the fields from the counters, over and over; rtl/mk_vga.sv
draws. screen() here draws the same picture from the same values (the board test compares a
captured frame with it).

Values (rtl/mk_core / the top give them in this order, VALS): the fields below refer to them by name.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "chesshw", "gfx"))
import ch_art as A   # noqa: E402

# colours (class -> 12-bit RGB)
YEL, GRY, WHT, GRN, RED, CYN = range(6)
COLS = [0xEE2, 0xAAA, 0xFFF, 0x4E4, 0xF44, 0x4DF]
SET_NAMES = ["ML-KEM-512", "ML-KEM-768", "ML-KEM-1024"]
KINDS = ["KEYGEN", "ENCAPS", "DECAPS"]

VALS = (["mode", "trng", "bench"] +
        ["us_%d_%d" % (s, k) for s in range(3) for k in range(3)] +
        ["rate_%d_%d" % (s, k) for s in range(3) for k in range(3)] +
        ["cnt_%d_%d" % (s, k) for s in range(3) for k in range(3)] +
        ["jobs", "errs", "ekbad", "dkbad", "key", "pass", "fail", "bits", "ones",
         "ljob", "lset", "lst", "lcyc", "req", "drop", "ip"])
NV = len(VALS)

# string sets: (name, [(text, class)]) - a value picks one
STRS = [
    ("mode", [("PRODUCTION - SEEDS FROM THE TRNG", GRN), ("TEST MODE - SEEDS FROM THE PC ALLOWED", RED)]),
    ("trng", [("STARTING", YEL), ("OK", GRN), ("FAIL - REPETITION", RED), ("FAIL - PROPORTION", RED),
              ("FAIL - BOTH TESTS", RED)]),
    ("onoff", [("OFF", GRY), ("ON", GRN)]),
    ("key", [("NONE", GRY), ("ML-KEM-512", WHT), ("ML-KEM-768", WHT), ("ML-KEM-1024", WHT)]),
    ("job", [("KEYGEN", WHT), ("ENCAPS", WHT), ("ENCAPS", WHT), ("DECAPS", WHT), ("DECAPS", WHT),
             ("LOAD DK", WHT), ("-", WHT), ("-", WHT)]),
    ("set", [("512", WHT), ("768", WHT), ("1024", WHT), ("-", WHT)]),
    ("st", [("OK", GRN), ("EK REJECTED", RED), ("DK REJECTED", RED), ("TEST MODE OFF", RED),
            ("BAD REQUEST", RED), ("NO KEY", RED), ("TRNG FAIL", RED), ("BENCH ON", YEL),
            ("MISMATCH", RED), ("-", WHT), ("-", WHT), ("-", WHT), ("-", WHT), ("-", WHT), ("-", WHT), ("-", WHT)]),
]
SSET = dict((n, i) for i, (n, _) in enumerate(STRS))

TITLE = "ML-KEM  FIPS 203  QUANTUM-SAFE KEY EXCHANGE IN RTL - NO CPU"

# fields: (row, col, width, kind, value, class, extra); kind "num" (right-aligned, leading zeros
# blank), "str" (extra = string set), "bar" (extra = shift: width cells of '#' up to value >> shift),
# "us" (a clock count shown as microseconds, us())
BAR_SH = 5
FIELDS = []
STATIC = [(0, 2, TITLE, YEL)]


def _f(row, col, w, kind, val, cls=WHT, extra=0):
    FIELDS.append((row, col, w, kind, VALS.index(val), cls, extra))


def _s(row, col, text, cls=GRY):
    STATIC.append((row, col, text, cls))


_s(2, 2, "MODE"); _f(2, 8, 38, "str", "mode", extra=SSET["mode"])
_s(2, 49, "TRNG"); _f(2, 55, 18, "str", "trng", extra=SSET["trng"])
_s(3, 2, "BENCH"); _f(3, 8, 3, "str", "bench", extra=SSET["onoff"])
_s(3, 14, "STORED KEY"); _f(3, 26, 11, "str", "key", extra=SSET["key"])
_s(3, 40, "BOARD 192.168.7."); _f(3, 56, 3, "num", "ip")
for k in range(3):
    _s(5, 14 + 22 * k + 8, KINDS[k], YEL)            # centred over its three columns
    _s(6, 14 + 22 * k, "    US   PER S   COUNT")
for s in range(3):
    _s(7 + s, 2, SET_NAMES[s], YEL)
    for k in range(3):
        c = 14 + 22 * k
        _f(7 + s, c, 6, "us", "us_%d_%d" % (s, k))
        _f(7 + s, c + 7, 6, "num", "rate_%d_%d" % (s, k), GRN)
        _f(7 + s, c + 14, 8, "num", "cnt_%d_%d" % (s, k))
_s(12, 2, "KEY EXCHANGES A SECOND - DECAPS   ONE # = %d" % (1 << BAR_SH), YEL)
for s in range(3):
    _s(13 + s, 2, SET_NAMES[s])
    _f(13 + s, 14, 64, "bar", "rate_%d_2" % s, GRN, BAR_SH)
_s(17, 2, "NETWORK", YEL)
_s(17, 12, "REQUESTS"); _f(17, 21, 8, "num", "req")
_s(17, 31, "JOBS"); _f(17, 36, 7, "num", "jobs")
_s(17, 45, "ERRORS"); _f(17, 52, 6, "num", "errs")
_s(17, 60, "DROPPED"); _f(17, 68, 6, "num", "drop")
_s(18, 12, "EK REJECTED"); _f(18, 23, 6, "num", "ekbad")
_s(18, 31, "DK REJECTED"); _f(18, 43, 6, "num", "dkbad")
_s(19, 2, "LAST JOB", YEL)
_f(19, 12, 7, "str", "ljob", extra=SSET["job"]); _f(19, 20, 4, "str", "lset", extra=SSET["set"])
_s(19, 26, "STATUS"); _f(19, 33, 13, "str", "lst", extra=SSET["st"])
_s(19, 48, "CLOCKS"); _f(19, 55, 9, "num", "lcyc")
_s(21, 2, "BENCH", YEL)
_s(21, 12, "KEYGEN - ENCAPS - DECAPS - SAME KEY?  PASS"); _f(21, 54, 9, "num", "pass", GRN)
_s(21, 65, "FAIL"); _f(21, 70, 6, "num", "fail", RED)
_s(22, 2, "TRNG", YEL)
_s(22, 12, "RAW BITS"); _f(22, 21, 10, "num", "bits")
_s(22, 33, "ONES IN LAST 1024"); _f(22, 51, 4, "num", "ones")
_s(24, 2, "UDP 28910 - THE PC ASKS FOR KEYGEN ENCAPS DECAPS - DK STAYS ON THE BOARD")
_s(25, 2, "SW15 TEST MODE   SW14 BENCH   SW13:12 BENCH SET   SW7:0 ADDRESS")
_s(27, 2, "NOT FOR REAL SECRETS: NO SIDE-CHANNEL PROTECTION - TRNG NOT ASSESSED", RED)


def _code(ch):
    return A.char_code(ch)


def static_grid():
    g = [[(" ", 0)] * 80 for _ in range(30)]
    for row, col, t, cl in STATIC:
        for i, ch in enumerate(t):
            g[row][col + i] = (ch, cl)
    return g


def field_text(f, vals):
    row, col, w, kind, vi, cl, extra = f
    v = int(vals[vi])
    if kind == "us":
        v = us(v)
    if kind in ("num", "us"):
        v = max(0, min(v, 10 ** w - 1))
        return [(ch, cl) for ch in ("%d" % v).rjust(w)]
    if kind == "str":
        t, c = STRS[extra][1][v] if v < len(STRS[extra][1]) else ("", cl)
        return [(ch, c) for ch in t.ljust(w)[:w]]
    n = min(w, v >> extra)
    return [("#" if i < n else " ", cl) for i in range(w)]


def text_grid(vals=None):
    g = static_grid()
    if vals is not None:
        for f in FIELDS:
            row, col = f[0], f[1]
            for i, cc in enumerate(field_text(f, vals)):
                if cc[0] != " ":
                    g[row][col + i] = cc
    return g


def screen(vals=None):
    """(480, 640) 12-bit pixels as the VGA pins show them"""
    out = np.zeros((480, 640), np.int64)
    g = text_grid(vals)
    for row in range(30):
        for col in range(80):
            ch, cl = g[row][col]
            if ch == " ":
                continue
            rows = A.font_rows(ch)
            for gy in range(8):
                for gx in range(8):
                    if rows[gy][gx] == "#":
                        out[16 * row + 2 * gy:16 * row + 2 * gy + 2, 8 * col + gx] = COLS[cl]
    return out


def us(cyc, clk_mhz=50):
    """the screen's microseconds: clocks * 5243 >> 18 (clocks / 50.0, floor)"""
    assert clk_mhz == 50
    return (cyc * 5243) >> 18


def svh():
    """the RTL tables: mk_static(row, col), mk_field(i), mk_str(set, value, char), mk_strcls(set, value)"""
    for row, col, w, kind, vi, cl, extra in FIELDS:
        assert col + w <= 80
    g = static_grid()
    L = ["// mk_static(row, col): {class[2:0], code[5:0]} of the fixed text (code 0: nothing)",
         "function automatic logic [8:0] mk_static(input logic [4:0] row, input logic [6:0] col);",
         "    case ({row, col})"]
    for r in range(30):
        for c in range(80):
            ch, cl = g[r][c]
            if ch != " ":
                L.append("        12'd%d: return 9'h%03x;" % (r * 128 + c, (cl << 6) | _code(ch)))
    L += ["        default: return 9'h0;", "    endcase", "endfunction",
          "localparam int NFIELD = %d;" % len(FIELDS),
          "localparam int NVAL = %d;" % NV,
          "// mk_field(i): {row[4:0], col[6:0], width[6:0], kind[1:0] (0 num, 1 str, 2 bar, 3 us), value[5:0], class[2:0], extra[4:0]}",
          "function automatic logic [36:0] mk_field(input logic [5:0] i);",
          "    case (i)"]
    for i, (row, col, w, kind, vi, cl, extra) in enumerate(FIELDS):
        k = ["num", "str", "bar", "us"].index(kind)
        v = (row << 32) | (col << 25) | (w << 18) | (k << 16) | (vi << 10) | (cl << 7) | (extra << 2)
        L.append("        6'd%d: return 37'h%010x;   // %s %s" % (i, v, kind, VALS[vi]))
    L += ["        default: return 37'h0;", "    endcase", "endfunction",
          "// mk_str(set, value, char): the string's character code (0 past its end)",
          "function automatic logic [5:0] mk_str(input logic [2:0] s, input logic [3:0] v, input logic [5:0] c);",
          "    case ({s, v, c})"]
    for si, (_, lst) in enumerate(STRS):
        for vi, (t, _) in enumerate(lst):
            for ci, ch in enumerate(t):
                if ch != " ":
                    L.append("        13'd%d: return 6'd%d;" % ((si << 10) | (vi << 6) | ci, _code(ch)))
    L += ["        default: return 6'd0;", "    endcase", "endfunction",
          "function automatic logic [2:0] mk_strcls(input logic [2:0] s, input logic [3:0] v);",
          "    case ({s, v})"]
    for si, (_, lst) in enumerate(STRS):
        for vi, (_, cl) in enumerate(lst):
            L.append("        7'd%d: return 3'd%d;" % ((si << 4) | vi, cl))
    L += ["        default: return 3'd2;", "    endcase", "endfunction",
          "// colours of the classes",
          "function automatic logic [11:0] mk_col(input logic [2:0] c);",
          "    case (c)"]
    for i, c in enumerate(COLS):
        L.append("        3'd%d: return 12'h%03x;" % (i, c))
    L += ["        default: return 12'hFFF;", "    endcase", "endfunction"]
    return L

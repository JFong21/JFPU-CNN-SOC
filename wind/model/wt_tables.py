"""Tables of the wind tunnel, shared by the model and the RTL (writes rtl/wt_tables.svh):
settings (inflow speed, relaxation time) with their 7-segment digits, the two colour maps, the
obstacle presets (a little program for the painter) and the airfoil bitmap.

  python3 wt_tables.py        regenerate ../rtl/wt_tables.svh
"""
import math
import os

import numpy as np

import wt_model as m

BW, BH = 256, 64                       # the board's grid (presets are drawn for it)

# ---------------------------------------------------------------- colour maps (RGB444)


def turbo(x):
    """Google's Turbo colour map, polynomial fit (Mikhailov 2019)"""
    r = 0.13572138 + x * (4.61539260 + x * (-42.66032258 + x * (132.13108234 + x * (-152.94239396 + x * 59.28637943))))
    g = 0.09140261 + x * (2.19418839 + x * (4.84296658 + x * (-14.18503333 + x * (4.27729857 + x * 2.82956604))))
    b = 0.10667330 + x * (12.64194608 + x * (-60.58204836 + x * (110.36276771 + x * (-89.90310912 + x * 27.34824973))))
    return [min(1.0, max(0.0, v)) for v in (r, g, b)]


def q4(c):
    return [min(15, int(round(v * 15))) for v in c]


def pal_speed():
    """speed index 0..255 -> turbo (dark blue = still, red = fast)"""
    return [q4(turbo(i / 255)) for i in range(256)]


def pal_vort():
    """vorticity byte (two's complement): clockwise on screen (positive) orange to yellow,
    anticlockwise blue to cyan, no spin black"""
    out = []
    for b in range(256):
        v = b - 256 if b >= 128 else b
        t = math.sqrt(min(1.0, abs(v) / 127))
        out.append(q4((t, 0.75 * t * t, 0.1 * t) if v > 0 else (0.1 * t, 0.75 * t * t, t)))
    return out


def rgb12(c):
    return (c[0] << 8) | (c[1] << 4) | c[2]


# ---------------------------------------------------------------- obstacles
OP_END, OP_CLEAR, OP_RECT, OP_CIRC, OP_BMP = 0, 1, 2, 3, 4
BMP_W, BMP_H = 64, 16


def airfoil_bitmap(chord=60, aoa_deg=8.0, t=0.12, mc=0.02, pc=0.4):
    """NACA 2412 at 8 degrees angle of attack (nose up: the trailing edge lower on the screen),
    cells whose centre is inside the section"""
    xs = np.linspace(0, 1, 400)
    yt = 5 * t * (0.2969 * np.sqrt(xs) - 0.1260 * xs - 0.3516 * xs ** 2 + 0.2843 * xs ** 3 - 0.1036 * xs ** 4)
    yc = np.where(xs < pc, mc / pc ** 2 * (2 * pc * xs - xs ** 2), mc / (1 - pc) ** 2 * ((1 - 2 * pc) + 2 * pc * xs - xs ** 2))
    a = math.radians(aoa_deg)
    bmp = np.zeros((BMP_H, BMP_W), dtype=bool)
    x0, y0 = 2.0, 4.0                      # leading edge in the bitmap
    for by in range(BMP_H):
        for bx in range(BMP_W):
            # cell centre -> airfoil frame (y up), rotate back by the angle of attack
            px, py = (bx + 0.5 - x0) / chord, -(by + 0.5 - y0) / chord
            u = px * math.cos(a) - py * math.sin(a)
            v = px * math.sin(a) + py * math.cos(a)
            if 0 <= u <= 1:
                k = min(399, int(u * 399))
                if yc[k] - yt[k] <= v <= yc[k] + yt[k]:
                    bmp[by, bx] = True
    return bmp


def presets():
    """preset k -> list of painter ops (op, val, x0, y0, x1, y1)"""
    P = {
        0: [],
        1: [(OP_CIRC, 1, 48, 32, 6, 0)],                                       # cylinder
        2: [(OP_BMP, 1, 40, 26, 0, 0)],                                        # airfoil
        3: [(OP_RECT, 1, 48, 22, 49, 41)],                                     # flat plate
        4: [(OP_RECT, 1, 0, 36, 39, 63)],                                      # backward step
        5: [(OP_CIRC, 1, 48, 21, 5, 0), (OP_CIRC, 1, 48, 43, 5, 0)],           # two cylinders
        6: [(OP_RECT, 1, 40, 24, 51, 39), (OP_RECT, 1, 96, 30, 103, 37),        # city blocks
            (OP_RECT, 1, 150, 18, 157, 29), (OP_RECT, 1, 150, 40, 157, 51)],
        7: [(OP_RECT, 1, 64, 0, 67, 25), (OP_RECT, 1, 64, 38, 67, 63)],        # slit
    }
    return {k: [(OP_CLEAR, 0, 0, 0, 0, 0)] + v + [(OP_END, 0, 0, 0, 0, 0)] for k, v in P.items()}


# wind speed and tau each preset loads (table indices, wt_model.U_TAB / TAU_TAB). BGK at the
# default u 0.1 / tau 0.54 blows up behind the plate's and the blocks' sharp corners and in the
# slit's jet (the float model too); these keep every preset stable, with a wind step to spare
# (test_model.py::test_presets_stable).
PRESET_SET = {0: (20, 5), 1: (20, 5), 2: (20, 5), 3: (16, 7), 4: (20, 5), 5: (20, 5), 6: (16, 7), 7: (6, 7)}


def program():
    """all presets in one ROM: (words, start index of each preset)"""
    words, start = [], []
    for k, ops in sorted(presets().items()):
        start.append(len(words))
        words += ops
    return words, start


def op_word(op):
    o, v, x0, y0, x1, y1 = op
    return (o << 33) | (v << 32) | (x0 << 24) | (y0 << 16) | (x1 << 8) | y1


def paint(mask, op, bmp=None):
    """what the painter does for one op (mask is (H, W) bool, edited in place)"""
    o, v, x0, y0, x1, y1 = op
    h, w = mask.shape
    if o == OP_CLEAR:
        mask[:, :] = bool(v)
    elif o == OP_RECT:
        mask[y0:min(h, y1 + 1), x0:min(w, x1 + 1)] = bool(v)
    elif o == OP_CIRC:
        m.circle(mask, x0, y0, x1, bool(v))
    elif o == OP_BMP:
        b = airfoil_bitmap() if bmp is None else bmp
        for by in range(BMP_H):
            for bx in range(BMP_W):
                if b[by, bx] and y0 + by < h and x0 + bx < w:
                    mask[y0 + by, x0 + bx] = bool(v)
    return mask


def preset_mask(k, w=BW, h=BH):
    mask = np.zeros((h, w), dtype=bool)
    bmp = airfoil_bitmap()
    for op in presets()[k]:
        paint(mask, op, bmp)
    return mask


# ---------------------------------------------------------------- the .svh
def write_svh(path):
    words, start = program()
    bmp = airfoil_bitmap()
    L = ["// Generated by wind/model/wt_tables.py: do not edit.", ""]
    L.append("localparam int N_U = %d, N_TAU = %d, N_PRESET = %d;" % (len(m.U_TAB), len(m.TAU_TAB), len(start)))
    L.append("localparam int U_DEF = %d, TAU_DEF = %d, GAIN_DEF = %d;" % (m.U_DEF, m.TAU_DEF, m.GAIN_DEF))
    L.append("// inflow speed u (cells/step): momentum units 2^-%d, and u x 1000 in BCD" % m.F)
    L.append("localparam logic [17:0] U_J [N_U] = '{%s};" % ", ".join("18'd%d" % m.u_j(i) for i in range(len(m.U_TAB))))
    L.append("localparam logic [15:0] U_BCD [N_U] = '{%s};" % ", ".join("16'h%04x" % m.bcd(round(u * 1000)) for u in m.U_TAB))
    L.append("// relaxation time tau: omega = 1/tau in Q.%d, and tau x 1000 in BCD" % m.OBITS)
    L.append("localparam logic [15:0] OMEGA [N_TAU] = '{%s};" % ", ".join("16'd%d" % m.omega_q(i) for i in range(len(m.TAU_TAB))))
    L.append("localparam logic [15:0] TAU_BCD [N_TAU] = '{%s};" % ", ".join("16'h%04x" % m.bcd(round(t * 1000)) for t in m.TAU_TAB))
    L.append("// colour maps, RGB444: speed (turbo) and vorticity (signed byte)")
    for name, pal in (("PAL_SPEED", pal_speed()), ("PAL_VORT", pal_vort())):
        L.append("localparam logic [11:0] %s [256] = '{" % name)
        for r in range(0, 256, 16):
            L.append("    " + ", ".join("12'h%03x" % rgb12(c) for c in pal[r:r + 16]) + ("," if r < 240 else ""))
        L.append("};")
    L.append("// painter program: {op 3, value, x0 8, y0 8, x1 8, y1 8}; op 0 end, 1 clear, 2 rectangle")
    L.append("// (x0,y0)-(x1,y1), 3 disc centre (x0,y0) radius x1, 4 airfoil bitmap at (x0,y0)")
    L.append("localparam int N_PROG = %d;" % len(words))
    L.append("localparam logic [35:0] PROG [N_PROG] = '{%s};" % ", ".join("36'h%09x" % op_word(o) for o in words))
    L.append("localparam logic [7:0] PRESET_AT [N_PRESET] = '{%s};" % ", ".join("8'd%d" % s for s in start))
    L.append("// wind speed and tau index each preset loads (stable for its shape)")
    L.append("localparam logic [5:0] PRESET_U [N_PRESET] = '{%s};" % ", ".join("6'd%d" % PRESET_SET[k][0] for k in range(len(start))))
    L.append("localparam logic [3:0] PRESET_TAU [N_PRESET] = '{%s};" % ", ".join("4'd%d" % PRESET_SET[k][1] for k in range(len(start))))
    L.append("localparam int BMP_W = %d, BMP_H = %d;" % (BMP_W, BMP_H))
    L.append("// airfoil (NACA 2412, 8 degrees): row by row, bit x = column x")
    rows = [sum(1 << x for x in range(BMP_W) if bmp[y, x]) for y in range(BMP_H)]
    L.append("localparam logic [%d:0] BMP [BMP_H] = '{%s};" % (BMP_W - 1, ", ".join("64'h%016x" % r for r in rows)))
    open(path, "w").write("\n".join(L) + "\n")


if __name__ == "__main__":
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rtl", "wt_tables.svh")
    write_svh(out)
    b = airfoil_bitmap()
    for row in b:
        print("".join("#" if v else "." for v in row))

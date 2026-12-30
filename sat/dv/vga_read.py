"""Reads a VGA frame dumped by the board testbench (PPM, 4-bit colours) and finds the Sudoku
digits drawn in it (sat_vga.sv: 40-pixel cells from (40, 60), 4x font)."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))


def read_ppm(path):
    t = open(path).read().split()
    assert t[0] == "P3"
    w, h = int(t[1]), int(t[2])
    v = list(map(int, t[4:]))
    return [[tuple(v[3 * (y * w + x):3 * (y * w + x) + 3]) for x in range(w)] for y in range(h)]


def _font():
    sys.path.insert(0, os.path.join(REPO, "chesshw", "gfx"))
    import ch_art
    return {d: [int(r.replace('#', '1').replace('.', '0'), 2) for r in ch_art.font_rows(str(d))]
            for d in range(1, 10)}


def sudoku_digits(img):
    """-> (81 digits (0 = blank), 81 colour names 'given' (white) / 'solved' (green) / 'search' / '')"""
    font = _font()
    digs, cols = [], []
    for c in range(81):
        x0, y0 = 40 + 40 * (c % 9) + 4, 60 + 40 * (c // 9) + 4
        bits, colour = [], ""
        for fr in range(8):
            row = 0
            for fc in range(8):
                px = img[y0 + 4 * fr + 1][x0 + 4 * fc + 1]
                on = px != (0, 0, 0) and px != (2, 2, 8)
                row = (row << 1) | int(on)
                if on:
                    colour = {(15, 15, 15): "given", (2, 14, 2): "solved", (0, 13, 13): "search"}.get(px, "?")
            bits.append(row)
        d = 0
        for k, rows in font.items():
            if list(rows) == bits:
                d = k
        digs.append(d)
        cols.append(colour if d else "")
    return digs, cols


def text_line(img, row, n=13):
    """the text panel (sat_vga.sv: x >= 432, 16-pixel cells, 2x font): characters of text row
    `row`, blanks around them stripped"""
    sys.path.insert(0, os.path.join(REPO, "chesshw", "gfx"))
    import ch_art
    font = {}
    for ch in ch_art.FONT_ORDER[1:]:
        font[tuple(int(r.replace('#', '1').replace('.', '0'), 2) for r in ch_art.font_rows(ch))] = ch
    out = ""
    for i in range(n):
        x0, y0 = 432 + 16 * i, 16 * row
        bits = []
        for fr in range(8):
            r = 0
            for fc in range(8):
                r = (r << 1) | int(img[y0 + 2 * fr][x0 + 2 * fc] != (0, 0, 0))
            bits.append(r)
        out += font.get(tuple(bits), " " if not any(bits) else "?")
    return out.strip()

"""Bit-exact model of the robot mapper (slam/rtl/). It is the specification: the RTL does exactly
this, integer for integer, and slam/dv compares the two. (sl_world.py, written apart, simulates the
robot, its wheels and its lidar in floating point.)

The board does 2D laser SLAM: for every scan it finds where the robot is by matching the scan
against the map built so far (correlative scan matching), then adds the scan to the map
(occupancy grid). No loop closure: the map is the reference the robot keeps coming back to.

Numbers
  map      MAP x MAP = 512 x 512 cells of CELL_MM = 50 mm (25.6 m square); cell (x, y), y up.
           Each cell holds a log-odds value L, int8 in [-lmax, +lmax]: > 0 probably a wall, < 0
           probably free, 0 unknown.
  pose     x, y in cells with 8 fraction bits (Q9.8, 0 .. 131071), heading th in 1/65536 of a
           turn (16 bits, wraps, counter-clockwise from +x).
  ranges   mm, 16 bits; 0 = nothing came back.
  sin/cos  COS[i] = round(cos(2 pi i / 4096) x 2^22 / 50), i = 0..4095, 18-bit signed: a cosine
           already divided by the cell size, so mm x COS >> 14 is in Q8 cells. An angle a looks up
           i = ((a + 8) >> 4) mod 4096 (cos) and i - 1024 (sin).
  rotate   rot(bx, by, u, v, a) = (bx + rnd(u C - v S), by + rnd(u S + v C)), C = COS[cos index],
           S = COS[sin index], rnd(p) = (p + 2^13) >> 14 (floor): one DSP unit does all of it.

Per scan (seq, odometry pose ox oy oth in mm/mm/turn, n beams, beam angles a0 + i da in the robot
frame, n ranges):
 1. Predict. The first scan after a reset: pred = pose (the start). Otherwise dxo = sat16(ox -
    ox_prev), dyo = sat16(oy - oy_prev) (mm, odometry frame), dth = oth - oth_prev, and
    (px, py) = rot(x, y, dxo, dyo, th - oth_prev), pth = th + dth, clamped into the map
    (0 .. 131071). The same step moves the dead-reckoning pose dr (the odometry alone, drawn on
    the screen next to the SLAM path). Then ox_prev, oy_prev, oth_prev = ox, oy, oth.
 2. Match (when cfg.match). Candidates: heading pth + k step for k = -K..K, and cell shifts dx, dy
    in -W..W (W = 8: 17 x 17 per heading). A beam is used if rmin <= r <= rmax (r != 0). For
    heading hk, its end (ex, ey) = rot(px, py, r, 0, hk + a0 + i da), cell (ex >> 8, ey >> 8);
    beams whose cell is within W + 1 of the map's edge are skipped for that heading. The raw
    grid raw[dy][dx] = sum over used beams of sc(L[ey + dy][ex + dx]), sc(L) = max(L, 0), for
    dx, dy in -(W + 1)..W + 1 (19 x 19); the score is raw blurred by [1 2 1] x [1 2 1]:
    score(dx, dy) = sum of raw(dx + a, dy + b) x BLUR[a + 1] x BLUR[b + 1] over a, b in -1..1,
    which is the same as matching against the map blurred by that kernel (a beam that lands a
    cell off a wall still scores; without it, matching a sparse young map sticks). Penalised
    score ps = score - pxy (|dx| + |dy|) - pth, pxy = (lxy (used + 16)) >> 4, pth = (lth |k|
    (used + 16)) >> 4, used = the beams used at that heading: the penalty grows with the score
    it is weighed against, so lxy is a penalty a cell per 16 beams (+ 16: never 0, so a scan
    with no beams keeps the prediction) (the odometry's word counts the same
    however many beams come back; it stays where the odometry says when the scan can't tell,
    as along a long aisle or on an empty map). The best ps wins; ties: the first in the order
    k, dy, dx ascending. pose = (px + 256 dx, py + 256 dy, pth + k step), clamped.
    When cfg.match is off: pose = pred (mapping with the odometry alone).
 3. Update the map (when cfg.map), beams in order: a beam with r != 0 and r >= rmin; hit = r <=
    rmax; its end cell (x1, y1) from rot(x, y, min(r, rmax), 0, th + a0 + i da) >> 8; skipped if
    outside the map. The cells of the line from the robot's cell (x >> 8, y >> 8) to (x1, y1)
    (line(): Bresenham, max(|dx|, |dy|) + 1 cells) get L - lfree, except the last, which gets
    L + locc if hit and L >= 0 there (a wall hit), L + ldyn if hit and L < 0 (the map says the
    cell is free: most likely someone walking by, so it counts for little; a new object that
    stays still gets in after a while), else L - lfree; each clamped to [-lmax, lmax].
    Walls join up: when this beam is a wall hit and the beam before it (i - 1) was too, and
    their end cells are at most gap cells apart (max(|dx|, |dy|)), the cells between them
    (line(prev end, this end) without its two ends) get L + locc. At a grazing angle a lidar's
    beams land far apart on a wall (34 cm at 6 m along a 1.25 m-away aisle wall); left as
    dots, the map rewards the pose that puts the next scan's beams on the same dots, and the
    match sticks where it was (the aisle creep); joined, the wall is a line, and sliding along
    it scores the same. gap = 0: no joining.
 4. The overlay (the screen's layers, 1 bit a cell each): the scan layer loses last scan's dots
    and gets this scan's hit cells; the SLAM path layer gets line(old pose cell, new pose cell),
    the odometry layer line(old dr cell, new dr cell) (the first scan: a dot).
The reply: seq, pose, dr, the best score (raw), dx dy k, the beams used at the best heading.
"""
import math

import numpy as np

MAP = 512
CELL_MM = 50
W = 8                           # shift window: -W..W cells
NW = 2 * W + 1
BLUR = [1, 2, 1]                # the score grid's blur, in x and in y
BR = len(BLUR) // 2             # so the raw grid is -(W + BR)..W + BR: 19 x 19
NR = NW + 2 * BR
NBMAX = 720                     # beams a scan at most
KMAX = 15                       # heading candidates -K..K, K <= KMAX
PMAX = MAP * 256 - 1            # pose limit (Q8)
START = (256 * 256, 256 * 256, 0)
LTH_DEF = 2

COS = [int(round(math.cos(2 * math.pi * i / 4096) * (1 << 22) / CELL_MM)) for i in range(4096)]

CFG_DEF = dict(k=10, step=64, lxy=128, lth=LTH_DEF, locc=24, lfree=3, lmax=100, rmin=150, rmax=12000,
               match=1, map=1, sx=START[0], sy=START[1], sth=START[2], gap=20, ldyn=2)

# ---- network ------------------------------------------------------------------------------------
PORT = 28960
HDR = 24                        # scan header: "SLS" 0 seq(32) ox(32) oy(32) oth(16) n(16) a0(16) da(16)
STATS = ["scans", "bad", "dropped", "replies", "busy_clk", "match_clk", "update_clk", "last_clk",
         "resets", "map_reads", "cfgs", "rx_dgram", "used", "score", "frames", "rep_dropped"]


def sat16(v):
    return max(-32768, min(32767, v))


def clampp(v):
    return max(0, min(PMAX, v))


def cidx(a):
    return ((a + 8) >> 4) & 4095


def rnd(p):
    return (p + 8192) >> 14


def rot(bx, by, u, v, a):
    i = cidx(a & 0xFFFF)
    c, s = COS[i], COS[(i - 1024) & 4095]
    return bx + rnd(u * c - v * s), by + rnd(u * s + v * c)


def line(x0, y0, x1, y1):
    """the cells from (x0, y0) to (x1, y1): Bresenham in its all-octant form (err = dx - dy;
    e2 = 2 err; step x if e2 > -dy, step y if e2 < dx), max(|dx|, |dy|) + 1 cells"""
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx = 1 if x1 >= x0 else -1
    sy = 1 if y1 >= y0 else -1
    err = dx - dy
    x, y = x0, y0
    out = []
    while True:
        out.append((x, y))
        if x == x1 and y == y1:
            return out
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy


_COSA = np.array(COS, dtype=np.int64)


def _ends(px, py, th, r, a0, da):
    """beam ends (Q8) for an array of ranges r at heading th (vectorised rot with v = 0)"""
    n = len(r)
    a = (th + a0 + da * np.arange(n, dtype=np.int64)) & 0xFFFF
    i = ((a + 8) >> 4) & 4095
    c, s = _COSA[i], _COSA[(i - 1024) & 4095]
    return px + ((r * c + 8192) >> 14), py + ((r * s + 8192) >> 14)


class Slam:
    def __init__(self, **cfg):
        self.cfg = dict(CFG_DEF)
        self.cfg.update(cfg)
        self.reset()

    def reset(self):
        c = self.cfg
        self.L = np.zeros((MAP, MAP), dtype=np.int64)          # [y][x]
        self.ov = np.zeros((3, MAP, MAP), dtype=np.uint8)      # scan, SLAM path, odometry path
        self.pose = [c["sx"], c["sy"], c["sth"]]
        self.dr = list(self.pose)
        self.first = True
        self.oprev = (0, 0, 0)
        self.last_dots = []
        self.scans = 0
        self.view = (0, 0)
        self.last = None

    # ---- 1. predict --------------------------------------------------------------------------------
    def _predict(self, p, dxo, dyo, dth, oth_prev):
        x, y = rot(p[0], p[1], dxo, dyo, (p[2] - oth_prev) & 0xFFFF)
        return [clampp(x), clampp(y), (p[2] + dth) & 0xFFFF]

    # ---- 2. match ----------------------------------------------------------------------------------
    def match(self, pred, ranges, a0, da):
        c = self.cfg
        r = np.asarray(ranges, dtype=np.int64)
        use = (r != 0) & (r >= c["rmin"]) & (r <= c["rmax"])
        idx = np.nonzero(use)[0]
        rr = r[idx]
        sc = np.maximum(self.L, 0)
        off = np.arange(-W - BR, W + BR + 1)
        kern = np.outer(BLUR, BLUR)
        best = None
        K = min(c["k"], KMAX)
        for k in range(-K, K + 1):
            hk = (pred[2] + k * c["step"]) & 0xFFFF
            # ends of the used beams only: beam i keeps its own angle a0 + i da
            n = len(r)
            a = (hk + a0 + da * np.arange(n, dtype=np.int64)) & 0xFFFF
            a = a[idx]
            ii = ((a + 8) >> 4) & 4095
            cc, ss = _COSA[ii], _COSA[(ii - 1024) & 4095]
            ex = (pred[0] + ((rr * cc + 8192) >> 14)) >> 8
            ey = (pred[1] + ((rr * ss + 8192) >> 14)) >> 8
            ok = (ex >= W + BR) & (ex < MAP - W - BR) & (ey >= W + BR) & (ey < MAP - W - BR)
            ex, ey = ex[ok], ey[ok]
            used = int(ok.sum())
            if used:
                win = sc[(ey[:, None, None] + off[None, :, None]), (ex[:, None, None] + off[None, None, :])]
                raw = win.sum(axis=0)                        # [dy][dx], -W-BR..W+BR
            else:
                raw = np.zeros((NR, NR), dtype=np.int64)
            score = np.zeros((NW, NW), dtype=np.int64)
            for a in range(2 * BR + 1):
                for b in range(2 * BR + 1):
                    score += kern[a, b] * raw[a:a + NW, b:b + NW]
            o = np.arange(-W, W + 1)
            pxy, pth = (c["lxy"] * (used + 16)) >> 4, (c["lth"] * abs(k) * (used + 16)) >> 4
            pen = pxy * (np.abs(o)[:, None] + np.abs(o)[None, :]) + pth
            ps = score - pen
            j = int(np.argmax(ps))                           # first of the largest, dy-major
            if best is None or ps.flat[j] > best[0]:
                best = (int(ps.flat[j]), int(score.flat[j]), j % NW - W, j // NW - W, k, used)
        _, score, dx, dy, k, used = best
        pose = [clampp(pred[0] + 256 * dx), clampp(pred[1] + 256 * dy), (pred[2] + k * c["step"]) & 0xFFFF]
        return pose, dict(score=score, dx=dx, dy=dy, k=k, used=used)

    # ---- 3. update ---------------------------------------------------------------------------------
    def update(self, pose, ranges, a0, da):
        c = self.cfg
        L = self.L
        x0, y0 = pose[0] >> 8, pose[1] >> 8
        dots = []
        lmax, locc, lfree, gap = c["lmax"], c["locc"], c["lfree"], c["gap"]

        def clamp(v):
            # both ways: a cell above a lowered lmax (config without a reset) comes down to it
            return max(-lmax, min(lmax, v))
        prev = None                     # the last beam's end, if it was a wall hit (joins the next)
        for i, r in enumerate(ranges):
            if r == 0 or r < c["rmin"]:
                prev = None
                continue
            hit = r <= c["rmax"]
            ex, ey = rot(pose[0], pose[1], min(r, c["rmax"]), 0, pose[2] + a0 + i * da)
            x1, y1 = ex >> 8, ey >> 8
            if not (0 <= x1 < MAP and 0 <= y1 < MAP):
                prev = None
                continue
            if c["map"]:
                cells = line(x0, y0, x1, y1)
                for (x, y) in cells[:-1]:
                    L[y, x] = clamp(L[y, x] - lfree)
                wall = hit and L[y1, x1] >= 0
                L[y1, x1] = clamp(L[y1, x1] + ((locc if wall else c["ldyn"]) if hit else -lfree))
                if wall and prev is not None and max(abs(x1 - prev[0]), abs(y1 - prev[1])) <= gap:
                    for (x, y) in line(prev[0], prev[1], x1, y1)[1:-1]:
                        L[y, x] = clamp(L[y, x] + locc)
                prev = (x1, y1) if wall else None
            if hit:
                dots.append((x1, y1))
        return dots

    # ---- a whole scan ------------------------------------------------------------------------------
    def scan(self, rec):
        c = self.cfg
        ranges = rec["ranges"][:NBMAX]
        a0, da = rec["a0"], rec["da"]
        o = (rec["ox"], rec["oy"], rec["oth"])
        if self.first:
            pred, dr = list(self.pose), list(self.dr)
        else:
            dxo, dyo = sat16(o[0] - self.oprev[0]), sat16(o[1] - self.oprev[1])
            dth = (o[2] - self.oprev[2]) & 0xFFFF
            pred = self._predict(self.pose, dxo, dyo, dth, self.oprev[2])
            dr = self._predict(self.dr, dxo, dyo, dth, self.oprev[2])
        if c["match"]:
            pose, info = self.match(pred, ranges, a0, da)
        else:
            pose, info = list(pred), dict(score=0, dx=0, dy=0, k=0, used=0)
        dots = self.update(pose, ranges, a0, da)
        # overlay
        for (x, y) in self.last_dots:
            self.ov[0, y, x] = 0
        for (x, y) in dots:
            self.ov[0, y, x] = 1
        self.last_dots = dots
        for layer, old, new in ((1, self.pose, pose), (2, self.dr, dr)):
            a = (new[0] >> 8, new[1] >> 8) if self.first else (old[0] >> 8, old[1] >> 8)
            for (x, y) in line(a[0], a[1], new[0] >> 8, new[1] >> 8):
                self.ov[layer, y, x] = 1
        self.pose, self.dr = pose, dr
        self.oprev = o
        self.first = False
        self.scans += 1
        self.last = dict(seq=rec["seq"], pose=tuple(pose), dr=tuple(dr), **info)
        return self.last


# ---- helpers for the tests and the evaluation ------------------------------------------------------

def pose_m(p):
    """a Q8 map pose -> metres and radians, in the world frame (start at the origin)"""
    return ((p[0] - START[0]) / 256 * CELL_MM / 1000, (p[1] - START[1]) / 256 * CELL_MM / 1000,
            p[2] * 2 * math.pi / 65536)


# ---- the screen (sl_vga, sl_text) -----------------------------------------------------------------
# 640 x 480: the map 1:1 in x, y < 480 (map column vx + x, row vy + 479 - y: north up), the text
# panel at x >= 480 (20 columns of 8 x 16 cells: text columns 60..79 of 80, the 8 x 8 font with its
# lines doubled). Colours (RGB 4:4:4), first that applies: the robot (its cell +-2) ROBOT, a scan
# dot SCAN, the SLAM path PATH, the odometry path ODOP, else grey g = 7 - (L >> 4) (unknown 7, free
# up to 15, a wall down to 0).
ROBOT, SCAN, PATH, ODOP = 0x48F, 0xF00, 0x0C0, 0xF80
TCOL = [0xEE2, 0xCCC, 0x0C0, 0xF80, 0xF00, 0x48F, 0xFFF, 0xFFF]   # text classes
STATIC = [  # (row, column, class, text)
    (1, 61, 0, "ROBOT MAPPER"),
    (3, 61, 1, "SCANS"), (4, 61, 1, "X MM"), (5, 61, 1, "Y MM"), (6, 61, 1, "HEADING"),
    (7, 61, 1, "SCORE"), (8, 61, 1, "MOVE"), (9, 61, 1, "CLOCKS"), (10, 61, 1, "DROPPED"),
    (12, 61, 1, "MODE"),
    (14, 61, 2, "SLAM PATH"), (15, 61, 3, "ODOMETRY"), (16, 61, 4, "LIDAR SCAN"), (17, 61, 5, "ROBOT"),
    (19, 61, 1, "CELL 5 CM"), (20, 61, 1, "MAP 25.6 M"), (22, 61, 1, "UDP 28960"),
]
# dynamic fields: (row, first column, characters, kind) kind: 'u' unsigned, 's' signed, 'm' mode
FIELDS = [(3, 72, 7, "u"), (4, 74, 5, "u"), (5, 74, 5, "u"), (6, 76, 3, "u"), (7, 72, 7, "u"),
          (8, 68, 3, "s"), (8, 72, 3, "s"), (8, 76, 3, "s"), (9, 72, 7, "u"), (10, 74, 5, "u"),
          (12, 66, 13, "m")]
DYN_ROW0, DYN_ROWS, DYN_COL0 = 3, 10, 60
MODES = ["ODOMETRY", "LOCALIZE", "ODOMETRY MAP", "SLAM"]       # index {map, match}
FONT = " 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ+-.:/#=?>"


def code(ch):
    return FONT.index(ch)


def text_grid():
    """the fixed text: grid[row][col] = (char, class)"""
    g = [[(" ", 0)] * 80 for _ in range(30)]
    for r, c0, cl, s in STATIC:
        for i, ch in enumerate(s):
            g[r][c0 + i] = (ch, cl)
    return g


def field_chars(v, n, kind):
    if kind == "m":
        return MODES[v].ljust(n)
    if kind == "u":
        v = min(v, 10 ** n - 1)
        s = str(v)
        return s.rjust(n)
    s = ("-" if v < 0 else "+") + str(abs(v))
    return s.rjust(n)


def dynamic_text(vals):
    """the dynamic text memory (DYN_ROWS x 20 cells, codes) for the field values"""
    d = [0] * (DYN_ROWS * 20)
    for (r, c0, n, kind), v in zip(FIELDS, vals):
        for i, ch in enumerate(field_chars(v, n, kind)):
            d[(r - DYN_ROW0) * 20 + c0 - DYN_COL0 + i] = code(ch)
    return d


def text_values(s, clocks=0, drop=0):
    """the field values the board shows after its last scan (or reset); clocks (the last scan's)
    and drop (scans dropped) are the board's own counts"""
    last = s.last or dict(score=0, dx=0, dy=0, k=0)
    x, y, th = s.pose
    return [s.scans, (x * 50) >> 8, (y * 50) >> 8, (th * 360) >> 16, last["score"],
            last["dx"], last["dy"], last["k"], clocks, drop, (s.cfg["map"] << 1) | s.cfg["match"]]


def view(s):
    rx, ry = s.pose[0] >> 8, s.pose[1] >> 8
    return min(32, max(0, rx - 240)), min(32, max(0, ry - 240))


def _font():
    import os
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "chesshw", "gfx"))
    import ch_art
    return ch_art


def screen(s, dyn):
    """the 640 x 480 picture (RGB 4:4:4 ints) of the mapper s with dynamic text dyn, as the VGA pins
    show it (the font: chesshw/gfx/ch_art.py, which chesshw/rtl/ch_art.svh is made from)"""
    A = _font()
    img = np.zeros((480, 640), dtype=np.int64)
    vx, vy = view(s)
    rows = vy + 479 - np.arange(480)
    cols = vx + np.arange(480)
    L = s.L[rows][:, cols]
    img[:, :480] = (7 - (L >> 4)) * 0x111
    sub = img[:, :480]
    for layer, colr in ((2, ODOP), (1, PATH), (0, SCAN)):
        sub[s.ov[layer][rows][:, cols] == 1] = colr
    rx, ry = s.pose[0] >> 8, s.pose[1] >> 8
    sub[(np.abs(rows - ry)[:, None] <= 2) & (np.abs(cols - rx)[None, :] <= 2)] = ROBOT
    grid = text_grid()
    for tr in range(30):
        for tc in range(60, 80):
            ch, cl = grid[tr][tc]
            if DYN_ROW0 <= tr < DYN_ROW0 + DYN_ROWS:
                dv = dyn[(tr - DYN_ROW0) * 20 + tc - DYN_COL0]
                if dv:
                    ch, cl = FONT[dv], 6
            if ch == " ":
                continue
            fr = A.font_rows(ch)
            for gy in range(8):
                for gx in range(8):
                    if fr[gy][gx] == "#":
                        img[16 * tr + 2 * gy:16 * tr + 2 * gy + 2, 8 * tc + gx] = TCOL[cl]
    return img


# ---- datagrams (slam/README.md "Protocol"; sl_udp.sv) ------------------------------------------------
import struct  # noqa: E402


def scan_bytes(rec):
    r = rec["ranges"]
    return (b"SLS\x00" + struct.pack(">IiiHHHH", rec["seq"] & 0xFFFFFFFF, rec["ox"], rec["oy"], rec["oth"] & 0xFFFF,
                                     len(r), rec["a0"] & 0xFFFF, rec["da"] & 0xFFFF) +
            struct.pack(">%dH" % len(r), *r))


def cfg_bytes(c):
    return b"SLC" + struct.pack(">BHBBBBBHHBIIHBB", c["k"], c["step"], c["lxy"], c["lth"], c["locc"], c["lfree"],
                                c["lmax"], c["rmin"], c["rmax"], (c["map"] << 1) | c["match"], c["sx"], c["sy"],
                                c["sth"], c["gap"], c["ldyn"])


def cfg_as_board(c):
    """the configuration as the board keeps it from cfg_bytes (k <= KMAX, 7-bit log-odds, start in the map)"""
    c = dict(c)
    c["k"] = min(c["k"], KMAX)
    for f in ("locc", "lfree", "lmax", "ldyn"):
        c[f] &= 0x7F
    c["sx"], c["sy"] = min(c["sx"], PMAX), min(c["sy"], PMAX)
    return c


def parse_reply(pl):
    assert pl[:3] == b"SLP" and len(pl) == 42, pl[:4]
    seq, x, y, th, drx, dry, drth, score, dx, dy, k, _, used, clocks = struct.unpack(">IIIHIIHIbbbBHI", pl[4:])
    return dict(seq=seq, pose=(x, y, th), dr=(drx, dry, drth), score=score, dx=dx, dy=dy, k=k, used=used,
                clocks=clocks, mode=pl[3])


def parse_stats(pl):
    assert pl[:3] == b"SLQ" and len(pl) == 68
    return dict(zip(STATS, struct.unpack(">16I", pl[4:])))


def parse_map(pl):
    assert pl[:3] == b"SLM" and len(pl) == 1029
    row = struct.unpack(">H", pl[3:5])[0]
    return row, np.frombuffer(pl[5:], dtype=np.int8).astype(np.int64).reshape(2, MAP)

"""The model (slam/model/sl_model.py) on its own: its pieces against floating point and against
their definitions, and the whole mapper against the simulated world.

    python3 -m pytest -q slam/dv/test_model.py          (make -C slam model)
"""
import math
import os
import subprocess
import sys

import numpy as np

import sldv as V
from sldv import M, Wd


def test_cos_table():
    """the cell-scaled cosine: the right value at every index, 18-bit signed"""
    for i in range(4096):
        assert abs(M.COS[i] - math.cos(2 * math.pi * i / 4096) * (1 << 22) / 50) <= 0.5
    assert max(abs(v) for v in M.COS) < (1 << 17)


def test_rot_vs_float():
    """rot: beam ends and odometry moves within a cell's 1/256 of floating point, over the full
    range of ranges, moves and angles"""
    rng = np.random.default_rng(1)
    worst = 0.0
    for _ in range(20000):
        bx, by = int(rng.integers(0, 131072)), int(rng.integers(0, 131072))
        u, v = int(rng.integers(-32768, 65536)), int(rng.integers(-32768, 32768))
        a = int(rng.integers(0, 65536))
        ox, oy = M.rot(bx, by, u, v, a)
        t = a * 2 * math.pi / 65536
        fx = bx + (u * math.cos(t) - v * math.sin(t)) * 256 / 50
        fy = by + (u * math.sin(t) + v * math.cos(t)) * 256 / 50
        # the table's angle step (1/4096 turn) is the error: |u, v| x 2 pi / 8192
        tol = math.hypot(u, v) * 256 / 50 * (2 * math.pi / 8192) + 2.5
        worst = max(worst, math.hypot(ox - fx, oy - fy) / tol)
    assert worst <= 1.0, worst


def test_line_definition():
    """line(): max(|dx|, |dy|) + 1 cells, king's moves, the right ends, within half a cell of the
    true line, the same cells backwards up to ties (every pair of cells in a 12 x 12 box)"""
    for x0 in range(12):
        for y0 in range(12):
            for x1 in range(12):
                for y1 in range(12):
                    c = M.line(x0, y0, x1, y1)
                    dx, dy = abs(x1 - x0), abs(y1 - y0)
                    D = max(dx, dy)
                    assert len(c) == D + 1 and c[0] == (x0, y0) and c[-1] == (x1, y1)
                    for (a, b), (p, q) in zip(c, c[1:]):
                        assert max(abs(p - a), abs(q - b)) == 1
                    for (x, y) in c:
                        i, j = abs(x - x0), abs(y - y0)
                        assert abs(2 * (i * dy - j * dx)) <= D


def test_predict_vs_float():
    """the odometry step: after 500 random moves the pose is where floating point says (start
    heading 0, so the map and odometry frames agree; the rounding of each step is < 0.1 mm)"""
    rng = np.random.default_rng(2)
    s = M.Slam(match=0, map=0)
    ox = oy = oth = 0
    s.scan(dict(seq=0, ox=0, oy=0, oth=0, a0=0, da=182, ranges=[0]))   # the first: the reference
    fx, fy = s.pose[0] / 256 * 50, s.pose[1] / 256 * 50                # mm; the heading = oth
    for i in range(1, 500):
        d = float(rng.uniform(0, 60))
        th_w = oth * 2 * math.pi / 65536
        ox_i, oy_i = int(round(ox + d * math.cos(th_w))), int(round(oy + d * math.sin(th_w)))
        fx += ox_i - ox
        fy += oy_i - oy
        ox, oy = ox_i, oy_i
        oth = (oth + int(round(float(rng.normal(0, 0.05)) * 65536 / (2 * math.pi)))) & 0xFFFF
        s.scan(dict(seq=i, ox=ox, oy=oy, oth=oth, a0=0, da=182, ranges=[0]))
    x, y = s.pose[0] / 256 * 50, s.pose[1] / 256 * 50
    assert math.hypot(x - fx, y - fy) < 50.0, (x - fx, y - fy)        # mm, after ~15 m of driving
    assert s.pose[2] == oth


def test_match_recovers_shift():
    """on a built map, a scan whose odometry is off by a few cells and a degree is put back where
    it was taken (the search finds the true shift)"""
    items, run = V.world_items(30)
    s = M.Slam()
    for it in items[:29]:
        s.scan(it[1])
    rec = dict(items[29][1])
    base = M.Slam()
    for it in items[:29]:
        base.scan(it[1])
    want = base.scan(dict(rec))["pose"]
    for ddx, ddy, dth in [(150, -100, 0), (-200, 0, 180), (0, 250, -240), (300, 300, 300)]:
        t = M.Slam()
        for it in items[:29]:
            t.scan(it[1])
        r = dict(rec, ox=rec["ox"] + ddx, oy=rec["oy"] + ddy, oth=(rec["oth"] + dth) & 0xFFFF)
        got = t.scan(r)["pose"]
        assert abs(got[0] - want[0]) <= 256 and abs(got[1] - want[1]) <= 256 and \
            abs(((got[2] - want[2] + 32768) & 0xFFFF) - 32768) <= 2 * M.CFG_DEF["step"], (got, want)


def test_corridor_stays_on_odometry():
    """an empty map scores every candidate 0: the penalty keeps the odometry's pose"""
    s = M.Slam()
    r = s.scan(dict(seq=0, ox=0, oy=0, oth=0, a0=0, da=182, ranges=[0] * 360))
    assert (r["dx"], r["dy"], r["k"]) == (0, 0, 0)


def test_tour_accuracy():
    """the first 400 scans of the tour: the board's pose stays within 12 cm and 1.5 degrees of the
    truth while the odometry alone drifts further (the full tour: make eval)"""
    items, run = V.world_items(400)
    s = M.Slam()
    e, h, o = [], [], []
    for it in items:
        r = s.scan(it[1])
        tx, ty, tth = run.truth[r["seq"]]
        x, y, th = M.pose_m(r["pose"])
        e.append(math.hypot(x - tx, y - ty))
        h.append(abs((th - tth + math.pi) % (2 * math.pi) - math.pi))
        dx, dy, _ = M.pose_m(r["dr"])
        o.append(math.hypot(dx - tx, dy - ty))
    assert max(e) < 0.12 and math.degrees(max(h)) < 1.5, (max(e), math.degrees(max(h)))
    assert max(o) > 3 * max(e)


def test_datagrams():
    """the byte layouts: a scan, a configuration, a reply"""
    rec = dict(seq=7, ox=-5, oy=123456, oth=65535, a0=100, da=182, ranges=list(range(360)))
    b = M.scan_bytes(rec)
    assert len(b) == 24 + 720 and b[:4] == b"SLS\x00"
    assert len(M.cfg_bytes(M.CFG_DEF)) == 28
    import struct
    pl = b"SLP\x03" + struct.pack(">IIIHIIHIbbbBHI", 1, 2, 3, 4, 5, 6, 7, 8, -1, 2, -3, 0, 9, 10)
    r = M.parse_reply(pl)
    assert r["pose"] == (2, 3, 4) and r["dx"] == -1 and r["k"] == -3 and r["clocks"] == 10


def test_screen_text():
    """the panel's fields: right-aligned, clipped, signs"""
    assert M.field_chars(12, 7, "u") == "     12"
    assert M.field_chars(123456789, 7, "u") == "9999999"
    assert M.field_chars(-3, 3, "s") == " -3" and M.field_chars(0, 3, "s") == " +0"
    assert M.field_chars(3, 13, "m") == "SLAM".ljust(13)


def test_gen_check():
    """rtl/sl_tables.svh is what gen.py makes from the model"""
    r = subprocess.run([sys.executable, os.path.join(V.ROOT, "model", "gen.py"), "--check"], capture_output=True)
    assert r.returncode == 0, r.stdout


def _warehouse_err(n, people, **cfg):
    items, run = V.warehouse_items(n, seed=2, people=people)
    s = M.Slam(**cfg)
    e = []
    for it in items:
        r = s.scan(it[1])
        tx, ty, _ = run.truth[r["seq"]]
        x, y, _ = M.pose_m(r["pose"])
        e.append(math.hypot(x - tx, y - ty))
    return max(e)


def test_warehouse_aisle():
    """the first 250 scans of the warehouse (down the middle aisle, five people walking): within
    15 cm of the truth; without joining wall hits (gap 0) the match sticks to the dotted walls and
    the board falls more than half a metre behind (make eval-wh: whole tours)"""
    good = _warehouse_err(250, 5)
    dotted = _warehouse_err(250, 5, gap=0)
    assert good < 0.15 and dotted > 0.5, (good, dotted)

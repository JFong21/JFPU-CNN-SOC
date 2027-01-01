"""sl_core (predict, match, map update, overlay, text, VGA) against the model, with sl_udp's side
driven as the network side would (slam/dv/tb/sl_core_tb.sv).

    python3 -m pytest -q slam/dv/test_core.py        (make -C slam test)
Checks: every scan's result (pose, odometry pose, score, shift, beams used), the whole map read back
through the map-read port, the three overlay layers, a whole VGA frame off the pins ==
sl_model.screen(); mapping with the odometry alone, localising on a fixed map, resets, odd scans
(few beams, no returns, beams off the map, the robot at the map's edge), other configurations.
"""
import os

import numpy as np

import sldv as V
from sldv import M

# the core alone: the testbench plays sl_udp's part, and sl_udp needs netstack's net_pkg
SRCS = [f for f in V.core_srcs() if not f.endswith("sl_udp.sv")] + [os.path.join(V.TB, "sl_core_tb.sv")]


def run(name, items):
    exe = V.build("sl_core_tb", SRCS)
    d = os.path.join(V.BUILD, name)
    os.makedirs(d, exist_ok=True)
    V.write_core_stim(os.path.join(d, "stim.txt"), items)
    V.run(exe, name, ["+in=stim.txt", "+out=out.txt"])
    return V.parse_core(os.path.join(d, "out.txt"))


def model(items):
    m = V.CoreModel()
    for it in items:
        m.apply(it)
    return m


def check(out, m, full=True):
    bad = []
    if len(out["P"]) != len(m.replies):
        bad.append("%d results, model %d" % (len(out["P"]), len(m.replies)))
    for p, r in zip(out["P"], m.replies):
        for k in ("seq", "pose", "dr", "score", "dx", "dy", "k", "used"):
            if p[k] != r[k]:
                bad.append("scan %d %s: %s, model %s" % (r["seq"], k, p[k], r[k]))
        if len(bad) > 10:
            break
    if full and out["M"] is not None:
        d = np.argwhere(out["M"] != m.s.L)
        if len(d):
            y, x = d[0]
            bad.append("map: %d cells differ, first (%d, %d): %d, model %d" % (len(d), x, y, out["M"][y, x], m.s.L[y, x]))
    if full and out["O"]:
        for l in range(3):
            want = [int(i) for i in np.flatnonzero(m.s.ov[l])]
            if out["O"][l] != want:
                bad.append("overlay %d: %d cells, model %d" % (l, len(out["O"][l]), len(want)))
    if full and len(out["V"]):
        clocks = out["P"][-1]["clocks"] if out["P"] else 0
        want = M.screen(m.s, M.dynamic_text(M.text_values(m.s, clocks=clocks)))
        d = np.argwhere(out["V"] != want)
        if len(d):
            y, x = d[0]
            bad.append("VGA: %d pixels differ, first (%d, %d): %03x, model %03x" % (len(d), x, y, out["V"][y, x], want[y, x]))
    assert not bad, "\n".join(bad)


def test_tour_start():
    """the first 60 scans of the tour: results, map, overlay, screen"""
    items, _ = V.world_items(60)
    items += [("M",), ("O",), ("V",)]
    out = run("tour_start", items)
    m = model(items)
    check(out, m)
    c = [p["clocks"] for p in out["P"][1:]]
    print("clocks a scan: mean %d max %d" % (np.mean(c), max(c)))


def test_tour_later():
    """scans 600..640 of the tour after a reset mid-way (a new start pose, the robot in a room)"""
    items, run_ = V.world_items(40, start=600)
    cfg = dict(M.CFG_DEF, sx=200 * 256 + 77, sy=300 * 256 + 5, sth=12345)
    items = [("C", cfg), ("R",)] + items + [("M",), ("O",), ("V",)]
    check(run("tour_later", items), model(items))


def test_modes():
    """odometry alone (match off), then localising on that map (map off), other search settings"""
    items, _ = V.world_items(40, start=100)
    c1 = dict(M.CFG_DEF, match=0)
    c2 = dict(M.CFG_DEF, map=0, k=15, step=40, lxy=0, lth=0)
    c3 = dict(M.CFG_DEF, k=0, locc=127, lfree=127, lmax=127, rmin=1000, rmax=3000)
    st = [("C", c1), ("R",)] + items[:15] + [("C", c2)] + items[15:30] + [("C", c3)] + items[30:] + [("M",), ("O",), ("V",)]
    check(run("modes", st), model(st))


def test_odd_scans():
    """few beams, all beams with nothing back, 720 beams, ranges past the map, the robot driven to
    the map's corner by the odometry (beams off the map, the guard band), odometry jumps that
    saturate"""
    rng = np.random.default_rng(5)
    its = []
    seq = 0
    ox = oy = 0
    oth = 0
    for kind in ["one", "none", "full", "far", "far", "jump", "jump", "corner", "corner", "corner", "mix", "mix"]:
        n = {"one": 1, "none": 50, "full": 720}.get(kind, int(rng.integers(100, 720)))
        if kind == "none":
            r = [0] * n
        elif kind == "far":
            r = [int(v) for v in rng.integers(20000, 65535, n)]
        else:
            r = [int(v) for v in rng.integers(0, 14000, n)]
        if kind == "jump":
            ox += int(rng.integers(-100000, 100000)); oy += int(rng.integers(-100000, 100000))
        elif kind == "corner":
            ox += 9000; oy -= 9000
        else:
            ox += int(rng.integers(-300, 300)); oy += int(rng.integers(-300, 300))
        oth = (oth + int(rng.integers(-3000, 3000))) & 0xFFFF
        its.append(("S", dict(seq=seq, ox=ox, oy=oy, oth=oth, a0=int(rng.integers(0, 65536)),
                              da=int(rng.integers(1, 400)), ranges=r)))
        seq += 1
    its += [("M",), ("O",), ("V",)]
    check(run("odd", its), model(its))


def test_config_mid_run():
    """configurations taken between scans without a reset: lmax lowered under cells that are already
    above it (they must come down to it on their next update, free or hit), then raised again"""
    items, _ = V.world_items(36, start=100)
    st = (items[:15] + [("C", dict(M.CFG_DEF, lmax=40))] + items[15:25] +
          [("C", dict(M.CFG_DEF, lmax=90, locc=60, lfree=20))] + items[25:] + [("M",), ("O",)])
    check(run("config_mid_run", st), model(st))


def test_warehouse_people():
    """the warehouse with five people walking (model/sl_warehouse.py): hits on cells the map has as
    free (ldyn), wall hits joined to the beam before (gap), the penalty scaled by the beams used;
    then the extremes of those settings (gap 0 and 255, ldyn 0 and 127, the largest penalties, the
    widest search) without a reset. The model's map must depend on gap and ldyn here, so both
    paths are exercised"""
    items, _ = V.warehouse_items(70, seed=3, people=5, start=120)
    cx = [dict(M.CFG_DEF, gap=0), dict(M.CFG_DEF, gap=255, ldyn=127),
          dict(M.CFG_DEF, ldyn=0, lxy=255, lth=255, k=15), dict(M.CFG_DEF, lxy=1, lth=0, gap=3)]
    st = items[:30]
    for j, c in enumerate(cx):
        st += [("C", c)] + items[30 + 10 * j:40 + 10 * j]
    st += [("M",), ("O",), ("V",)]
    m = model(st)
    for alt in (dict(gap=0), dict(ldyn=M.CFG_DEF["locc"])):
        a = model([("C", dict(M.CFG_DEF, **alt)), ("R",)] + items[:30])
        assert (a.s.L != model(items[:30]).s.L).any(), alt
    check(run("warehouse_people", st), m)

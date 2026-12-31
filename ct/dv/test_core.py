"""ct_core (ct_in, ct_filt, ct_bp, ct_text, ct_vga) against ct_model.Board, bit for bit.

    python3 -m pytest -q ct/dv/test_core.py            (make -C ct test)

The stimulus drives ct_core's ct_udp side as ct_udp would (tb/ct_core_tb.sv). After each run the
accumulator, the display memory, the sinogram memory, the done events and the counters must equal
the model's; some runs also grab a whole VGA frame off the pins and compare it with
ct_model.screen().
"""
import numpy as np

import ctdv as V
from ctdv import M, S


def check(r, m, vga=False):
    assert r["D"] is not None
    assert [(d[0], d[1]) for d in r["D"]] == m.done, (r["D"], m.done)
    assert r["S"] == [m.views, m.air, m.lost, m.pairs, m.scans], (r["S"], (m.views, m.air, m.lost, m.pairs, m.scans))
    assert np.array_equal(r["A"], m.acc), np.abs(r["A"] - m.acc).max()
    assert np.array_equal(r["P"], m.dsp), int((r["P"] != m.dsp).sum())
    assert np.array_equal(r["N"], m.sino), int((r["N"] != m.sino).sum())
    if vga:
        scr = M.screen(m.sino, m.dsp, m.text_state(), M.eff_cfg(m.cfg, m.sw))
        assert r["V"] is not None and np.array_equal(r["V"], scr), int((r["V"] != scr).sum())


def scan(ph, views, seed=1, scanno=1, air=True, arc=180.0, i0=S.I0, start=0.0):
    sc = S.Scanner(seed, i0=i0)
    th, c = sc.scan(ph, views, arc=arc, start=start)
    return S.datagrams(th, c, scan=scanno, air=sc.air() if air else None)


def test_core_head():
    """a head, air scan then 180 views over 180 degrees at full speed: the image, the display, the
    sinogram, the done event (its clocks), the counters and a VGA frame"""
    items = V.scan_items(scan(S.head(), 180, seed=2, scanno=11))
    r = V.run_core("core_head", items, vga=True)
    m = V.model_of(items)
    check(r, m, vga=True)
    cyc = r["D"][0][2]
    assert 90 * 4096 < cyc < 90 * 4096 + 40_000, cyc            # one pass a pair; the filter keeps up


def test_core_rules():
    """the pair rules at every pace: odd view counts (a lone last view), a first view arriving on a
    half pair (it closes it), a scan with no last view, air views in the middle of a scan, views
    lost (the view number jumps, and wraps), gaps between views"""
    rng = np.random.default_rng(5)
    items = []
    d = scan(S.chest(), 13, seed=3, scanno=1)                 # odd: the 13th view is alone
    items += V.scan_items(d[:6], pace="fast") + V.scan_items(d[6:], pace="slow", gap=50)
    d = scan(S.bars(), 9, seed=4, scanno=2, air=False)
    d = [dg for i, dg in enumerate(d) if i != 4]              # view 4 lost
    nolast = d[:-1]
    nolast[-1] = nolast[-1][:2] + bytes([nolast[-1][2] & ~M.F_LAST]) + nolast[-1][3:]
    items += V.scan_items(nolast[:3], pace="mid") + V.scan_items(nolast[3:], pace="fast", gap=3000)
    # a new scan while the last one has a half pair open (7 views, no last flag: view 6 alone)
    d = scan(S.head(), 7, seed=6, scanno=3)
    air = M.view_dgram(0, 3, 0, 0, np.full(M.ND, 60000) + rng.integers(-500, 500, M.ND), M.F_AIR)
    items += V.scan_items(d[:1] + d[1:4] + [air] + d[4:], pace="fast")
    # view numbers that wrap: 65534, 65535, 1 (0 lost)
    sc = S.Scanner(9)
    th, c = sc.scan(S.hip(), 3)
    for i, (vn, t) in enumerate(zip([65534, 65535, 1], th)):
        cs, sn = M.angle_cs(t)
        fl = (M.F_FIRST if i == 0 else 0) | (M.F_LAST if i == 2 else 0)
        items += V.scan_items([M.view_dgram(vn, 4, cs, sn, c[i], fl)])
    r = V.run_core("core_rules", items)
    m = V.model_of(items)
    check(r, m)
    assert m.lost == 1 + 1 and m.air == 3 and len(m.done) == 3


def test_core_cfg():
    """each ramp window, the sinogram's shift and row step, the window presets on the switches and
    the display pass that a new window starts (the image redrawn without a new scan)"""
    items = []
    for f in range(4):
        items.append(dict(kind="G", cfg=dict(filt=f, ssh=6 + f, vsh=f % 2, g=900 + 300 * f, o=-200 - 40 * f,
                                             w=100 * f, l=-5 * f)))
        items += V.scan_items(scan(S.head(), 24, seed=10 + f, scanno=20 + f, arc=360.0 if f == 2 else 180.0))
        items.append(dict(kind="W"))
    items.append(dict(kind="P", preset=3))                   # bone window, from the switches
    items.append(dict(kind="W"))
    r = V.run_core("core_cfg", items, vga=True)
    m = V.model_of(items)
    check(r, m, vga=True)
    items.append(dict(kind="P", preset=0))
    items.append(dict(kind="G", cfg=dict(filt=1, g=30000, o=-30000, w=9999, l=-9999)))   # clamps both ways
    r = V.run_core("core_cfg2", items)
    m = V.model_of(items)
    check(r, m)


def test_core_extremes():
    """the saturations: views with counts 0 and 65535 side by side (the filtered view saturates at
    18 bits), the same views over and over until the accumulator saturates at 27 bits; the display
    then clamps at both ends; photon counts of 0 (log of 1)"""
    rng = np.random.default_rng(7)
    x = np.where(np.arange(M.ND) % 2 == 0, 0, 65535)
    x2 = np.where((np.arange(M.ND) // 3) % 2 == 0, 1, 65535)
    dg = [M.view_dgram(0, 1, 0, 0, np.full(M.ND, 65535), M.F_AIR)]
    n = 800
    for i in range(n):
        cs, sn = M.angle_cs(0.0 if i % 3 else np.pi / 2)
        fl = (M.F_FIRST if i == 0 else 0) | (M.F_LAST if i == n - 1 else 0)
        dg.append(M.view_dgram(i, 5, cs, sn, x if i % 2 else x2, fl))
    dg.append(M.view_dgram(0, 6, *M.angle_cs(1.0), rng.integers(0, 65536, M.ND), M.F_FIRST | M.F_LAST))
    items = V.scan_items(dg[:-1]) + [dict(kind="W")]
    r = V.run_core("core_extremes", items)
    m = V.model_of(items)
    check(r, m)
    assert m.acc.max() == (1 << 26) - 1 and m.acc.min() == -(1 << 26)
    q = M.filt_pair(M.line_integrals(x, M.log2c(np.full(M.ND, 65535))), np.zeros(M.ND), 0)[0]
    assert q.max() == (1 << 17) - 1 or q.min() == -(1 << 17)
    items = V.scan_items(dg[-1:])
    r = V.run_core("core_random", items)
    check(r, V.model_of(items))


def test_core_scans_back_to_back():
    """three short scans with no wait between them (the next scan's views arrive while the last one
    is in the filter and the backprojector): every done event, the last image"""
    items = []
    for s in range(3):
        items += V.scan_items(scan([S.head(), S.chest(), S.bars()][s], 10 + 3 * s, seed=30 + s, scanno=40 + s,
                                   air=s == 0, start=17.0 * s))
    r = V.run_core("core_b2b", items)
    check(r, V.model_of(items))
    assert [d[0] for d in r["D"]] == [40, 41, 42]


def test_core_cfg_mid_scan():
    """a new configuration in the middle of a scan, as a 'C' datagram can come between two views
    (another host, or the host changing the filter while a demo runs): each pair is filtered with
    the window in force when it closed, as in the model, whether the core is keeping up (pairs
    waiting in the banks) or not"""
    items = []
    for pace, gap in (("fast", 0), ("slow", 9000)):
        d = scan(S.head(), 20, seed=31, scanno=40 + gap)
        items += V.scan_items(d[:9], pace=pace, gap=gap)       # (d[0] is the air view)
        items.append(dict(kind="C", cfg=dict(filt=3, ssh=5, vsh=1, g=1200, o=-300)))
        items += V.scan_items(d[9:15], pace=pace, gap=gap)
        items.append(dict(kind="C", cfg=dict(filt=1, ssh=7, vsh=0)))
        items += V.scan_items(d[15:], pace=pace, gap=gap)
        items.append(dict(kind="W"))
    r = V.run_core("core_cfg_mid", items)
    m = V.model_of(items)
    check(r, m)


def test_core_lost_first():
    """a scan whose first view was lost on the way (the stack had no room, say): its first view
    to arrive has a new scan number and no first flag, and it still starts the scan (the image isn't
    added to the last scan's); a scan whose last view was lost is closed by the next scan's first
    view and gives no done event"""
    a = scan(S.head(), 10, seed=41, scanno=50)
    b = scan(S.chest(), 11, seed=42, scanno=51, air=False)[1:]         # view 0 (first flag) lost
    c = scan(S.bars(), 9, seed=43, scanno=52, air=False)[:-1]          # view 8 (last flag) lost
    d = scan(S.hip(), 8, seed=44, scanno=53, air=False)[1:]            # first lost after a lost last
    items = V.scan_items(a + b, pace="fast") + V.scan_items(c + d, pace="mid")
    r = V.run_core("core_lost_first", items)
    m = V.model_of(items)
    check(r, m)
    assert m.done == [(50, 10), (51, 10), (53, 7)], m.done

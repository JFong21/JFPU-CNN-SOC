"""ab_core (magnitude, preamble detector, engine, tracker, screen) against ab_model, with the
samples fed from a file (adsb/dv/tb/ab_core_tb.sv).

    python3 -m pytest -q adsb/dv/test_core.py        (make -C adsb test)
Checks: every accepted message in order (tick, bits, correction, level), the counters, the whole
table read through the dump port, the character map, the trail bitmap and (some tests) a whole
VGA frame off the pins == ab_model.screen().
"""
import os

import numpy as np
import pytest

import abdv as V
from abdv import M, G, TB

SRCS = V.core_srcs() + [os.path.join(TB, "ab_core_tb.sv")]
PAD = 4000                     # quiet samples after the traffic: the engine finishes the last candidates


def pad(iq, seed=99):
    rng = np.random.default_rng(seed)
    n = np.clip(np.round(127.5 + G.NOISE * rng.standard_normal(2 * PAD)), 0, 255).astype(np.uint8)
    return np.concatenate([np.asarray(iq, np.uint8), n])


def run(name, iq, cfg=None, extra=()):
    exe = V.build("ab_core_tb", SRCS)
    d = os.path.join(V.BUILD, name)
    os.makedirs(d, exist_ok=True)
    np.asarray(iq, np.uint8).tofile(os.path.join(d, "in.bin"))
    V.run(exe, name, ["+in=in.bin", "+out=out.txt"] + V.cfg_args(cfg or {}) + list(extra))
    return V.parse_core(os.path.join(d, "out.txt"))


def model(iq, cfg=None, upd=None):
    """upd: (S, cfg) the map changes after S samples (the core has finished with them)"""
    rx = M.Receiver(cfg)
    m = M.magnitude(iq)
    if upd:
        rx.feed(m[:upd[0]])
        rx.cfg.update(upd[1])
        rx.trk.set_cfg(dict(rx.cfg), upd[0] >> M.TSH)
        rx.feed(m[upd[0]:], final=True)
    else:
        rx.run(m)
    return rx


def map_cfg(lat0, lon0, rng=200):
    kx, ky = M.map_scale(lat0, rng)
    return dict(lat0=M.deg2ang(lat0) & 0xFFFFFFFF, lon0=M.deg2ang(lon0) & 0xFFFFFFFF, kx=kx, ky=ky, range_nm=rng)


def check(out, rx, n_samples, vga=False):
    bad = []
    got, want = out["M"], rx.msgs
    wl = [dict(tick=r["tick"], bits=list(r["bits"]), corrected=r["corrected"], h=r["h"]) for r in want]
    if got != wl:
        k = next((i for i, (a, b) in enumerate(zip(got, wl)) if a != b), min(len(got), len(wl)))
        bad.append("messages: %d, model %d; first difference at %d: %s / %s" % (
            len(got), len(wl), k, got[k] if k < len(got) else None, wl[k] if k < len(wl) else None))
    e = rx.eng.n
    t = rx.trk.n
    now = n_samples >> M.TSH
    want_s = [e["cand"], e["skip"], e["tries"], e["acc0"], e["acc1"], e["acc2"], t["pos"], t["cprfail"],
              t["created"], t["full"], rx.rate, now, n_samples]
    if out["S"] != want_s:
        bad.append("counters %s, model %s" % (out["S"], want_s))
    for s, (live, rec) in enumerate(out["R"]):
        a = rx.trk.ac[s]
        mlive = int(bool(rx.trk.live(a, now)))
        if live != mlive:
            bad.append("slot %d live %d, model %d" % (s, live, mlive))
        if a["valid"]:
            mr = V.model_rec(a)
            diff = [k for k in mr if mr[k] != rec[k]]
            if diff:
                bad.append("slot %d: %s" % (s, ", ".join("%s %x/%x" % (k, rec[k], mr[k]) for k in diff)))
    g = M.cells(rx.trk, now, rx.rate, rx.cfg["range_nm"])
    wc = V.cells_array(g)
    st = V.static_array()
    gc = np.where((out["C"] & 63) != 0, out["C"], st) if out["C"].shape == st.shape else out["C"]
    if gc.shape != wc.shape or not np.array_equal(gc, wc):
        rr, cc = np.nonzero(gc != wc)
        bad.append("cells: %d differ, first (%d, %d) %02x / %02x" % (len(rr), rr[0], cc[0], gc[rr[0], cc[0]],
                                                                     wc[rr[0], cc[0]]))
    if not np.array_equal(out["T"], rx.trk.trail):
        bad.append("trail: %d dots, model %d" % (out["T"].sum(), rx.trk.trail.sum()))
    if vga:
        want = M.screen(g, rx.trk.trail)
        if out["V"] is None:
            bad.append("no VGA frame")
        elif not np.array_equal(out["V"], want):
            yy, xx = np.nonzero(out["V"] != want)
            bad.append("VGA: %d pixels differ, first (%d, %d) %03x / %03x" % (
                len(yy), yy[0], xx[0], out["V"][yy[0], xx[0]], want[yy[0], xx[0]]))
    return bad


def case(name, iq, cfg=None, vga=False, extra=(), rx=None):
    iq = pad(iq)
    rx = rx or model(iq, cfg)
    out = run(name, iq, cfg, list(extra) + (["+vga"] if vga else []))
    bad = check(out, rx, len(iq) // 2, vga)
    assert not bad, "\n".join(bad)
    return out, rx


def test_single_clean():
    """strong, well spaced messages: every one decoded; identity, position and velocity tracked"""
    air = G.single(20.0, n=120, seed=11)
    out, rx = case("single_clean", air.iq(), map_cfg(47.5, -122.0), vga=True)
    assert len(rx.msgs) >= 120 and rx.trk.n["pos"] > 0


def test_single_weak():
    """near the sensitivity limit: the one-bit and two-bit fixes, skipped candidates"""
    air = G.single(11.0, n=300, seed=12)
    out, rx = case("single_weak", air.iq())
    assert rx.eng.n["acc1"] > 0 and rx.eng.n["acc2"] > 0


def test_single_weak_slow():
    """the same with samples arriving on about one clock in three (the engine catches up with the
    detector and waits at the newest sample)"""
    air = G.single(12.0, n=150, seed=13)
    out, rx = case("single_weak_slow", air.iq(), extra=["+pace=3"])
    assert rx.eng.n["acc1"] + rx.eng.n["acc2"] > 0


def test_overlap():
    """pairs of messages 0..120 us apart, the second one stronger or weaker: candidate skipping
    inside an accepted message and the stronger preamble's override"""
    iq = np.concatenate([G.pairs(d, r, n=20, seed=20 + k).iq() for k, (d, r) in
                         enumerate([(30, 6), (60, -3), (90, 10), (110, 0)])])
    out, rx = case("overlap", iq, dict(skip_sh=1))
    assert rx.eng.n["skip"] > 0


def test_noise_fruit():
    """noise and Mode A/C fruit only: many candidates and tries, (almost) nothing accepted"""
    air = G.noise(0.25, seed=21, fruit_rate=20000)
    out, rx = case("noise_fruit", air.iq(), dict(chase_known=0, fix_weak=0))
    assert rx.eng.n["tries"] > 10000
    throughput("noise_fruit_20000", out)


def test_no_skip_no_chase():
    """the other configurations: never skip, no two-bit fix, ratio and hmin changed"""
    air = G.single(12.0, n=150, seed=14)
    out, rx = case("no_skip", air.iq(), dict(skip_sh=0xFF, chase=0, ratio=18, hmin=300))
    assert rx.eng.n["skip"] == 0 and rx.eng.n["acc2"] == 0


def throughput(name, out):
    """clocks a sample with samples always offered: real time at 2.4 Msps is 50 / 2.4 = 20.8"""
    c, n = out["K"]
    with open(os.path.join(V.BUILD, "throughput.txt"), "a") as f:
        f.write("%s: %.2f clocks/sample (%d samples)\n" % (name, c / n, n))
    return c / n


def test_airspace():
    """a second of busy airspace (60 aircraft, fruit, replies to interrogations): the table,
    positions on the map, the list and a VGA frame; faster than real time"""
    air, acs = G.airspace(1.0, n_ac=60, seed=22)
    out, rx = case("airspace", air.iq(), map_cfg(47.45, -122.31), vga=True)
    assert len(rx.trk.live_list(rx.total >> M.TSH)) > 40 and rx.trk.n["pos"] > 20
    assert throughput("airspace", out) < 20.8


def test_table_full():
    """more aircraft than the table holds: the 65th and later are counted, not kept"""
    air, acs = G.airspace(0.4, n_ac=90, seed=23, fruit_rate=0, interrog=0)
    out, rx = case("table_full", air.iq(), map_cfg(47.45, -122.31, 100))
    assert rx.trk.n["full"] > 0


def test_map_change():
    """the map moves half way (cfg_upd): the trail is cleared and every position placed again"""
    air = G.single(25.0, n=200, seed=15)
    iq = pad(air.iq())
    # in a gap between two messages, well after the last one ended
    t = sorted(x["tick"] for x in air.truth)
    s = int(t[len(t) // 2] / 5) - 100
    c1, c2 = map_cfg(47.5, -122.0, 200), map_cfg(47.0, -121.0, 100)
    rx = model(iq, c1, upd=(s, c2))
    out, rx = case("map_change", iq[:len(iq) - 2 * PAD], c1, rx=rx,
                   extra=["+upd=%d" % s, "+lat1=%d" % M.s32(c2["lat0"]), "+lon1=%d" % M.s32(c2["lon0"]),
                          "+kx1=%d" % c2["kx"], "+ky1=%d" % c2["ky"], "+range1=%d" % c2["range_nm"]])
    assert rx.trk.trail.sum() > 0


def test_recording():
    """a real recording, if there is a copy (dump1090's testfiles/modes1.bin, BSD-3-Clause,
    fetched by make eval to /tmp/ab_rec/, not committed; AB_REC=path), resampled 2 -> 2.4 Msps
    as evaluate.py does: the RTL == the model on real air too"""
    p = os.environ.get("AB_REC", "/tmp/ab_rec/modes1.bin")
    if not os.path.exists(p):
        pytest.skip("no copy of modes1.bin (make -C adsb eval fetches it)")
    from scipy.signal import resample_poly
    a = np.fromfile(p, np.uint8).astype(np.float64)
    y = resample_poly((a[0::2] - 127.5) + 1j * (a[1::2] - 127.5), 6, 5)
    iq = np.empty(2 * len(y), np.uint8)
    iq[0::2] = np.clip(np.round(127.5 + y.real), 0, 255)
    iq[1::2] = np.clip(np.round(127.5 + y.imag), 0, 255)
    out, rx = case("recording", iq)
    assert len(rx.msgs) > 300

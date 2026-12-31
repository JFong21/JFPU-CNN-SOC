"""rd_core (range FFT, corner turn, Doppler, log map, detector, target list, text, VGA) against the
model, with rd_udp's side driven as the stack would (radar/dv/tb/rd_core_tb.sv).

    python3 -m pytest -q radar/dv/test_core.py        (make -C radar test)
Checks: every frame's targets reply (frame number, count, every listed target), the counters, the
whole log map with its marks, and a whole VGA frame off the pins == rd_model.screen().
"""
import os

import numpy as np

import rddv as V
from rddv import M, S, TB

SRCS = V.core_srcs() + [os.path.join(TB, "rd_core_tb.sv")]


def run(name, items, extra=()):
    exe = V.build("rd_core_tb", SRCS)
    d = os.path.join(V.BUILD, name)
    os.makedirs(d, exist_ok=True)
    V.write_core_stim(os.path.join(d, "stim.txt"), items)
    V.run(exe, name, ["+in=stim.txt", "+out=out.txt"] + list(extra))
    return V.parse_core(os.path.join(d, "out.txt"))


def model(items):
    m = V.CoreModel()
    for it in items:
        m.apply(it)
    return m


def check(out, m, lmap=False, vga=False):
    bad = []
    if len(out["T"]) != len(m.replies):
        bad.append("%d replies, model %d" % (len(out["T"]), len(m.replies)))
    for i, (t, r) in enumerate(zip(out["T"], m.replies)):
        if t["frame"] != r["frame"] or t["total"] != r["total"] or t["dets"] != r["dets"]:
            bad.append("frame %d: %d/%d targets, frame %d/%d; first listed %s / %s" % (
                i, t["total"], r["total"], t["frame"], r["frame"], t["dets"][:3], r["dets"][:3]))
    want = [m.frames, m.targets, m.cut, m.lost]
    if out["S"] != want:
        bad.append("counters %s, model %s" % (out["S"], want))
    if lmap:
        if out["L"] is None:
            bad.append("no log map")
        elif not np.array_equal(out["L"], m.words):
            dd, rr = np.nonzero(out["L"] != m.words)
            bad.append("log map: %d words differ, first (d %d, r %d) %04x / %04x" % (
                len(dd), dd[0], rr[0], out["L"][dd[0], rr[0]], m.words[dd[0], rr[0]]))
    if vga:
        want = m.screen()
        if out["V"] is None:
            bad.append("no VGA frame")
        elif not np.array_equal(out["V"], want):
            yy, xx = np.nonzero(out["V"] != want)
            bad.append("VGA: %d pixels differ, first (%d, %d) %03x / %03x" % (len(yy), yy[0], xx[0],
                                                                              out["V"][yy[0], xx[0]], want[yy[0], xx[0]]))
    return bad


def test_street():
    """the street scene: a frame at full speed, then the log map and the screen"""
    x = S.street(np.random.default_rng(7))
    items = V.frame_items(x, 41)
    out = run("street", items, ["+lmap", "+vga"])
    m = model(items)
    print("cycles", [t["cycles"] for t in out["T"]], "targets", [t["total"] for t in out["T"]])
    bad = check(out, m, lmap=True, vga=True)
    assert not bad, "\n".join(bad)


def test_frames_and_settings():
    """five frames back to back at mixed paces with the settings changing between them: notch,
    greatest-of, nearest range, thresholds; chirps missing (counted lost, their rows keep the
    previous frame's samples); then the screen with another colour scale"""
    rng = np.random.default_rng(11)
    items = []
    tg = [(30.0, 8.0, 24.0), (31.0, 8.5, 22.0), (90.0, -3.0, 21.0), (5.0, 15.0, 25.0), (240.0, -31.5, 26.0),
          (128.0, 0.5, 23.0)]
    x0 = S.scene(rng, tg, leak=900.0, clutter=20, clutter_amp=5.0)
    items += V.frame_items(x0, 1, pace="mid")
    items.append(dict(kind="G", cfg=dict(notch=2, go=1, rmin=8)))
    x1 = S.scene(rng, tg[::-1], sigma=3.0, clutter=30, clutter_amp=8.0)
    items += V.frame_items(x1, 2, pace="fast")
    items.append(dict(kind="G", cfg=dict(thr_d=900, thr_r=1000, notch=0, go=0, rmin=0)))
    x2 = S.scene(rng, tg, sigma=1.5)
    items += V.frame_items(x2, 3, pace="slow", chirps=[c for c in range(128) if c not in (5, 6, 7, 64)])
    items.append(dict(kind="G", cfg=dict(thr_d=1500, thr_r=1300, notch=1, dfloor=1500, dshift=5)))
    x3 = S.scene(rng, tg, sigma=2.0, leak=2000.0)
    items += V.frame_items(x3, 65535, pace="fast", gap=3000)
    x4 = S.street(rng)
    items += V.frame_items(x4, 5, pace="fast", chirps=range(10, 128))
    out = run("frames", items, ["+lmap", "+vga"])
    m = model(items)
    print("targets", [t["total"] for t in out["T"]], "cycles", [t["cycles"] for t in out["T"]])
    bad = check(out, m, lmap=True, vga=True)
    assert not bad, "\n".join(bad)


def test_many_targets_and_clipping():
    """a low threshold on noise: hundreds of targets (only 128 listed, the rest counted as cut, the
    strongest 12 ranked); then an ADC driven into clipping (full-scale tones, saturating sums)"""
    rng = np.random.default_rng(12)
    items = [dict(kind="G", cfg=dict(thr_d=300, thr_r=300, rmin=0))]
    items += V.frame_items(S.scene(rng, [], sigma=2.0), 7)
    items.append(dict(kind="G", cfg=dict()))
    t = np.arange(512)
    big = np.zeros((128, 512))
    for c in range(128):
        big[c] = 2047 * np.cos(2 * np.pi * 40.3 * t / 512 + 0.07 * c) + 2047 * np.sign(np.sin(2 * np.pi * 3 * t / 512))
    xc = np.clip(np.rint(big + rng.normal(0, 2, big.shape)), -32768, 32767).astype(np.int64)
    items += V.frame_items(xc, 8)
    xs = rng.integers(-32768, 32768, (128, 512))        # anything an int16 can hold
    items += V.frame_items(xs, 9)
    out = run("many", items, ["+lmap"])
    m = model(items)
    print("targets", [t["total"] for t in out["T"]], "cut", m.cut)
    assert m.cut > 0
    bad = check(out, m, lmap=True)
    assert not bad, "\n".join(bad)

"""The camera input (stab/rtl/vs_cam.sv behind jpeg/rtl/jpeg_cam.sv), its OV7670 pins driven from
RGB565 frames: the line pairs it sends are exactly vs_model.cam_pixels' bytes, in the same
format as Ethernet's (so the core takes either)."""
import os

import numpy as np

import vsdv
from vsdv import M, clips

W, H = M.W, M.H


def frames565(n, seed=0):
    c = clips.clip("rough")
    out = [M.rgb565(c["rgb"][k]) for k in range(n - 1)]
    rng = np.random.default_rng(seed)
    out.append(rng.integers(0, 1 << 16, (H, W)))          # random words: every colour corner
    return out


def run_cam(name, frames, args=()):
    d = os.path.join(vsdv.BUILD, name)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "in.hex"), "w") as f:
        for fr in frames:
            f.write("\n".join("%04x" % v for v in np.asarray(fr).reshape(-1)) + "\n")
    vsdv.run(vsdv.cam_exe(), name, ["+in=in.hex", "+out=out.cam", "+frames=%d" % len(frames)] + list(args))
    log = open(os.path.join(d, "sim.log")).read()
    assert "END" in log and "ERROR" not in log, log[-2000:]
    return vsdv.parse_cam(os.path.join(d, "out.cam")), log


def expect_pairs(fr):
    Y, C = M.cam_pixels(fr)
    return [vsdv.pair_bytes(Y, C, p) for p in range(120)]


def test_cam_frames_exact():
    """three whole frames (the last random RGB565 words): every pair, in order, bit exact; pair
    0 of each says new frame, only the first new stream"""
    frs = frames565(3)
    got, log = run_cam("cam_frames", frs)
    assert len(got) == 3 * 120, len(got)
    for k, fr in enumerate(frs):
        exp = expect_pairs(fr)
        for p in range(120):
            pair, newf, news, data = got[k * 120 + p]
            assert pair == p and newf == (p == 0) and news == (k == 0 and p == 0)
            assert data == exp[p], (k, p, next(i for i in range(960) if data[i] != exp[p][i]))
    assert "busy 0" in log


def test_cam_cut_short_and_run():
    """a frame stops after 101 lines (VSYNC early: its pairs up to 49 go out, pair 50 never ends);
    a line with only 200 pixels (an odd row: its pair never completes and is not sent, vs_in
    keeps that pair's older rows); run low for a while: the next frame starts a new stream"""
    frs = frames565(5, seed=1)
    got, log = run_cam("cam_cut", frs, ["+cut=1", "+cut_lines=101", "+short=2", "+short_line=37",
                                         "+short_px=200", "+off_at=3"])
    pairs = [g[0] for g in got]
    f2 = [p for p in range(120) if p != 18]
    # frame 0 whole, frame 1 pairs 0..49, frame 2 without pair 18; frame 3 not taken (run was low
    # when it started), frame 4 whole and a new stream
    assert pairs[:120] == list(range(120))
    assert pairs[120:170] == list(range(50))
    assert pairs[170:289] == f2
    assert pairs[289:] == list(range(120))
    assert [i for i, g in enumerate(got) if g[2]] == [0, 289]
    checks = [(0, 0, list(range(120))), (1, 120, list(range(50))), (2, 170, f2), (4, 289, list(range(120)))]
    for k, base, ps in checks:
        exp = expect_pairs(frs[k])
        for i, p in enumerate(ps):
            assert got[base + i][3] == exp[p], (k, p)

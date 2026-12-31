"""The core RTL (sd_core: input ring, engine, median, buffer roles, frame buffers, display)
against the bit-exact model: every disparity frame it finishes and every pixel on the VGA pins,
for synthetic scenes with known depth (and Middlebury crops if stereo/data is fetched), every
setting, the four views, lost/late/out-of-order rows, frames given up, frames dropped."""
import os

import numpy as np
import pytest

import sddv as V

M = V.M
H, W = V.H, V.W


def run_core(name, frames, args=(), vga=False, **stim):
    d = os.path.join(V.BUILD, name)
    os.makedirs(d, exist_ok=True)
    V.write_stim(os.path.join(d, "in.bin"), frames, **stim)
    V.run(V.core_exe(), name, ["+in=in.bin", "+out=o"] + (["+vga"] if vga else []) + list(args))
    log = open(os.path.join(d, "sim.log")).read()
    assert "END" in log, log[-2000:]
    assert "%Error" not in log and "rror:" not in log, log[-3000:]
    dsp = V.parse_dsp(os.path.join(d, "o.dsp"))
    ev = V.parse_ev(os.path.join(d, "o.ev"))
    vg = V.parse_vga(os.path.join(d, "o.vga")) if vga else []
    t = log.split("END")[1].split("\n")[0].split()
    end = dict(zip(t[0::2], [int(v) for v in t[1::2]]))
    return dsp, ev, vg, end


def accuracy(d4, v, truth):
    """% of valid pixels within 1 px of the truth, density %"""
    ok = np.abs(d4 / 4.0 - truth) <= 1
    return 100 * ok[v].mean(), 100 * v.mean()


def test_scenes():
    """four kinds of scene: bit exact, and the depth is right where it should be"""
    sc = [V.scene(s, k) for s, k in ((1, "layers"), (2, "hard"), (3, "far"), (4, "flat"))]
    frames = [(L, R) for L, R, _ in sc]
    dsp, ev, vg, end = run_core("scenes", frames)
    assert [h["frame"] for h, *_ in dsp] == [0, 1, 2, 3]
    bad = V.check_dsp(dsp, frames)
    assert not bad, "\n".join(bad)
    for (hd, d4, v, _), (_, _, t), k in zip(dsp, sc, ("layers", "hard", "far", "flat")):
        acc, dens = accuracy(d4, v, t)
        print("%-6s within 1 px %.1f %% of %.1f %% valid, %d clocks" % (k, acc, dens, hd["cyc"]))
        if k != "hard":
            assert acc > 95 and dens > 80, (k, acc, dens)
    assert end["abort"] == 0 and end["lost"] == 0


def test_settings():
    """each preset, the left-right check off, the median off (changed between frames)"""
    L, R, _ = V.scene(7)
    frames = [(L, R)] * 2
    for i, (a, b) in enumerate(((1 << 3, 2 << 3), (3 << 3, 1 << 5), (1 << 6, (1 << 5) | (1 << 6)))):
        args = ["+set2=%x" % b, "+at2=%d" % 400_000]
        if a & (3 << 3):
            args.append("+preset=%d" % ((a >> 3) & 3))
        if a & (1 << 5):
            args.append("+lr_off")
        if a & (1 << 6):
            args.append("+med_off")
        dsp, ev, vg, end = run_core("settings%d" % i, frames, args=args, gap=300_000)
        assert len(dsp) == 2
        got = [(h["preset"], h["lr"], h["med"]) for h, *_ in dsp]
        want = [(((x >> 3) & 3), int(not x & (1 << 5)), int(not x & (1 << 6))) for x in (a, b)]
        assert got == want, (got, want)
        bad = V.check_dsp(dsp, frames)
        assert not bad, "\n".join(bad)


def test_vga():
    """every view and the colour scale on the VGA pins == sd_model.screen()"""
    L, R, _ = V.scene(9)
    frames = [(L, R)]
    dsp, ev, vg, end = run_core("vga", frames, vga=True, args=["+views=01234567"])
    assert len(vg) == 8
    ed, evd = V.model_frame(frames, 0)
    for hd, scr in vg:
        assert hd["frame"] == 0 and hd["grey"] == 0 and hd["on"] == 1
        exp = M.screen(ed, evd, L, hd["view"], bool(hd["scale"]))
        dif = np.argwhere((scr != exp).any(-1))
        assert not len(dif), "view %d scale %d: %d pixels differ, first %s hw %s model %s" % (
            hd["view"], hd["scale"], len(dif), dif[0], scr[tuple(dif[0])], exp[tuple(dif[0])])


def test_lost_rows():
    """rows lost, late (repeated, out of order): the engine reads what the ring holds, counted"""
    sc = [V.scene(s)[:2] for s in (11, 12, 13)]
    frames = sc
    drop = {(1, 5), (1, 6), (1, 100), (2, 0), (2, 17), (2, 238)}

    def order(k):
        r = list(range(H))
        if k == 1:
            r.insert(50, 30)            # a late repeat
            r[60], r[61] = r[61], r[60]   # swapped: 61 then 60 (60 dropped as late)
        return r
    sent = [(k, r) for k in range(3) for r in order(k) if (k, r) not in drop]
    dsp, ev, vg, end = run_core("lost", frames, order=order, drop=drop)
    eff = V.effective_frames(frames, sent)
    assert [h["frame"] for h, *_ in dsp] == [0, 1, 2]
    bad = V.check_dsp(dsp, [eff[0], eff[1], eff[2]])
    assert not bad, "\n".join(bad)
    assert end["late"] == 2, end
    assert end["lost"] == 6 + 1, end        # 6 dropped + row 60 (its datagram came late)


def test_give_up():
    """a frame whose last rows never come (the next frame starts), one that goes stale (the sender
    stops), and rows sent faster than the engine works (it gets too far behind): given up, no
    frame written for them; the frames around them are right"""
    sc = [V.scene(s)[:2] for s in (21, 22, 23)]
    # frame 1 stops at row 200; frame 2 whole
    drop = {(1, r) for r in range(200, H)}
    dsp, ev, vg, end = run_core("giveup_cut", sc, drop=drop)
    assert [h["frame"] for h, *_ in dsp] == [0, 2] and end["abort"] == 1
    assert ("A", [1]) in ev
    assert not V.check_dsp(dsp, sc)
    # the last frame stops at row 120: stale after TIMEOUT
    drop = {(1, r) for r in range(120, H)}
    dsp, ev, vg, end = run_core("giveup_stale", sc[:2], drop=drop)
    assert [h["frame"] for h, *_ in dsp] == [0] and end["abort"] == 1
    # a byte every clock: the engine (~790 clocks a row) falls behind the writer (640) and must
    # give up before the ring overwrites rows it needs
    dsp, ev, vg, end = run_core("giveup_fast", sc[:2], pace="fast")
    assert end["abort"] == 2 and not dsp, (end, [h for h, *_ in dsp])


def test_newest_wins():
    """frames back to back (a VGA frame is 840k clocks, a stereo frame here ~310k): the screen gets
    the newest finished one, the others are counted as dropped"""
    sc = [V.scene(s)[:2] for s in (31, 32, 33, 34, 35)]
    dsp, ev, vg, end = run_core("newest", sc, gap=1000, vga=True, args=["+views=0"])
    assert len(dsp) == 5 and not V.check_dsp(dsp, sc)
    assert end["proc"] == 5 and end["drop"] >= 1 and end["shown"] + end["drop"] == 5, end
    assert vg[0][0]["frame"] == 4


def mb_pairs():
    from PIL import Image
    d = os.path.join(V.ROOT, "data", "mb")
    out = []
    for s in ("teddy", "cones"):
        p = os.path.join(d, s)
        if not os.path.exists(os.path.join(p, "im2.png")):
            return []
        L = np.asarray(Image.open(os.path.join(p, "im2.png")).convert("L"))
        R = np.asarray(Image.open(os.path.join(p, "im6.png")).convert("L"))
        y0, x0 = (L.shape[0] - H) // 2, (L.shape[1] - W) // 2
        out.append((np.ascontiguousarray(L[y0:y0 + H, x0:x0 + W]), np.ascontiguousarray(R[y0:y0 + H, x0:x0 + W])))
    return out


@pytest.mark.skipif(not mb_pairs(), reason="stereo/data not fetched (stereo/data/fetch.sh mb)")
def test_middlebury():
    """real pictures: Middlebury teddy and cones, 320 x 240 centre crops, at the Ethernet's pace"""
    frames = mb_pairs()
    dsp, ev, vg, end = run_core("mb", frames, pace="slow")
    assert len(dsp) == 2
    bad = V.check_dsp(dsp, frames)
    assert not bad, "\n".join(bad)

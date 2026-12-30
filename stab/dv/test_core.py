"""The stabilizer core (stab/rtl/vs_core.sv) against the bit-exact model (stab/model/vs_model.py),
driven from stimulus files (tb/vs_core_tb.sv).

    python3 -m pytest -q stab/dv/test_core.py            (make -C stab test)

Checks, for every frame the core processes: its corners, matches, the RANSAC + least-squares
motion, the smoothed correction (all exactly the model's, for what the frame buffer held), and
for captured VGA frames every pin of every pixel (the model's warp and display). Then:
  * two whole test clips (outliers from moving objects; a rough shake with rotation and zoom):
    the hardware's corrections cut the shake as much as the model's do (measured on the
    hardware's own numbers)
  * every layout, smoothing strength, bypass and crop setting, and a layout change mid-run
  * frames faster than the core processes them (whole frames dropped), pairs out of order,
    missing pairs (stale rows), gaps between bytes, a new stream in the middle
  * frames with no texture (no corners, no motion), pure noise, a jump beyond the search
    range, two halves moving differently (half the matches are outliers)
"""
import os
import random

import numpy as np
import pytest

import vsdv
from vsdv import M

sys_clips = vsdv.clips


def run_core(name, frames, args=(), **stim):
    exe = vsdv.core_exe()
    d = os.path.join(vsdv.BUILD, name)
    os.makedirs(d, exist_ok=True)
    vsdv.write_stim(os.path.join(d, "in.bin"), frames, **stim)
    vsdv.run(exe, name, ["+in=in.bin", "+out=out"] + list(args))
    log = open(os.path.join(d, "sim.log")).read()
    assert "END" in log, log[-2000:]
    return d, log


def check(d, frames, pairs_of=None, ash=4, vga=False):
    path = os.path.join(d, "out.me")
    me = vsdv.parse_me(path)
    snap = vsdv.buffer_frames(dict(enumerate(frames)), vsdv.parse_writes(path),
                              pairs_of or (lambda f: set(range(120))))
    mo = vsdv.model_run(snap, me, ash=ash)
    for h, m in zip(me, mo):
        bad = vsdv.compare_me(h, m)
        assert not bad, (h["n"], h["frame"], bad)
    v = None
    if vga:
        v = vsdv.parse_vga(os.path.join(d, "out.vga"))
        assert v, "no VGA frames captured"
        bad = vsdv.compare_vga(snap, me, mo, v)
        assert not bad, bad
    return me, mo, v


def end_counts(log):
    t = log[log.index("END"):].splitlines()[0].split()
    return {t[i]: int(t[i + 1]) for i in range(1, len(t) - 1, 2)}


# ---- whole clips ------------------------------------------------------------------------------------
@pytest.mark.parametrize("clip", ["movers", "rough"])
def test_whole_clip(clip):
    """every frame of a test clip (gap: the core keeps up, no frame dropped): results exact, and
    the hardware's own corrections cut the shake as the model's do"""
    import evaluate as E
    c = sys_clips.clip(clip)
    frames = list(zip(c["Y"], c["C"]))
    d, log = run_core("clip_" + clip, frames, gap=300_000)
    me, mo, _ = check(d, frames)
    cnt = end_counts(log)
    assert cnt["dropped"] == 0 and len(me) == len(frames) == cnt["proc"]
    assert [r["frame"] for r in me] == list(range(len(frames)))
    # the shake left, measured with the hardware's corrections
    maps = [E.fixed_map(M.warp_coeffs(r["corr"], True)) for r in me]
    raw = E.jitter(E.view_path(c["cam"], [(np.eye(2), np.zeros(2))] * len(frames)))
    hw = E.jitter(E.view_path(c["cam"], maps))
    print("%s: shake %.2f px %.3f deg -> %.2f px %.3f deg" % (clip, raw[0], raw[1], hw[0], hw[1]))
    assert hw[0] < raw[0] / 3 and hw[1] < raw[1] / 2
    # the time a frame takes (the clock is 50 MHz): well inside a 30 fps frame
    assert max(r["cycles"] for r in me) < 400_000


# ---- settings and the display -----------------------------------------------------------------------
@pytest.mark.parametrize("cfg", [
    dict(layout=0, ash=0, extra=[]),
    dict(layout=1, ash=2, extra=["+nozoom"]),
    dict(layout=2, ash=3, extra=["+bypass"]),
    dict(layout=3, ash=1, extra=[]),
])
def test_layouts_and_settings(cfg):
    """each layout, smoothing strength, bypass and crop: results and every VGA pin as the model"""
    c = sys_clips.clip("rough")
    frames = list(zip(c["Y"], c["C"]))[10:16]
    name = "set_l%d_a%d%s" % (cfg["layout"], cfg["ash"], "".join(cfg["extra"]).replace("+", "_"))
    d, _ = run_core(name, frames, ["+vga", "+layout=%d" % cfg["layout"], "+ash=%d" % cfg["ash"]] + cfg["extra"],
                    gap=900_000)
    me, mo, v = check(d, frames, ash=M.ALPHA_SHIFTS[cfg["ash"]], vga=True)
    assert len(me) == 6 and len(v) >= 6
    assert all(h["layout"] == cfg["layout"] for h, _ in v)


def test_layout_change_midway():
    """the layout switches between VGA frames: each frame is drawn whole in one layout"""
    c = sys_clips.clip("pan")
    frames = list(zip(c["Y"], c["C"]))[:4]
    d, _ = run_core("set_switch", frames, ["+vga", "+layout=0", "+layout2=2", "+layout2_at=2500000"], gap=900_000)
    me, mo, v = check(d, frames, vga=True)
    lays = [h["layout"] for h, _ in v]
    assert 0 in lays and 2 in lays and lays == sorted(lays)


# ---- the input: drops, order, lost pairs, gaps, new streams -------------------------------------------
def test_input_drops_order_lost():
    """frames back to back (some dropped whole: no free buffer), pairs in a shuffled order, byte
    gaps, pairs missing (their rows keep the buffer's older frame), a new stream at frame 7"""
    c = sys_clips.clip("movers")
    frames = list(zip(c["Y"], c["C"]))[:12]
    rnd = random.Random(5)
    orders = {}

    def order(k):
        o = list(range(119))
        if k >= 4:
            rnd.shuffle(o)
        o.append(119)        # pair 119 closes the frame: pairs after it would be lost
        orders[k] = o
        return o
    drop = {(6, 3), (6, 4), (9, 119), (10, 60)}
    d, log = run_core("input_mix", frames, gap=0, order=order, drop=drop, gaps=True, news_at=(0, 7))
    me, mo, _ = check(d, frames, pairs_of=lambda f: {p for p in range(120) if (f, p) not in drop})
    cnt = end_counts(log)
    assert cnt["dropped"] > 0 and cnt["frames"] + cnt["dropped"] == 12
    # a processed frame says "new stream" only if it started one
    assert all(r["frame"] in (0, 7) for r in me if r["news"]) and me[0]["news"] == 1


def test_input_closing():
    """a frame whose last pair never comes closes when the next frame starts; pairs lost
    counted; a frame of only a few pairs still processed"""
    c = sys_clips.clip("still")
    frames = list(zip(c["Y"], c["C"]))[:7]
    drop = {(3, 119)} | {(5, p) for p in range(120) if p % 10}
    d, log = run_core("input_close", frames, gap=400_000, drop=drop)
    me, mo, _ = check(d, frames, pairs_of=lambda f: {p for p in range(120) if (f, p) not in drop})
    cnt = end_counts(log)
    assert cnt["lost"] == 1 + 108
    # input at ~97 frames/s is faster than the 60 Hz screen frees buffers: some frames dropped,
    # every frame taken in is processed, the cut-short frames (3 and 5) included
    assert cnt["frames"] + cnt["dropped"] == 7 and cnt["proc"] == cnt["frames"]
    assert {3, 5} <= {r["frame"] for r in me}


# ---- hard pictures -----------------------------------------------------------------------------------------
def _ycc(rgb):
    return sys_clips.rgb_to_ycc420(rgb)


def test_hard_frames():
    """flat frames (no corners: no motion found), noise, a jump past the search range, a
    repeated frame, two halves moving apart (half the matches outliers)"""
    rng = np.random.default_rng(3)
    big = (rng.random((400, 520, 3)) * 255).astype(np.float32)
    import cv2
    big = cv2.GaussianBlur(big, (0, 0), 2.0)
    big = np.clip((big - big.mean()) * 4 + 128, 0, 255)
    frames = []
    def crop(x, y):
        return _ycc(big[y:y + 240, x:x + 320].astype(np.uint8))
    frames.append(_ycc(np.full((240, 320, 3), 90, np.uint8)))            # flat
    frames.append(_ycc(np.full((240, 320, 3), 90, np.uint8)))            # flat again
    frames.append(crop(60, 60))
    frames.append(crop(63, 58))                                          # a small move
    frames.append(crop(63, 58))                                          # repeated
    frames.append(crop(120, 60))                                         # 57 px: past the search range
    frames.append(_ycc((rng.random((240, 320, 3)) * 255).astype(np.uint8)))   # noise
    a = crop(80, 80)
    left = big[80:320, 76:236]                                           # left half moves 4 px
    right = big[90:330, 240:400]                                         # right half moves the other way
    halves = np.concatenate([left, right], 1).astype(np.uint8)
    frames.append(a)
    frames.append(_ycc(halves))
    d, _ = run_core("hard", frames, gap=400_000)
    me, mo, _ = check(d, frames)
    assert me[0]["feat"] == 0 and me[1]["ok"] == 0 and me[1]["match"] == 0
    assert me[3]["ok"] == 1 and abs(me[3]["motion"][0] + 48) <= 2 and abs(me[3]["motion"][1] - 32) <= 2
    assert me[4]["ok"] == 1 and me[4]["motion"][:2] == [0, 0]
    assert me[8]["inl"] < me[8]["match"]

"""The core RTL (sr_core: input writer, buffer roles, frame buffers, the network engine, the
display) against the bit-exact model: every residual the engine writes and every pixel on the VGA
pins, for whole clips, every layout and setting, faulty input, and hard pictures."""
import os

import numpy as np

import srdv as V

M = V.M
PARAMS = M.load_params()


def run_core(name, frames, args=(), vga=True, **stim):
    d = os.path.join(V.BUILD, name)
    os.makedirs(d, exist_ok=True)
    V.write_stim(os.path.join(d, "in.bin"), frames, **stim)
    exe = V.core_exe()
    V.run(exe, name, ["+in=in.bin", "+out=o"] + (["+vga"] if vga else []) + list(args))
    log = open(os.path.join(d, "sim.log")).read()
    assert "END" in log, log[-2000:]
    res = V.parse_res(os.path.join(d, "o.res"))
    writes = V.parse_writes(os.path.join(d, "o.wr"))
    vg = V.parse_vga(os.path.join(d, "o.vga")) if vga else []
    return d, log, res, writes, vg


def whole(frames):
    return lambda f: set(range(M.NPAIR))


def check_all(frames, res, writes, vg, pairs_of=None):
    snap = V.buffer_frames(frames, writes, pairs_of or whole(frames))
    bad = V.check_res(res, snap, PARAMS)
    res_of = {fr: r for fr, b, c, r, j in res}
    bad += V.check_vga(vg, snap, res_of)
    assert not bad, "\n".join(bad[:10])


def test_clip():
    """three photos, then each layout in turn on the last one"""
    frames = [V.picture(s) for s in (3, 11, 40)]
    d, log, res, writes, vg = run_core("clip", frames, args=["+layout=0", "+layout2=3", "+at2=2900000"],
                                       gap=900_000)
    assert len(res) == 3 and len(vg) >= 3
    check_all(frames, res, writes, vg)
    cyc = [c for _, _, c, _, _ in res]
    print("clocks a frame:", cyc)


SETTINGS = [  # layout, nearest, resview, div
    (1, 0, 0, 160), (1, 1, 0, 160), (2, 0, 0, 160), (2, 1, 1, 37), (2, 0, 0, 0), (2, 0, 0, 320),
    (2, 0, 1, 319), (3, 1, 0, 160), (3, 0, 1, 160), (0, 0, 1, 160), (2, 0, 0, 511),
]


def test_settings():
    """every layout and setting, two settings a run (the second from a clock in the middle)"""
    frames = [V.picture(5)]
    for i in range(0, len(SETTINGS), 2):
        a = SETTINGS[i]
        b = SETTINGS[i + 1] if i + 1 < len(SETTINGS) else a
        args = ["+layout=%d" % a[0], "+div=%d" % a[3], "+tail=4", "+at2=1500000",
                "+layout2=%d" % b[0], "+near2=%d" % b[1], "+rv2=%d" % b[2], "+div2=%d" % b[3]]
        if a[1]:
            args.append("+nearest")
        if a[2]:
            args.append("+resview")
        d, log, res, writes, vg = run_core("settings%d" % i, frames, args=args)
        seen = {(h["layout"], h["nearest"], h["resview"], h["div"]) for h, _ in vg}
        want = {(a[0], a[1], a[2], min(a[3], 320)), (b[0], b[1], b[2], min(b[3], 320))}
        assert want <= seen, (want, seen)
        check_all(frames, res, writes, vg)


def test_hard_pictures():
    """black, white, a 1-pixel checkerboard, noise, sharp blocks: clamps and big residuals"""
    kinds = ["black", "white", "checker", "noise", "edges", "smooth"]
    frames = [V.picture(i, k) for i, k in enumerate(kinds)]
    d, log, res, writes, vg = run_core("hard", frames, args=["+layout=0", "+at2=4000000", "+layout2=2"],
                                       gap=900_000)
    assert len(res) == len(kinds)
    check_all(frames, res, writes, vg)
    big = max(int(np.abs(r).max()) for _, _, _, r, _ in res)
    print("largest residual", big)


def test_input_faults():
    """missing pairs (their rows keep the buffer's old picture), pairs out of order (a frame
    closes at its pair 59: pairs after it are dropped), frames cut short by the next one, idle
    clocks inside pairs"""
    frames = [V.picture(s) for s in (1, 2, 3, 4, 5, 6, 7)]
    drop = {(3, 0), (3, 17), (3, 59), (4, 30), (5, 58), (5, 59)}
    rng = np.random.default_rng(3)
    perm = [int(v) for v in rng.permutation(M.NPAIR)]

    def order(k):
        return perm if k == 4 else range(M.NPAIR)

    # frames 0..2 back to back: each buffer first gets a whole frame (an unwritten buffer's rows
    # are unknown); then far enough apart that none is dropped
    d, log, res, writes, vg = run_core("faults", frames, args=["+layout=3"], gap=lambda k: 0 if k < 3 else 1_700_000,
                                       drop=drop,
                                       order=order, gaps=True)
    upto59 = set(perm[:perm.index(M.NPAIR - 1) + 1])

    def pairs(f):
        got = {p for p in range(M.NPAIR) if (f, p) not in drop}
        return got & upto59 if f == 4 else got
    assert [f for f, _ in writes] == list(range(len(frames)))
    assert [f for f, _, _, _, _ in res] == [0] + list(range(2, len(frames))), [f for f, _, _, _, _ in res]
    check_all(frames, res, writes, vg, pairs_of=pairs)
    lost = 3 + (M.NPAIR - 1 - (len(pairs(4)) - 1)) + 2
    assert "lost %d " % lost in log, (lost, log[-300:])


def test_slow_input():
    """frames at the Ethernet's pace (a byte every 4 clocks), back to back"""
    frames = [V.picture(s) for s in (7, 8, 9)]
    d, log, res, writes, vg = run_core("slow", frames, args=["+layout=0"], gap=0, slow=True)
    check_all(frames, res, writes, vg)


def test_overrun():
    """frames faster than the network: the newest waiting frame wins, older ones are dropped
    unprocessed, nothing is shown out of order"""
    frames = [V.picture(s) for s in range(10, 18)]
    d, log, res, writes, vg = run_core("overrun", frames, args=["+layout=2", "+div=100"], gap=60_000)
    check_all(frames, res, writes, vg)
    done = [fr for fr, _, _, _, _ in res]
    assert done == sorted(done) and len(done) < len(frames) and done[-1] == len(frames) - 1, done
    shown = [h["frame"] for h, _ in vg]
    assert shown == sorted(shown), shown

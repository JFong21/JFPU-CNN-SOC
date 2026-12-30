"""The decoder core in RTL (mpeg/rtl/mp_core.sv, testbench tb/mp_core_tb.sv) against ffmpeg's
frames and the model.

    python3 -m pytest -q mpeg/dv/test_core.py             (make -C mpeg test)

Pictures are compared whole: every pixel of every picture the RTL completes (the testbench keeps
a shadow of the frame-buffer writes and dumps a buffer when its picture is done), plane by
plane, against the model's picture of the same number, and the pictures in display order
against ffmpeg's decoded frames directly (no IDCT drift is accepted: the RTL computes ffmpeg's
integer IDCT exactly). The display order, the counters (pictures, errors, skipped, concealed)
and, for the VGA test, every pixel on the VGA pins are checked too. The testbench also stops
with an error if the decoder writes into the buffer on the screen, into a complete picture
waiting to be shown, or into a reference picture.
"""
import os
import random

import numpy as np
import pytest

import mpdv
from mpdv import M

import mp_gen
import mp_disp_model as D
from test_model import damage

VSYNC = 800 * 525 * 2            # clocks a display frame (60 Hz at 50 MHz)


def run_and_check(name, items, eos=True, **kw):
    dec = M.decode(items, eos=eos)
    r = mpdv.run_core(name, items, eos=eos, **kw)
    bad = mpdv.compare_core_model(r, dec)
    assert not bad, bad
    return r, dec


def against_ffmpeg(r, dec, path):
    """the RTL's pictures in display order == ffmpeg's frames"""
    ff = mpdv.frames_of(mpdv.ffmpeg_decode(path), dec.w, dec.h)
    assert len(ff) == len(dec.shown)
    sizes = ((dec.w, dec.h), ((dec.w + 1) // 2, (dec.h + 1) // 2), ((dec.w + 1) // 2, (dec.h + 1) // 2))
    for k, n in enumerate(dec.shown):
        got = [p[:h, :w] for p, (w, h) in zip(r.pics[n], sizes)]
        assert all(np.array_equal(a, c) for a, c in zip(got, ff[k])), "frame %d (picture %d)" % (k, n)


@pytest.mark.parametrize("name", [s[0] for s in mpdv.STREAM_SET] + ["mpeg2enc"])
def test_streams(name):
    path = mpdv.mpeg2enc_stream() if name == "mpeg2enc" else mpdv.stream_set(name)
    if path is None:
        pytest.skip("mjpegtools not installed")
    r, dec = run_and_check("s_" + name, [open(path, "rb").read()])
    against_ffmpeg(r, dec, path)
    assert dec.errors == 0
    if name == "testsrc":
        # speed: clocks a 320x240 picture (testsrc2 at q 3, I/P/B); the display needs 30 a second
        clk = [c for _, _, c in r.done]
        per = (clk[-1] - clk[0]) / (len(clk) - 1)
        print("clocks a picture: %.0f (%.2f ms at 50 MHz)" % (per, per / 50e3))
        assert per < 50e6 / 60


@pytest.mark.parametrize("seed", range(24))
def test_random_syntax(seed):
    data = mp_gen.make(seed, tame=bool(seed & 1))
    path = os.path.join(mpdv.STREAMS, "gen_core_%d.m1v" % seed)
    os.makedirs(mpdv.STREAMS, exist_ok=True)
    open(path, "wb").write(data)
    r, dec = run_and_check("gen_%d" % seed, [data])
    against_ffmpeg(r, dec, path)


@pytest.mark.parametrize("seed", range(60))
def test_damaged(seed):
    """bit flips, junk, cuts, holes: never hangs, and every picture, counter and the display
    order are the model's (which conceals and resynchronizes by the rules in mp_model.py)"""
    rng = random.Random(seed)
    data = mp_gen.make(seed) if seed % 2 else open(mpdv.stream_set(("scroll", "odd_size")[seed % 4 // 2]), "rb").read()
    kind, items = damage(data, rng)
    n = sum(len(x) for x in items if x is not None)
    run_and_check("dmg_%d" % seed, items, extra=["+max=%d" % (20_000_000 + 400 * n)])


@pytest.mark.parametrize("stall,tick", [(70, 1000), (0, 300_000), (90, 50_000)])
def test_stalls_and_slow_display(stall, tick):
    """bytes arriving with gaps, and a display slower than the decoder: the decoder waits for a
    free buffer and the result is the same"""
    data = open(mpdv.stream_set("odd_size"), "rb").read()
    r, dec = run_and_check("stall_%d_%d" % (stall, tick), [data], stall=stall, tick=tick)
    assert r.show == r.push[:len(r.show)]
    if tick >= 50_000:
        # the decoder really waited: pictures finish no faster than they are shown
        assert r.done[-1][2] > tick * (len(dec.done) - 4)


def test_display_rate_and_vga():
    """the real 60 Hz VGA timing: 25, 24 and 30 picture/s streams (a picture stays 2 or 3
    vsyncs, 60/rate on average); and every pixel on the VGA pins of every display frame is the
    display model's for the picture on the screen (odd sizes, centred)"""
    for name, size, rate in (("vga25", "200x100", 25), ("vga24", "176x120", 24), ("vga30", "320x240", 30)):
        path = mpdv.encode(name, "testsrc2=size=%s:rate=%d" % (size, rate), ["-bf", "1", "-g", "4", "-q:v", "4"],
                           frames=6)
        data = open(path, "rb").read()
        vga = os.path.join(mpdv.BUILD, name, "vga.txt")
        r, dec = run_and_check(name, [data], tick=0, extra=["+drain", "+vga=vga.txt", "+max=30000000"])
        times = [int(l.split()[2]) for l in open(os.path.join(mpdv.BUILD, name, "out.log")) if l[0] == "S"]
        gaps = tuple(round((b - a) / VSYNC) for a, b in zip(times, times[1:]))
        assert all(abs((b - a) - VSYNC * g) < 10 for a, b, g in zip(times, times[1:], gaps))
        assert len(gaps) == 5 and set(gaps) <= {60 // rate, -(-60 // rate)}, (name, gaps)
        assert abs(sum(gaps) - 5 * 60 / rate) < 1, (name, gaps)
        # the pins
        mp = {p.id: p for p in dec.done}
        cands = [D.screen(None, 0, 0)] + [D.screen(mp[n].planes(), dec.w, dec.h) for n in r.show]
        j, seen = 0, set()
        frames = [l for l in open(vga).read().split("\n") if len(l) == 3 * 640 * 480]
        assert len(frames) >= len(r.show) + 1
        for k, l in enumerate(frames):
            a = (np.frombuffer(l.encode(), np.uint8) - ord("0")).astype(np.int64)
            a = np.where(a > 9, a - 39, a).reshape(480, 640, 3)          # hex digits
            # a display frame shows the picture on the screen or (after a tick) the next one
            m = [i for i in (j, j + 1) if i < len(cands) and np.array_equal(a, cands[i])]
            assert m, "display frame %d of %s isn't the picture on the screen" % (k, name)
            j = m[-1]
            seen.add(j)
        assert seen == set(range(len(cands)))


def test_two_streams_sizes():
    """a 320x240 stream, its end, then a 176x120 one: the new size is taken, the old references
    forgotten, every picture right"""
    a = open(mpdv.stream_set("testsrc"), "rb").read()
    b = open(mpdv.stream_set("scroll"), "rb").read()
    r, dec = run_and_check("two", [a] + list(M.EOS) + [b])
    assert len(dec.done) == 50 and dec.errors == 0


def test_not_playable():
    """an MPEG-2 stream and a 352x288 MPEG-1 one: nothing decoded, nothing hangs, and a good
    stream after them plays"""
    m2 = mpdv.encode("mpeg2", "testsrc2", [], frames=4, size="176x120")
    m2 = m2[:-4] + "_2.m2v"
    if not os.path.exists(m2):
        mpdv.ffmpeg("-f", "lavfi", "-i", "testsrc2=size=176x120:rate=30", "-frames:v", "4", "-c:v", "mpeg2video", m2)
    big = mpdv.encode("cif", "testsrc2", ["-q:v", "5"], frames=4, size="352x288")
    good = open(mpdv.stream_set("scroll"), "rb").read()
    items = [open(m2, "rb").read()] + list(M.EOS) + [open(big, "rb").read()] + list(M.EOS) + [good]
    r, dec = run_and_check("not_playable", items)
    assert len(dec.done) == 20 and r.cnt["pics"] == 20

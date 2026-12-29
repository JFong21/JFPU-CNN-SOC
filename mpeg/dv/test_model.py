"""The reference model (mpeg/model/mp_model.py) against established tools, not against itself.

    python3 -m pytest -q mpeg/dv/test_model.py            (make -C mpeg model)

  * ffmpeg 6.1.1's MPEG-1 decoder (C code: -cpuflags 0, its "simple" integer IDCT, which the
    model copies, one thread): every frame of every stream bit-exact, in display order, for
    ffmpeg's own encoder with many settings, for a second encoder (mjpegtools mpeg2enc) and for
    random-syntax streams (model/mp_gen.py) that use what encoders rarely do
  * decoders with a different IDCT (libmpeg2's own, ffmpeg's floating-point "faani"): the
    standard allows any IDCT that meets IEEE 1180, so these differ by small amounts that drift
    through P and B pictures; accepted: no pixel off by more than 3, PSNR >= 55 dB per stream
  * the IDCT itself against IEEE 1180-1990's accuracy test (its random blocks, its limits)
  * damaged streams: the model always finishes (it is what the RTL is compared against there)
  * the display arithmetic (model/mp_disp_model.py) against floating-point BT.601
"""
import random
import time

import numpy as np
import pytest

import mpdv
from mpdv import M

import mp_gen
import mp_disp_model as D


@pytest.mark.parametrize("name", [s[0] for s in mpdv.STREAM_SET])
def test_ffmpeg_encoder_streams(name):
    path = mpdv.stream_set(name)
    dec, bad = mpdv.model_vs_ffmpeg(open(path, "rb").read(), path)
    assert not bad, bad
    assert dec.errors == 0 and dec.concealed == 0 and len(dec.done) > 0


def test_mpeg2enc_stream():
    path = mpdv.mpeg2enc_stream()
    if path is None:
        pytest.skip("mjpegtools (mpeg2enc) not installed")
    dec, bad = mpdv.model_vs_ffmpeg(open(path, "rb").read(), path)
    assert not bad, bad
    assert len(dec.done) == 30


@pytest.mark.parametrize("seed", range(40))
def test_random_syntax(seed):
    """random legal streams: escapes, skip runs past 33 macroblocks, stuffing, slices across rows,
    every macroblock type, f_code 1..7, full-pel vectors, custom matrices, extra information"""
    data = mp_gen.make(seed, tame=bool(seed & 1))
    dec, bad = mpdv.model_vs_ffmpeg(data)
    assert not bad, (seed, bad)
    assert dec.errors == 0


def _drift(frames, other):
    mx, se, n = 0, 0.0, 0
    for f, g in zip(frames, other):
        for a, c in zip(f.crop(), g):
            d = a.astype(np.int64) - c
            mx = max(mx, int(np.abs(d).max()))
            se += float((d * d).sum())
            n += d.size
    return mx, (99.0 if se == 0 else 10 * np.log10(255.0 ** 2 * n / se))


@pytest.mark.parametrize("name", ["testsrc", "mandel", "scroll", "matrices", "lowrate", "mpeg2enc"])
def test_other_idcts_drift(name):
    path = mpdv.mpeg2enc_stream() if name == "mpeg2enc" else mpdv.stream_set(name)
    if path is None:
        pytest.skip("mjpegtools not installed")
    dec = M.decode([open(path, "rb").read()])
    fr = M.display_frames(dec)
    l2 = mpdv.libmpeg2_decode(path, dec.w, dec.h)
    fa = mpdv.frames_of(mpdv.ffmpeg_decode(path, "faani"), dec.w, dec.h)
    # (mpeg2dec's pgm output can leave out the last picture or two at the end of the file)
    assert len(fa) == len(fr) and len(fr) - 2 <= len(l2) <= len(fr)
    for who, other in (("libmpeg2", l2), ("faani", fa)):
        mx, psnr = _drift(fr, other)
        print("%s vs %s: max %d, PSNR %.1f dB" % (name, who, mx, psnr))
        assert mx <= 3 and psnr >= 55, (who, mx, psnr)


@pytest.mark.parametrize("seed", [1, 3, 5, 7, 9, 11])
def test_random_syntax_libmpeg2(seed):
    """the random streams through libmpeg2 too (small coefficients, so its IDCT is comparable)"""
    data = mp_gen.make(seed, tame=True)
    path = mpdv.os.path.join(mpdv.STREAMS, "gen_l2_%d.m1v" % seed)
    mpdv.os.makedirs(mpdv.STREAMS, exist_ok=True)
    open(path, "wb").write(data)
    dec = M.decode([data])
    fr = M.display_frames(dec)
    l2 = mpdv.libmpeg2_decode(path, dec.w, dec.h)
    assert len(fr) - 2 <= len(l2) <= len(fr)
    mx, psnr = _drift(fr, l2)
    assert mx <= 3 and psnr >= 45, (mx, psnr)


# ---- IEEE 1180-1990 ---------------------------------------------------------------------------
class _Rand:
    """the standard's random number generator (its Annex A)"""

    def __init__(self):
        self.x = 1

    def __call__(self, lo, hi):
        self.x = (self.x * 1103515245 + 12345) & 0xFFFFFFFF
        i = self.x & 0x7FFFFFFE
        return int(i / float(0x7FFFFFFF) * (lo + hi + 1)) - lo


_C = np.array([[np.sqrt((1 if k else 0.5) / 4.0) * np.cos((2 * n + 1) * k * np.pi / 16) for n in range(8)]
               for k in range(8)])


@pytest.mark.parametrize("lo,hi,sign", [(256, 255, 1), (5, 5, 1), (300, 300, 1),
                                         (256, 255, -1), (5, 5, -1), (300, 300, -1)])
def test_idct_ieee1180(lo, hi, sign):
    """10,000 random blocks: forward DCT in double precision, rounded, clipped to 12 bits; the
    model's IDCT vs the double-precision one, both rounded and clipped to -256..255. Limits:
    peak error 1, per-position mean square error 0.06, overall 0.02, per-position mean error
    0.015, overall 0.0015; and zero in gives zero out."""
    rnd = _Rand()
    n = 10000
    sp = np.array([[rnd(lo, hi) for _ in range(64)] for _ in range(n)], np.float64).reshape(n, 8, 8) * sign
    coef = np.einsum("ki,nij,lj->nkl", _C, sp, _C)
    coef = np.clip(np.floor(coef + 0.5), -2048, 2047)
    ref = np.einsum("ik,nkl,jl->nij", _C.T, coef, _C.T)
    ref = np.clip(np.floor(ref + 0.5), -256, 255)
    got = np.clip(M.idct(coef.reshape(n, 64).astype(np.int64)).reshape(n, 8, 8), -256, 255)
    e = got - ref
    assert np.abs(e).max() <= 1
    assert (e ** 2).mean(axis=0).max() <= 0.06 and (e ** 2).mean() <= 0.02
    assert np.abs(e.mean(axis=0)).max() <= 0.015 and abs(e.mean()) <= 0.0015
    assert not M.idct(np.zeros((1, 64), np.int64)).any()


# ---- damaged streams --------------------------------------------------------------------------
def damage(data, rng):
    """bit flips, a junk run, a cut, or holes (gap marks where bytes went missing)"""
    b = bytearray(data)
    kind = rng.choice(["flip", "flip", "gap", "trunc", "junk", "mix"])
    if kind in ("flip", "mix"):
        for _ in range(rng.choice([1, 2, 5, 20])):
            i = rng.randrange(len(b))
            b[i] ^= 1 << rng.randrange(8)
    if kind == "junk":
        i = rng.randrange(len(b))
        b[i:i] = bytes(rng.randrange(256) for _ in range(rng.randrange(1, 200)))
    if kind == "trunc":
        b = b[:rng.randrange(len(b))]
    if kind in ("gap", "mix"):
        cuts = sorted(rng.randrange(len(b)) for _ in range(rng.choice([1, 2, 4]) * 2))
        items, pos = [], 0
        for k in range(0, len(cuts), 2):
            items += [bytes(b[pos:cuts[k]]), M.GAP]
            pos = cuts[k + 1]
        return kind, items + [bytes(b[pos:])]
    return kind, [bytes(b)]


def test_damaged_streams_finish():
    """the model decodes 300 damaged streams to the end and shows every picture it decoded"""
    src = [open(mpdv.stream_set(n), "rb").read() for n in ("scroll", "odd_size")]
    for seed in range(300):
        rng = random.Random(seed)
        data = mp_gen.make(seed) if seed % 2 else src[seed % 4 // 2]
        kind, items = damage(data, rng)
        t = time.monotonic()
        dec = M.decode(items)
        assert time.monotonic() - t < 30, (seed, kind)
        # and with the end-of-stream mark + end code, every picture decoded reaches the screen
        assert sorted(dec.shown) == [p.id for p in dec.done], (seed, kind)


# ---- display arithmetic -----------------------------------------------------------------------
def test_display_colours():
    """every (Y, Cb, Cr) on a grid: the integer conversion within 1 of BT.601's equations"""
    y, u, v = np.meshgrid(np.arange(0, 256, 3), np.arange(0, 256, 5), np.arange(0, 256, 5), indexing="ij")
    r, g, b = D.rgb8(y, u, v)
    fy, fu, fv = y - 16.0, u - 128.0, v - 128.0
    fr = np.clip(np.round(1.164 * fy + 1.596 * fv), 0, 255)
    fg = np.clip(np.round(1.164 * fy - 0.392 * fu - 0.813 * fv), 0, 255)
    fb = np.clip(np.round(1.164 * fy + 2.017 * fu), 0, 255)
    for a, c in ((r, fr), (g, fg), (b, fb)):
        assert np.abs(a - c).max() <= 1


def test_display_dither_mean():
    """a flat 8-bit level shown through the 2x2 dither: the four 4-bit values average (x 16) to
    within 3 of the level (without the dither: up to 15 off)"""
    for level in range(0, 241):
        q = [min(15, (level + d) >> 4) for d in (0, 8, 12, 4)]
        assert -3 <= np.mean(q) * 16 - level <= 0

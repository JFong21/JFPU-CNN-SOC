"""The bit-exact model (sr/model/sr_model.py) on its own: the integer bicubic against MATLAB's
imresize, the convolution against a plain loop, the requantizer's rounding, the stored network's
accumulators and outputs inside the RTL's widths on extreme pictures, the weight ROM layout, the
hex files in sr/mem against the parameters, the chroma and screen rules, and (when the datasets
are downloaded) that no test picture is also a training picture."""
import os
import sys
import tempfile

import numpy as np
import pytest

import srdv as V

M = V.M
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "ml"))
import srdata as D  # noqa: E402

PARAMS = M.load_params()
RNG = np.random.default_rng(5)


def pictures():
    """random, smooth, edges, flat black/white, checkerboard: (H, W) uint8 at the board size"""
    out = [RNG.integers(0, 256, (M.H, M.W)).astype(np.uint8)]
    yy, xx = np.mgrid[0:M.H, 0:M.W]
    out.append(((np.sin(xx / 7.0) + np.cos(yy / 5.0)) * 60 + 128).astype(np.uint8))
    out.append(np.where((xx // 9 + yy // 13) % 2 == 0, 0, 255).astype(np.uint8))
    out.append(np.zeros((M.H, M.W), np.uint8))
    out.append(np.full((M.H, M.W), 255, np.uint8))
    out.append(np.where((xx + yy) % 2 == 0, 0, 255).astype(np.uint8))
    return out


def test_bicubic_matches_matlab():
    """the integer taps (-3, 29, 111, -9) / 128 with mirrored edges give MATLAB's imresize x2 to
    within one level, and differ only on rare rounding ties"""
    diff = total = 0
    for lr in pictures() + [RNG.integers(0, 256, (17, 23)).astype(np.uint8)]:
        mine = M.bicubic(lr).astype(int)
        ref = D.bicubic_up2(lr).astype(int)
        d = np.abs(mine - ref)
        assert d.max() <= 1
        diff += int((d > 0).sum())
        total += d.size
    assert diff / total < 2e-3, (diff, total)


def test_nearest_is_pixel_repeat():
    lr = pictures()[0]
    assert np.array_equal(M.bicubic(lr, "nearest"), np.kron(lr, np.ones((2, 2), np.uint8)))


def test_conv3x3_against_loop():
    cin, cout, h, w = 3, 5, 6, 7
    x = RNG.integers(0, 256, (cin, h, w))
    wt = RNG.integers(-128, 128, (cout, cin, 3, 3))
    b = RNG.integers(-1 << 20, 1 << 20, cout)
    acc = M.conv3x3(x, wt, b)
    xp = np.zeros((cin, h + 2, w + 2), np.int64)
    xp[:, 1:-1, 1:-1] = x
    ref = np.zeros((cout, h, w), np.int64)
    for o in range(cout):
        for yy in range(h):
            for xx in range(w):
                ref[o, yy, xx] = b[o] + int((xp[:, yy:yy + 3, xx:xx + 3] * wt[o]).sum())
    assert np.array_equal(acc, ref)


def test_requant_rounds_half_up_and_clamps():
    acc = np.array([-5, -3, -2, -1, 0, 1, 2, 3, 5, 1 << 20]).reshape(1, 1, -1)
    m = np.array([1])
    out = M.requant(acc, m, 2, -256, 255)[0, 0]
    # (acc + 2) >> 2 with an arithmetic shift: -0.5 rounds up to 0, 0.5 rounds up to 1
    assert list(out) == [-1, -1, 0, 0, 0, 0, 1, 1, 1, 255]
    assert list(M.requant(acc, m, 2, 0, 255)[0, 0][:4]) == [0, 0, 0, 0]


def test_params_fit_the_rtl_widths():
    for l, p in enumerate(PARAMS):
        assert p["w"].min() >= -128 and p["w"].max() <= 127
        assert p["m"].min() >= 0 and p["m"].max() < (1 << M.M_BITS)
        assert np.abs(p["b"]).max() < (1 << (M.ACC_BITS - 1))
        assert p["w"].shape == (M.CHANS[l + 1], M.CHANS[l], 3, 3)
        assert 1 <= p["sh"] <= 40


def test_network_on_extreme_pictures():
    """residual() asserts every accumulator fits ACC_BITS; outputs stay in the residual's range"""
    for lr in pictures():
        tr = []
        r = M.residual(lr, PARAMS, trace=tr)
        assert r.shape == (2 * M.H, 2 * M.W)
        assert r.min() >= -256 and r.max() <= 255
        for x in tr[:-1]:
            assert x.min() >= 0 and x.max() <= 255
        up = M.upscale(lr, PARAMS)
        assert up.min() >= 0 and up.max() <= 255


def test_rom_words_layout():
    for l, p in enumerate(PARAMS):
        k = M.K[l]
        words = M.rom_words(p, k)
        cout, cin = p["w"].shape[:2]
        g = cin // k
        assert len(words) == 9 * g
        for s, v in enumerate(words):
            pos, grp = divmod(s, g)
            for o in range(cout):
                for e in range(k):
                    byte = (v >> ((o * k + e) * 8)) & 0xFF
                    wv = byte - 256 if byte > 127 else byte
                    assert wv == p["w"][o, grp * k + e, pos // 3, pos % 3]


def test_hex_files_match_params():
    mem = os.path.dirname(M.PARAMS)
    with tempfile.TemporaryDirectory() as t:
        M.write_hex(PARAMS, t)
        for f in sorted(os.listdir(t)):
            assert open(os.path.join(t, f)).read() == open(os.path.join(mem, f)).read(), f


def test_chroma_up():
    c = np.full((M.CH, M.CW), 77)
    assert np.all(M.chroma_up(c) == 77)
    ramp = np.tile(np.arange(M.CW) * 3, (M.CH, 1))
    up = M.chroma_up(ramp)
    assert up.shape == (M.HH, M.HW)
    assert np.all(np.diff(up[0]) >= 0)


def test_edges_are_bicubic():
    """the outer EDGE LR pixels (2 EDGE HR pixels) a side have a 0 residual; inside they don't"""
    e = 2 * M.EDGE
    for lr in pictures():
        r = M.residual(lr, PARAMS)
        assert not r[:e].any() and not r[-e:].any() and not r[:, :e].any() and not r[:, -e:].any()
    assert M.residual(pictures()[0], PARAMS)[e:-e, e:-e].any()


def test_screen_layouts():
    lr = pictures()[1]
    ch = np.full((M.CH, M.CW, 2), 128)
    res = M.residual(lr, PARAMS)
    s0 = M.screen(lr, ch, res, 0)
    s1 = M.screen(lr, ch, res, 1)
    s2 = M.screen(lr, ch, res, 2, div=100)
    s3 = M.screen(lr, ch, res, 3)
    assert s0.shape == (480, 640, 3) and s0.max() <= 15
    assert np.array_equal(s2[:, :200], s1[:, :200])
    assert np.all(s2[:, 200:202] == 15)
    assert np.array_equal(s2[:, 202:], s0[:, 202:])
    assert np.all(s3[:120] == 0) and np.all(s3[360:] == 0)
    assert np.all(M.screen(lr, ch, res, 0, on=False) == 0)


@pytest.mark.skipif(not os.path.isdir(os.path.join(D.DATA, "test", "BSD100")),
                    reason="datasets not downloaded (sr/ml/fetch.sh)")
def test_test_sets_not_in_training():
    assert D.check_disjoint() == 0

"""The stabilizer's model (stab/model/vs_model.py, the spec the RTL matches bit for bit): its
pieces on cases with known answers, and the whole thing against a floating-point OpenCV
reference on synthetic shaky clips whose true camera path is known."""
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import vs_model as M      # noqa: E402
import clips              # noqa: E402
import evaluate as E      # noqa: E402


def textured(seed, h=M.H, w=M.W):
    import cv2
    rng = np.random.default_rng(seed)
    a = cv2.GaussianBlur((rng.random((h + 80, w + 80)) * 255).astype(np.float32), (0, 0), 2.0)
    a = np.clip((a - a.mean()) * 4 + 128, 0, 255)
    return a.astype(np.uint8)


def test_xorshift_sequence():
    x = M.SEED
    seen = set()
    for _ in range(1000):
        x = M.xorshift(x)
        assert 0 < x < 1 << 32
        seen.add(x)
    assert len(seen) == 1000


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_detect_fast_is_detect(seed):
    Y = textured(seed)[:M.H, :M.W]
    Hh = M.down(Y)
    assert M.detect(Hh) == M.detect_fast(Hh)


def test_flat_has_no_corners():
    Hh = M.down(np.full((M.H, M.W), 77, np.uint8))
    assert all(f is None for f in M.detect_fast(Hh))


def test_parabola():
    assert M.parabola(100, 50, 100) == 0
    assert M.parabola(100, 50, 50) == 8 or M.parabola(100, 50, 50) == 4  # flat side: halfway
    assert M.parabola(50, 50, 100) == -M.parabola(100, 50, 50)
    assert M.parabola(10, 50, 10) == 0          # not a minimum: no offset
    for sm, s0, sp in [(90, 20, 60), (300, 40, 41), (41, 40, 300)]:
        q = M.parabola(sm, s0, sp)
        exact = (sm - sp) / (2 * (sm - 2 * s0 + sp)) * 16
        assert abs(q - max(-8, min(8, exact))) <= 0.5


@pytest.mark.parametrize("shift", [(3, -2), (-11, 7), (0, 0), (12, 12)])
def test_match_known_shift(shift):
    """a frame moved by whole pixels: every match lands on the shift exactly (in 1/16 px)"""
    big = textured(7)
    a = big[40:40 + M.H, 40:40 + M.W]
    dx, dy = shift
    b = big[40 - dy:40 - dy + M.H, 40 - dx:40 - dx + M.W]
    Ha, Hb = M.down(a), M.down(b)
    t = M.grab(M.detect_fast(Ha), Ha, a)
    got = [M.match_one(x, Hb.astype(np.int64), b.astype(np.int64)) for x in t if x is not None]
    got = [g for g in got if g is not None]
    assert len(got) >= 20
    good = sum(1 for (px, py, qx, qy, _, _) in got if (qx - px, qy - py) == (16 * dx, 16 * dy))
    assert good >= 0.9 * len(got)


def _similarity_matches(rng, n, a, b, tx, ty, n_out):
    m = []
    for k in range(n):
        px = int(rng.integers(-150, 150)) * 16
        py = int(rng.integers(-110, 110)) * 16
        qx, qy = M.apply(a, b, tx, ty, px, py)
        if k < n_out:
            qx += int(rng.integers(100, 400)) * (1 if rng.random() < 0.5 else -1)
            qy += int(rng.integers(100, 400))
        m.append((px, py, qx, qy))
    return m


@pytest.mark.parametrize("n,n_out", [(40, 0), (40, 15), (30, 14), (12, 4)])
def test_ransac_lsq_recover_similarity(n, n_out):
    rng = np.random.default_rng(n * 100 + n_out)
    a, b, tx, ty = 65536 + 900, -1200, 5 * 16 + 3, -9 * 16
    m = _similarity_matches(rng, n, a, b, tx, ty, n_out)
    hyp, cnt, _ = M.ransac(m, M.SEED)
    assert hyp is not None and cnt == n - n_out
    fa, fb, ftx, fty, ninl = M.lsq(m, hyp)
    assert ninl == n - n_out
    assert abs(fa - a) <= 8 and abs(fb - b) <= 8 and abs(ftx - tx) <= 1 and abs(fty - ty) <= 1


def test_ransac_needs_spread_points():
    """all matches within a few pixels: no pair is far enough apart to fit a rotation"""
    m = [(16 * k, 16 * k, 16 * k + 32, 16 * k) for k in range(10)]
    hyp, cnt, rng = M.ransac(m, M.SEED)
    assert hyp is None and cnt == 0
    # the generator moved on by 2K draws anyway (the hardware's timing does not depend on data)
    x = M.SEED
    for _ in range(2 * M.K):
        x = M.xorshift(x)
    assert rng == x


def test_smoothing_follows_a_pan_and_cancels_shake():
    """a steady pan: the correction dies away (the view follows the pan); a shake on top of it
    is mostly cancelled; corrections never pass the margin"""
    D, V = [0] * 4, [0] * 4
    corr_log = []
    rng = np.random.default_rng(1)
    for k in range(400):
        shake = int(rng.normal(0, 40))
        D, V, corr = M.smooth_step(D, V, [32 + shake, 0, 0, 0], 4)
        corr_log.append(corr[0])
        for c in range(4):
            assert abs(corr[c]) <= M.MARGIN[c] + 1
    D2, V2 = [0] * 4, [0] * 4
    for k in range(300):
        D2, V2, c2 = M.smooth_step(D2, V2, [32, 0, 0, 0], 4)
    assert abs(c2[0]) <= 1                       # pan alone: nothing left to correct
    assert np.std(corr_log[100:]) > 20           # the shake is being corrected


def test_warp_identity_is_the_frame():
    Y = textured(3)[:M.H, :M.W]
    C = np.full((M.CH, M.CW, 2), 128, np.uint8)
    out = M.warp(Y, C, M.IDENT)
    for k in range(3):
        assert (out[..., k] == Y).all()


def test_warp_shift_and_outside_black():
    Y = textured(4)[:M.H, :M.W]
    C = np.full((M.CH, M.CW, 2), 128, np.uint8)
    out = M.warp(Y, C, (65536, 0, 10 << 16, -6 << 16))        # sample 10 right, 6 up
    assert (out[6:, :M.W - 10, 0] == Y[:M.H - 6, 10:]).all()
    assert (out[:6] == 0).all() and (out[:, M.W - 10:] == 0).all()


def test_screen_layouts():
    rng = np.random.default_rng(0)
    s = rng.integers(0, 256, (M.H, M.W, 3))
    o = rng.integers(0, 256, (M.H, M.W, 3))
    for lay in range(4):
        scr = M.screen(s, o, lay)
        assert scr.shape == (480, 640, 3) and scr.max() <= 15
    assert (M.screen(s, o, 2)[:120] == 0).all() and (M.screen(s, o, 2)[360:] == 0).all()
    assert (M.screen(s, o, 0)[0, 0] == np.minimum(s[0, 0] >> 4, 15)).all()


def test_new_stream_keeps_generator():
    st = M.Stabilizer()
    c = clips.clip("still")
    st.process(c["Y"][0], c["C"][0])
    st.process(c["Y"][1], c["C"][1])
    r = st.rng
    st.reset()
    assert st.rng == r and st.tmpl is None and st.D == [0] * 4


# ---- the measurement: stabilization on clips with known shake, against OpenCV ----------------------------
@pytest.mark.parametrize("name", ["still", "rough", "movers", "lowcon"])
def test_stabilizes_like_opencv(name):
    rows = E.evaluate(name, verbose=True)
    raw, hw, cv, tm = rows["raw"], rows["hw model"], rows["opencv"], rows["true motion"]
    # jitter (high-frequency part of the view's path) at least 3x lower than the raw clip
    assert hw["jit"][0] < raw["jit"][0] / 3 and hw["jit"][1] < raw["jit"][1] / 2
    # and no worse than the floating-point OpenCV pipeline by more than 10% (+ a small floor)
    assert hw["jit"][0] <= cv["jit"][0] * 1.10 + 0.05
    assert hw["jit"][1] <= cv["jit"][1] * 1.10 + 0.01
    # motion estimates within half a pixel at the frame corners (movers: within OpenCV's error)
    assert hw["err"] < max(0.5, cv["err"])
    assert hw["fails"] == 0

"""The bit-exact model (stereo/model/sd_model.py) on its own: each step against a plain, slow
re-statement of the definition, the RTL's widths, the screen, and sanity on scenes with known
depth. (make -C stereo model, ~20 s)"""
import numpy as np

import sddv as V

M = V.M


def naive_census(img, x, y):
    h, w = img.shape
    c = int(img[y, x])
    bits = 0
    for j in range(-3, 4):
        for i in range(-4, 5):
            if i == 0 and j == 0:
                continue
            yy, xx = min(max(y + j, 0), h - 1), min(max(x + i, 0), w - 1)
            bits = (bits << 1) | int(int(img[yy, xx]) < c)
    return bits


def test_census_and_costs():
    rng = np.random.default_rng(1)
    L = rng.integers(0, 256, (12, 20)).astype(np.uint8)
    R = rng.integers(0, 256, (12, 20)).astype(np.uint8)
    cl, cr = M.census(L), M.census(R)
    for y in range(12):
        for x in range(20):
            assert int(cl[y, x]) == naive_census(L, x, y)
    c = M.costs(L, R, dmax=8)
    for y in range(12):
        for x in range(20):
            for d in range(8):
                want = bin(int(cl[y, x]) ^ int(cr[y, x - d])).count("1") if x >= d else M.CB
                assert c[y, x, d] == want


def naive_paths(c, p1, p2):
    h, w, dm = c.shape
    out = []
    for dx, dy in M.PATHS:
        L = np.zeros_like(c)
        order = [(y, x) for y in range(h) for x in (range(w) if dx >= 0 else range(w - 1, -1, -1))]
        for y, x in order:
            qy, qx = y - dy, x - dx
            if not (0 <= qy < h and 0 <= qx < w):
                L[y, x] = c[y, x]
                continue
            q = L[qy, qx]
            m = int(q.min())
            for d in range(dm):
                t = min(int(q[d]), m + p2)
                if d > 0:
                    t = min(t, int(q[d - 1]) + p1)
                if d < dm - 1:
                    t = min(t, int(q[d + 1]) + p1)
                L[y, x, d] = c[y, x, d] + t - m
        out.append(L)
    return out


def test_paths():
    rng = np.random.default_rng(2)
    c = rng.integers(0, 63, (6, 9, 10)).astype(np.int32)
    for p1, p2 in M.PRESETS:
        a, b = M.paths(c, p1, p2), naive_paths(c, p1, p2)
        for x, y in zip(a, b):
            assert (x == y).all()
            assert x.max() <= M.CMAX + p2 < 256


def test_widths():
    for p1, p2 in M.PRESETS:
        M.check_widths(p1, p2)
    # an extreme pair: every cost 0 or 62 -> path costs at their bound
    L = np.tile(np.array([0, 255] * 160, np.uint8), (240, 1))
    R = np.roll(L, 1, 1)
    d4, v, det = M.match(L, R, *M.PRESETS[2], detail=True)
    assert max(x.max() for x in det["L"]) <= M.CMAX + M.PRESETS[2][1]
    assert det["s"].max() < 1024


def test_winner_right_disparity_subpixel():
    rng = np.random.default_rng(3)
    L = rng.integers(0, 256, (16, 70)).astype(np.uint8)
    R = rng.integers(0, 256, (16, 70)).astype(np.uint8)
    d4, v, det = M.match(L, R, med=False, detail=True)
    s, dl, dr = det["s"], det["dl"], det["dr"]
    h, w, dm = s.shape
    for y in range(h):
        for x in range(w):
            assert dl[y, x] == min(range(dm), key=lambda d: (s[y, x, d], d))
            cand = [d for d in range(dm) if x + d < w]
            assert dr[y, x] == min(cand, key=lambda d: (s[y, x + d, d], d))
            d = dl[y, x]
            ok = x - d >= 0 and abs(d - dr[y, x - d]) <= 1
            assert v[y, x] == ok
            # quarter pixel: the parabola's vertex rounded to quarters (half up in size)
            if 0 < d < dm - 1:
                a, b, e = int(s[y, x, d - 1]), int(s[y, x, d]), int(s[y, x, d + 1])
                den = 2 * (a + e - 2 * b)
                off = (a - e) / den if den else 0.0
                k = int(np.floor(abs(off) * 4 + 0.5))
                assert det["q"][y, x] == (k if off > 0 else -k)
            else:
                assert det["q"][y, x] == 0


def test_median():
    rng = np.random.default_rng(4)
    d = rng.integers(0, 253, (9, 11))
    v = rng.random((9, 11)) > 0.3
    md, mv = M.median3(d, v)
    assert (mv == v).all()
    for y in range(9):
        for x in range(11):
            keys = sorted((d[yy, xx] + 1) if v[yy, xx] else 0
                          for yy in (max(y - 1, 0), y, min(y + 1, 8)) for xx in (max(x - 1, 0), x, min(x + 1, 10)))
            m = keys[4]
            assert md[y, x] == (m - 1 if v[y, x] and m > 0 else d[y, x])


def test_screen():
    rng = np.random.default_rng(5)
    d4 = rng.integers(0, 253, (240, 320))
    v = rng.random((240, 320)) > 0.2
    g = rng.integers(0, 256, (240, 320)).astype(np.uint8)
    lut = M.turbo_lut()
    s0 = M.screen(d4, v, g, 0)
    assert (s0[11, 21] == (lut[d4[5, 10]] if v[5, 10] else 0)).all()
    assert (M.screen(d4, v, g, 1)[11, 21] == g[5, 10] >> 4).all()
    s2 = M.screen(d4, v, g, 2)
    assert (s2[0] == 0).all() and (s2[120, 5] == g[0, 5] >> 4).all()
    assert (s2[130, 330] == (lut[d4[10, 10]] if v[10, 10] else 0)).all()
    s3 = M.screen(d4, v, g, 3, scale=True)
    want = (lut[min(2 * d4[5, 10], 255)] + (g[5, 10] >> 4)) >> 1 if v[5, 10] else (g[5, 10] >> 4) >> 1
    assert (s3[10, 20] == want).all()
    assert (M.screen(d4, v, g, 0, on=False) == 0).all()
    # Turbo: near (high disparity) red, far blue
    assert lut[255][0] > lut[255][2] and lut[30][2] > lut[30][0]


def test_scenes_known_depth():
    for kind in ("layers", "far", "flat"):
        L, R, t = V.scene(5, kind)
        d4, v = M.frame(L, R)
        ok = np.abs(d4 / 4 - t) <= 1
        assert ok[v].mean() > 0.95 and v.mean() > 0.8, kind


def test_effective_frames():
    """the ring model: a lost row reads what the ring held there (row - 16 of the frame)"""
    rng = np.random.default_rng(6)
    fr = [(rng.integers(0, 256, (240, 320)).astype(np.uint8),) * 2 for _ in range(2)]
    sent = [(0, r) for r in range(240)] + [(1, r) for r in range(240) if r not in (40, 41)]
    eff = V.effective_frames(fr, sent)
    assert (eff[1][0][40] == fr[1][0][24]).all() and (eff[1][0][41] == fr[1][0][25]).all()
    assert (eff[1][0][42] == fr[1][0][42]).all()

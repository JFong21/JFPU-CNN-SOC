"""ct_model.py (the specification the RTL follows) against independent statements of each piece.

    python3 -m pytest -q ct/dv/test_model.py            (make -C ct model)
"""
import os
import subprocess
import sys

import numpy as np

import ctdv as V
from ctdv import M, S


def body_mask(r=110):
    x = np.arange(M.NI) - (M.NI - 1) / 2
    return np.hypot(*np.meshgrid(x, x)) < r


def rms_hu(a, b, m):
    return float(np.sqrt(np.mean((S.hu(a) - S.hu(b))[m] ** 2)))


def test_log2():
    """L(I) == 4096 log2(I) within the table's rounding for every 16-bit count; L(0) = L(1) = 0"""
    i = np.arange(65536)
    L = M.log2c(i)
    ref = 4096 * np.log2(np.maximum(i, 1))
    assert L[0] == 0 and L[1] == 0
    err = L - ref
    assert np.abs(err).max() <= 1.8, np.abs(err).max()        # table rounding + the mantissa bits cut above 4096
    assert np.all(np.diff(L) >= 0)                              # monotonic


def test_filter_tables():
    """H = FFT of the band-limited ramp kernel: real, even, about |f| (cycles a sample) away from DC,
    a small positive DC (not the zero a sampled |f| has); the windows fall to their textbook values"""
    h = M.kernel()
    H = np.fft.fft(h)
    assert np.abs(H.imag).max() < 1e-12
    f = np.abs(np.fft.fftfreq(M.NF))
    assert np.abs(H.real[20:236] - f[20:236]).max() < 0.004
    assert 0 < H.real[0] < 0.002
    assert abs(M.h_float(3)[256]) < 1e-12                       # Hann: zero at Nyquist
    assert abs(M.h_float(1)[256] / M.h_float(0)[256] - 2 / np.pi) < 1e-9
    assert abs(M.h_float(2)[256]) < 1e-9                        # cosine: zero at Nyquist
    for s in range(4):
        assert M.HT[s].max() < 1 << 17 and M.HT[s].min() >= 0
        assert np.abs(M.HT[s] - 4 * 65536 * M.h_float(s)[:257]).max() <= 0.5


def test_filt_pair_vs_convolution():
    """the board's FFT filter == 2^QS (p * h) (a direct linear convolution) within a few LSB, both
    views at once, with every window; view b doesn't leak into view a"""
    rng = np.random.default_rng(1)
    for s in range(4):
        pa = rng.integers(0, 40000, M.ND)
        pb = (20000 + 15000 * np.sin(np.arange(M.ND) / 9)).astype(np.int64)
        qa, qb = M.filt_pair(pa, pb, s)
        h = np.real(np.fft.ifft(M.h_float(s)))                 # the windowed kernel (circular, NF)
        hh = np.concatenate([h[-(M.ND - 1):], h[:M.ND]])        # lags -255..255
        ra = np.convolve(pa, hh)[M.ND - 1:2 * M.ND - 1] * (1 << M.QS)
        rb = np.convolve(pb, hh)[M.ND - 1:2 * M.ND - 1] * (1 << M.QS)
        assert np.abs(qa - ra).max() < 40 and np.abs(qb - rb).max() < 40, (s, np.abs(qa - ra).max(), np.abs(qb - rb).max())
        qa1, qb1 = M.filt_pair(pa, np.zeros(M.ND, np.int64), s)
        assert np.abs(qa1 - qa).max() <= 24 and np.abs(qb1).max() <= 24   # (rounding shared in one FFT: ~2 p LSB)


def test_interp_and_geometry():
    """t from the closed form == the RTL's adds (16 cs a group, - sn a row, lane offsets j cs); the
    interpolation == float linear interpolation within an LSB; outside the detectors 0"""
    rng = np.random.default_rng(2)
    for th in rng.uniform(0, 2 * np.pi, 8):
        cs, sn = M.angle_cs(th)
        t = M.tmap(cs, sn)
        tr = M.t00(cs, sn)
        for y in range(0, 256, 37):
            tg = tr - y * sn
            for g in range(16):
                for j in (0, 5, 15):
                    assert tg + j * cs == t[y, 16 * g + j]
                tg += 16 * cs
        q = rng.integers(-100000, 100000, M.ND)
        v = M.interp(q, t)
        tf = t / (1 << M.FRAC)
        qq = np.concatenate([q, [0]])
        i = np.floor(tf).astype(int)
        ok = (i >= 0) & (i <= 255)
        ic = np.clip(i, 0, 255)
        fq = ((t >> 12) & 255) / 256
        ref = np.where(ok, qq[ic] * (1 - fq) + qq[ic + 1] * fq, 0)
        assert np.abs(v - ref).max() <= 0.5 + 1e-9
    # geometry: a point object at (x, y) lands on detector X cos + Y sin + 127.5
    cs, sn = M.angle_cs(np.radians(30))
    t = M.tmap(cs, sn) / (1 << M.FRAC)
    X, Y = 200 - 127.5, 127.5 - 40
    assert abs(t[40, 200] - (X * np.cos(np.radians(30)) + Y * np.sin(np.radians(30)) + 127.5)) < 1e-3


def test_reconstruction_vs_float_and_truth():
    """noiseless scans of each phantom: the board's image == float FBP of the same counts within
    1 HU rms over the body; float FBP of the exact line integrals vs the phantom (the method's own
    error: edges and partial volume) is the bigger term"""
    m = body_mask()
    for name in ["head", "chest", "bars"]:
        ph = S.PHANTOMS[name]()
        sc = S.Scanner(3)
        th, c = sc.scan(ph, 360, noise=False)
        air = np.rint(sc.i0 * sc.gain).astype(np.int64)
        b = M.Board()
        for dg in S.datagrams(th, c, air=air):
            b.feed(dg)
        ref = M.fbp_float(np.log(air)[None, :] - np.log(np.maximum(c, 1)), th)
        e = rms_hu(b.mu(), ref, m)
        assert e < 1.0, (name, e)
        gt = S.image(ph)
        assert rms_hu(ref, gt, m) < 90, (name, rms_hu(ref, gt, m))


def test_reconstruction_vs_skimage():
    """an independent filtered backprojection (scikit-image's iradon, its own geometry and
    interpolation) of the same line integrals agrees with the board's image (skipped without
    scikit-image)"""
    try:
        from skimage.transform import iradon
    except ImportError:
        import pytest
        pytest.skip("scikit-image not installed")
    ph = S.head()
    sc = S.Scanner(4)
    th, c = sc.scan(ph, 360, noise=False)
    air = np.rint(sc.i0 * sc.gain).astype(np.int64)
    b = M.Board()
    for dg in S.datagrams(th, c, air=air):
        b.feed(dg)
    p = np.log(air)[None, :] - np.log(np.maximum(c, 1))
    # skimage puts the centre of n detectors at n // 2 and of the image at size // 2, this design at
    # (n - 1) / 2: so it gets 255 detectors (neighbours averaged: centre 127 = our 127.5) and makes
    # a 255 x 255 image, compared with our image's 2 x 2 averages (the same centres). Its angle is
    # ours in degrees.
    ps = (p[:, :-1] + p[:, 1:]) / 2
    sk = iradon(ps.T, theta=np.degrees(th), filter_name="ramp", output_size=255, circle=True)
    mu = b.mu()
    m4 = (mu[:-1, :-1] + mu[1:, :-1] + mu[:-1, 1:] + mu[1:, 1:]) / 4
    x = np.arange(255) - 127
    m = np.hypot(*np.meshgrid(x, x)) < 100
    e = rms_hu(m4, sk, m)
    assert e < 6, e                        # (its ramp filter and interpolation differ a little)
    assert np.corrcoef(m4[m], sk[m])[0, 1] > 0.9999


def test_window_and_display():
    """window(): the HU range maps to grey 0..255 (the board's display formula on a known image);
    the presets; the dither keeps the average grey"""
    mu = M.MU_W * (1 + np.linspace(-200, 300, 64) / 1000)
    k = 360
    acc = np.rint(mu * 4096 * (1 << M.QS) * k / (np.pi * np.log(2))).astype(np.int64)
    for w, l in [(400, 40), (60, 40), (1500, -600), (2000, 300), (4000, 1000)]:
        G, O = M.window(w, l)
        g = M.gain(G, k)
        pix = ((acc * g + (1 << (M.PSH - 1))) >> M.PSH) + O
        hu = S.hu(mu)
        ref = (hu - (l - w / 2)) * 255 / w
        sel = (ref > 2) & (ref < 253)
        assert np.abs(pix[sel] - ref[sel]).max() < 1.2, (w, l)        # (pix and O each rounded)
    assert M.gain(9038, 1) == 9038 << 8 and M.gain(65535, 1) == (1 << 23) - 1 and M.gain(565, 0) == 0
    v = np.full((64, 64), 77)
    y, x = np.mgrid[0:64, 0:64]
    assert abs(M.dither(v, y, x).mean() * 16 - 77) < 1.0
    assert (M.CFG_DEF["g"], M.CFG_DEF["o"]) == M.window(400, 40)


def test_datagrams_and_text():
    """view datagrams, configuration bytes, rows, done and stats replies round-trip; the screen's
    fields"""
    c = np.arange(M.ND) * 200
    dg = M.view_dgram(513, 7, -1048576, 12345, c, M.F_FIRST | M.F_LAST)
    v = M.parse_view(dg)
    assert len(dg) == M.VLEN and v["view"] == 513 and v["scan"] == 7 and v["cs"] == -1048576 and v["sn"] == 12345
    assert np.array_equal(v["counts"], c) and v["flags"] == 3
    assert M.parse_view(dg[:-1]) is None and M.parse_view(b"XT" + dg[2:]) is None
    cfg = dict(filt=2, g=1234, o=-77, ssh=9, vsh=1, w=1500, l=-600)
    assert M.parse_cfg(M.cfg_bytes(cfg)) == cfg and len(M.cfg_bytes(cfg)) == 12
    assert M.snum(-600, 5) == " -600" and M.snum(40, 5) == "   40" and M.snum(-123456, 5) == "-9999"
    assert M.num(0, 3) == "  0" and M.num(12345, 3) == "999"
    g = M.text_grid(dict(scan=3, views=360, scans=12, sps=7, lost=0, air=1), M.eff_cfg(M.CFG_DEF, 0))
    row = "".join(ch for ch, _ in g[23])
    assert "RAM-LAK" in row and "400" in row and "40" in row


def test_gen_current():
    """rtl/ct_tables.svh is what gen.py writes now"""
    r = subprocess.run([sys.executable, os.path.join(V.ROOT, "model", "gen.py"), "--check"], capture_output=True)
    assert r.returncode == 0, r.stdout

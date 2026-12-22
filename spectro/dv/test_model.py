"""Model sanity: the fixed-point model against floating point, and the ROM images in mem/
against the model (make gen keeps them in step)."""
import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "model"))
import spmodel as M      # noqa: E402


def test_fft_matches_numpy():
    rng = np.random.default_rng(5)
    for _ in range(20):
        x = rng.integers(-32768, 32768, M.N)
        re, im = M.fft(x)
        ref = np.fft.fft(x.astype(float))
        err = np.array(re) + 1j * np.array(im) - ref
        # 9 stages of rounding: a few LSBs absolute; Q16 twiddles: under 1e-5 (-100 dB) of the peak
        assert np.abs(err).max() <= 16 + 1e-5 * np.abs(ref).max()
        ser = 10 * np.log10((np.abs(ref) ** 2).sum() / (np.abs(err) ** 2).sum())
        assert ser > 95                                # signal-to-error ratio, dB


def test_no_overflow_at_extremes():
    for x in ([32767] * M.N, [-32768] * M.N, [32767, -32768] * (M.N // 2),
              [-32768 if (i * 37) % M.N < M.N // 2 else 32767 for i in range(M.N)]):
        M.fft(x)                                       # asserts on any 26-bit overflow


def test_window_and_tables():
    w = M.hann()
    assert w.max() == 32767 and w[0] == 0 and (w[1:] == w[1:][::-1]).all()   # periodic Hann
    assert w.sum() * 32768 < 2 ** 38                    # |X| < 2**23 after the window
    wr, wi = M.twiddles()
    assert wr[0] == 65536 and wi[0] == 0 and wr[128] == 0 and wi[128] == -65536
    assert (np.abs(np.hypot(wr, wi) - 65536) <= 1).all()
    cm = M.cmap()
    assert len(cm) == 256 and cm[0] == (0, 0, 0) and cm[255] == (15, 15, 15)
    lum = [r * 3 + g * 6 + b for r, g, b in cm]
    assert all(b >= a - 2 for a, b in zip(lum, lum[1:]))   # brighter as it gets louder


def test_log_and_pixel():
    assert [M.log2q(p) for p in (0, 1, 2, 3, 4, 7, 8, 15)] == [0, 0, 8, 12, 16, 22, 24, 31]
    for p in (1000, 2 ** 40 + 12345, 2 ** 50 + 1):
        assert abs(M.log2q(p) / 8 - np.log2(p)) < 0.125
    assert M.pixel(0, 2, 64, 0) == 0 and M.pixel(2 ** 50, 2, 64, 3) == 255


def test_tone_lands_in_its_bin():
    t = np.arange(4096)
    for f in (500, 3000, 15000, 23000):
        x = np.round(20000 * np.sin(2 * np.pi * f * t / M.FS)).astype(int)
        r = M.run(x, fpc_base=0)
        k = round(f / (M.FS / M.N))
        assert all(int(np.argmax(px)) == k for _, px in r["columns"])


def test_roms_up_to_date():
    """mem/ and rtl/sp_cfg.svh are what gen.py writes now."""
    files = ["mem/sp_hann.hex", "mem/sp_twiddle.hex", "mem/sp_cmap.hex", "rtl/sp_cfg.svh"]
    before = {f: open(os.path.join(ROOT, f)).read() for f in files}
    subprocess.run([sys.executable, "gen.py"], cwd=os.path.join(ROOT, "model"), check=True)
    for f in files:
        assert open(os.path.join(ROOT, f)).read() == before[f], f + " was stale"

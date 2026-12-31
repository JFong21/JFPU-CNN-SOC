"""The bit-exact model (radar/model/rd_model.py) on its own: its FFT against numpy's, the log2
approximation, the whole range-Doppler map against the independent float reference
(rd_scene.py), the detector on simple cases, the generated RTL tables, the datagrams and the
screen text. (make -C radar model)"""
import os
import subprocess
import sys

import numpy as np
import pytest

import rddv as V

M, S = V.M, V.S
sys.path.insert(0, os.path.join(V.ROOT, "host"))
import rd_host as H  # noqa: E402


@pytest.mark.parametrize("n", [8, 128, 512])
def test_fft_vs_numpy(n):
    """fft_sdf with no halving and room to grow == numpy's FFT within the twiddle rounding, in
    bit-reversed stream order"""
    rng = np.random.default_rng(n)
    re = rng.integers(-2000, 2000, (4, n))
    im = rng.integers(-2000, 2000, (4, n))
    tw = M.twiddles(n)
    yr, yi = M.fft_sdf(re, im, 40, 0, tw)
    br = M.bitrev(n.bit_length() - 1)
    ref = np.fft.fft(re + 1j * im, axis=1)
    got = np.zeros_like(ref)
    got[:, br] = yr + 1j * yi
    err = np.abs(got - ref).max()
    assert err < 2e-4 * np.abs(ref).max() + (n.bit_length() - 1), err   # twiddles are Q16


def test_range_fft_never_saturates_on_12_bit_input():
    """no 12-bit input (|x| <= 2047) reaches the 18-bit limit anywhere in the range FFT: DC and
    square waves at full scale (the worst case: every window-weighted sample adding up), the
    leakage-like near-DC tone, full-scale tones, random full-scale signs"""
    t = np.arange(M.NS)
    xs = [np.full(M.NS, 2047), np.full(M.NS, -2048),
          2047 * np.where((t // 4) % 2 == 0, 1, -1), 2047 * np.where(t % 2 == 0, 1, -1),
          np.rint(2047 * np.cos(2 * np.pi * 0.3 * t / M.NS)), np.rint(2047 * np.cos(2 * np.pi * 100.5 * t / M.NS))]
    rng = np.random.default_rng(5)
    xs += [2047 * rng.choice([-1, 1], M.NS) for _ in range(20)]
    x = np.array(xs, np.int64)
    re = (x * M.WIN_R + 4096) >> 13
    im = np.zeros_like(re)
    lim = (1 << (M.WR - 1)) - 1
    seen = []
    orig = M.sat
    try:
        M.sat = lambda v, w: (seen.append(int(np.abs(v).max())) if w == M.WR else None, orig(v, w))[1]
        M.fft_sdf(re, im, M.WR, M.RSCALE, M.TW_R)
    finally:
        M.sat = orig
    assert max(seen) <= lim, (max(seen), lim)


def test_fft_halving_rounds_to_even():
    """the halving rounds exact halves to the even neighbour: no bias over many values"""
    v = np.arange(-1000, 1000)
    h = (v >> 1) + (v & (v >> 1) & 1)
    assert abs((h - v / 2).mean()) < 1e-3
    assert (np.abs(h - v / 2) <= 0.5).all()
    assert [int(x) for x in ((np.array([1, 3, 5, -1, -3]) >> 1) +
                             (np.array([1, 3, 5, -1, -3]) & (np.array([1, 3, 5, -1, -3]) >> 1) & 1))] == [0, 2, 2, 0, -2]


def test_log2q():
    """exact at powers of two, monotonic, within the piecewise-linear bound (0.0861) of log2"""
    p = np.unique(np.concatenate([2 ** np.arange(0, 49, dtype=np.int64),
                                  np.random.default_rng(1).integers(1, 1 << 49, 20000)]))
    L = M.log2q(p)
    assert (np.diff(L) >= 0).all()
    assert (M.log2q(2 ** np.arange(49, dtype=np.int64)) == 256 * np.arange(49)).all()
    err = np.log2(p.astype(np.float64)) - L / 256
    assert err.min() > -1e-9 and err.max() < 0.0861 + 1 / 256
    assert M.log2q(np.array([0]))[0] == 0
    assert M.log2q(np.array([(1 << 50) - 1]))[0] <= M.LMASK


def test_map_vs_float_reference():
    """the whole map (range window and FFT, corner turn, Doppler window and FFT, power) against
    rd_scene's float one: the same shape everywhere it rises above the rounding floor"""
    rng = np.random.default_rng(5)
    tg = [(40.0, 7.5, 45), (120.0, -12.0, 40), (200.0, 0.0, 50)]
    x = S.scene(rng, tg, sigma=2.0)
    f = M.frame(x)
    pf = S.power(x)
    pb = f["pm"].astype(np.float64)
    strong = pf > 100 * np.median(pf)
    assert strong.sum() > 20
    ratio = pb[strong] / pf[strong]
    k = np.median(ratio)
    assert np.abs(10 * np.log10(ratio / k)).max() < 0.5        # within 0.5 dB on every strong cell
    noise = ~strong
    assert 0.8 < np.mean(pb[noise]) / (k * np.mean(pf[noise])) < 1.25   # noise floor within 1 dB


def test_cfar_single_targets():
    """three targets well above the noise are found at their cells, nothing else"""
    rng = np.random.default_rng(7)
    tg = [(30.0, 5.0, 30), (90.0, -10.0, 30), (180.0, 20.5, 30)]
    f = M.frame(S.scene(rng, tg, sigma=2.0))
    assert all(S.hits(f["det"], tg))
    assert len(f["dets"]) == 3
    for r, d, L, snr in f["dets"]:
        assert snr > M.CFG_DEF["thr_r"]
        assert f["lm"][d, r] == L


def test_cfar_settings():
    """rmin hides near targets; a notch hides standing ones; GO raises the range noise estimate"""
    rng = np.random.default_rng(8)
    tg = [(2.0, 5.0, 30), (60.0, 0.0, 30), (150.0, -8.0, 30)]
    x = S.scene(rng, tg, sigma=2.0)
    base = M.frame(x, dict(rmin=0))
    assert all(S.hits(base["det"], tg))
    assert not S.hits(M.frame(x, dict(rmin=3))["det"], tg)[0]
    assert S.hits(M.frame(x, dict(rmin=0, notch=1))["det"], tg) == [True, False, True]
    ca, go = M.cfar(base["lm"], dict(M.CFG_DEF, go=0)), M.cfar(base["lm"], dict(M.CFG_DEF, go=1))
    assert (go["noise_r"] >= ca["noise_r"]).all()


def test_top_and_marks():
    """top: by SNR, ties to the earlier, 12 at most; marks: the cell and the 8 round it"""
    d = [(10, 5, 0, 100), (11, 5, 0, 300), (12, 5, 0, 100), (13, 5, 0, 300)] + [(i, 9, 0, 50) for i in range(20)]
    t = M.top(d)
    assert len(t) == M.TOPN and t[:4] == [d[1], d[3], d[0], d[2]]
    lm = np.zeros((M.ND, M.NR), np.int64)
    w = M.marks(lm, [(0, 127, 0, 0)])
    assert w[127, 0] == M.MARK and w[0, 0] == M.RING and w[126, 1] == M.RING and (w != 0).sum() == 6


def test_generated_tables_current():
    """rtl/rd_tables.svh is what gen.py writes now"""
    assert subprocess.run([sys.executable, "gen.py", "--check"], cwd=os.path.join(V.ROOT, "model")).returncode == 0


def test_datagrams():
    """chirp datagram layout, the config bytes, the target and stats replies"""
    x = np.arange(512) - 256
    dg = M.chirp_dgram(0x1234, 77, x)
    assert len(dg) == M.DLEN == 1032
    assert dg[:8] == b"RD\x00\x4d\x12\x34\x00\x00"
    assert int.from_bytes(dg[8:10], "big", signed=True) == -256
    c = H.cfg_datagram(dict(thr_d=0x1234, notch=3, go=1))
    assert c[0:1] == b"C" and len(c) == 13 and c[1:3] == b"\x12\x34" and c[6] == 3 and c[7] == 1
    pl = b"RDT" + bytes([2]) + (5).to_bytes(2, "big") + (40).to_bytes(2, "big") + (104700).to_bytes(4, "big")
    pl += bytes([10, 70]) + (3000).to_bytes(2, "big") + (1500).to_bytes(2, "big")
    pl += bytes([200, 1]) + (2900).to_bytes(2, "big") + (1300).to_bytes(2, "big")
    t = M.parse_targets(pl)
    assert t == dict(frame=5, total=40, cycles=104700, dets=[(10, 70, 3000, 1500), (200, 1, 2900, 1300)])
    st = M.parse_stats(b"RDS" + b"".join(i.to_bytes(4, "big") for i in range(M.NSTAT)))
    assert list(st.values()) == list(range(M.NSTAT)) and len(M.STATS) == M.NSTAT


def test_screen_text():
    """the list entries, the static labels, and the map placed and coloured"""
    assert M.entry((123, 64 - 25, 0, 1540)) == "123M -12.5M/S 18DB"
    assert M.entry((5, 64 + 3, 0, 260)) == "  5M  +1.5M/S  3DB"
    assert M.entry(None) == " " * 18
    g = M.text_grid(dict(frames=7, fps=25, targets=3, lost=0, top=[]), M.CFG_DEF)
    assert "".join(ch for ch, _ in g[0]).strip().startswith("FMCW RADAR")
    assert "".join(ch for ch, _ in g[M.ROW_STAT][60:70]).strip().startswith("CFAR")
    words = np.zeros((M.ND, M.NR), np.int64)
    words[127, 0] = M.MARK
    img = M.screen(words, M.CFG_DEF)
    assert img[M.MAP_Y, M.MAP_X] == 0xFFF and img[M.MAP_Y + 2, M.MAP_X + 1] == 0xFFF
    assert img[M.MAP_Y + 3, M.MAP_X] == M.PAL[0]

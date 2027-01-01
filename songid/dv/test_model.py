"""The bit-exact model (songid/model/si_model.py) on its own: the vectorized FFT and log against
spectro's one-frame model, the peak rule against a slow spelled-out version, pairs, keys and the
library layout, the vote and decision rules, the /3 decimator's response, recognition of songs and
of songs not in the library, the datagrams, the generated RTL tables. (make -C songid model)"""
import os
import subprocess
import sys

import numpy as np
import pytest

import sidv as V

M, S = V.M, V.S
sys.path.insert(0, os.path.join(V.REPO, "spectro", "model"))
import spmodel as SP  # noqa: E402


def test_fft_and_log_vs_spectro():
    """fft_frames (all frames at once) == spmodel.fft (the RTL's sp_fft model) frame by frame;
    log2q == spmodel.log2q"""
    rng = np.random.default_rng(1)
    x = rng.integers(-32768, 32768, 512 * 5)
    xw = M.frames_of(x)
    re, im = M.fft_frames(xw)
    for k in range(xw.shape[0]):
        assert list(xw[k]) == SP.window(x[256 * k:256 * k + 512])
        r, i = SP.fft(list(xw[k]))
        assert list(re[k]) == r and list(im[k]) == i
    p = np.concatenate([rng.integers(0, 1 << 50, 2000), np.arange(64), [1 << 51]])
    assert list(M.log2q(p)) == [SP.log2q(int(v)) for v in p]


def slow_peaks(L, p=M.P):
    """the peak rule as written in the guide: bin b of frame c is a peak when it is the largest
    within +-PF bins (the lower bin wins a tie) and its value is above every such frequency
    maximum (at the same bin, so over the same +-PF bins) in the earlier PT frames and not below
    any in the later PT frames; BLO..BHI, >= THR;
    the K largest (lower bin first on a tie), listed by rising bin"""
    nf = L.shape[0]
    PT, PF = p["PT"], p["PF"]
    fm = np.zeros_like(L)
    ok = np.zeros(L.shape, bool)
    for t in range(nf):
        for b in range(256):
            lo, hi = max(0, b - PF), min(255, b + PF)
            w = L[t, lo:hi + 1]
            fm[t, b] = w.max()
            ok[t, b] = lo + int(np.argmax(w)) == b
    out = []
    for c in range(PT, nf - PT):
        cand = []
        for b in range(p["BLO"], p["BHI"] + 1):
            v = L[c, b]
            if not ok[c, b] or v < p["THR"]:
                continue
            if all(fm[c - d, b] < v for d in range(1, PT + 1)) and \
               all(fm[c + d, b] <= v for d in range(1, PT + 1)):
                cand.append(b)
        cand = sorted(cand, key=lambda q: (-int(L[c, q]), q))[:p["K"]]
        out.append([(int(q), int(L[c, q])) for q in sorted(cand)])
    return out


@pytest.mark.parametrize("seed", [1, 2])
def test_peaks_vs_slow(seed):
    """the vectorized peak finder == slow_peaks, on a song's spectra and on coarse random values
    (many ties)"""
    L = M.spectra(V.song(seed, 30.0)[int(M.FS) * 10:int(M.FS) * 13])
    assert M.peaks(L) == slow_peaks(L)
    rng = np.random.default_rng(seed)
    R = rng.integers(150, 175, (40, 256)) * 2
    assert M.peaks(R) == slow_peaks(R)


def test_pairs_and_keys():
    """every pair: t1 < t2 <= t1 + DT, |f2 - f1| <= DF, at most FAN pairs an anchor, the key
    unpacks to the pair; bucket and tag from mix are the key's hash"""
    keys, t1, pk, L = M.fingerprint(V.song(3, 30.0))
    pr = M.pairs(pk)
    fan = {}
    kb = M.keybits()
    assert kb == 19
    for key, a, b, f1, f2 in pr:
        assert a < b <= a + M.P["DT"] and abs(f2 - f1) <= M.P["DF"]
        assert key >> 11 == f1 and ((key >> 5) & 63) == f2 - f1 + M.P["DF"] and (key & 31) == b - a - 1
        fan[(a, f1)] = fan.get((a, f1), 0) + 1
    assert max(fan.values()) <= M.P["FAN"] and len(pr) > 100
    bk, tag = M.mix(keys)
    assert ((bk << 5) | tag == (keys * M.P["MIXK"]) % (1 << kb)).all()


def test_library_layout():
    """entries sorted by bucket, start/end bracket each bucket, the words unpack; too many entries
    raise LibraryFull rather than being cut"""
    lib = V.make_lib([1, 2, 3], 30.0)
    nb = 1 << M.P["HB"]
    assert len(lib.end) == nb and lib.end[-1] == len(lib.words)
    for e in range(0, len(lib.words), 7):
        b = int(np.searchsorted(lib.end, e, side="right"))
        assert lib.start[b] <= e < lib.end[b]
    w = lib.words
    assert ((w >> 18) == lib.e_song).all() and (((w >> 5) & 8191) == lib.e_t).all() and ((w & 31) == lib.e_tag).all()
    # a song keeps the first REP entries of a key
    rl = M.Library()
    assert rl.add(0, [7] * 10 + [8], list(range(11))) == M.P["REP"] + 1
    rl.build()
    assert sorted(rl.e_t) == list(range(M.P["REP"])) + [10]
    big = M.Library(dict(M.P, MAXE=1000))
    big.add(0, np.arange(1001), np.zeros(1001, np.int64))
    with pytest.raises(M.LibraryFull):
        big.build()


def test_vote_and_decide():
    """counters per (song, offset bin) saturate at 255; a song's best is the first bin to reach its
    top; the decision takes the lowest song on a tie, and needs minv and the margin"""
    lib = M.Library(dict(M.P, REP=1000))
    key = 12345
    lib.add(2, [key] * 300, [1000] * 300)
    lib.add(5, [key] * 3, [500] * 3)
    lib.build()
    v = M.vote(lib, np.array([key]), np.array([10]))
    assert v["best"][2] == 255 and v["hits"] == 303 and v["votes"] == 303
    assert v["bbin"][2] == (1000 - 10 + 2) >> 2 and v["best"][5] == 3
    d = M.decide(v, 8, 4)
    assert d["match"] and d["s1"] == 2 and d["s2"] == 5 and d["off"] == ((1000 - 10 + 2) >> 2) << 2
    v = dict(best=np.array([0, 9, 9] + [0] * 29), bbin=np.zeros(32, np.int64))
    d = M.decide(v, 8, 0)
    assert d["s1"] == 1 and d["s2"] == 2 and d["match"]
    assert not M.decide(v, 8, 1)["match"] and not M.decide(v, 10, 0)["match"]
    assert M.decide(dict(best=np.zeros(32, np.int64), bbin=np.zeros(32, np.int64)), 0, 0)["s2"] == 1
    # an offset below 0 doesn't vote (both songs' entries are earlier than the query's time)
    v = M.vote(lib, np.array([key]), np.array([1003]))
    assert v["hits"] == 303 and v["votes"] == 0


def test_dec3_response():
    """the /3 low-pass: flat in the pass band, -6 dB at the cut-off, >= 60 dB down where the
    output would alias back below 3.5 kHz"""
    h = M.dec3_coeffs()
    assert h.sum() == 32768 and len(h) == 96
    f = lambda hz: 20 * np.log10(abs(np.sum(h * np.exp(-2j * np.pi * hz / M.FS_MIC * np.arange(96)))) / 32768)
    assert abs(f(1000)) < 0.1 and f(3300) > -1.5 and -7 < f(3550) < -5
    assert max(f(hz) for hz in np.arange(M.FS - 3500, M.FS_MIC / 2, 25)) < -60


def test_recognize():
    """clean 5-second clips of library songs are found with their offset (within one offset bin);
    clips of songs not in the library are not matched"""
    seeds = [1, 2, 3, 4, 5, 6]
    lib = V.make_lib(seeds, 60.0)
    n = int(5 * M.FS)
    for i, s in enumerate(seeds):
        at = 30 * int(M.FS)
        r = M.recognize(lib, V.clip_of(V.song(s, 60.0), at, n, 0.5))
        assert r["match"] and r["s1"] == i, (s, r["s1"], r["c1"], r["c2"])
        assert abs(r["off"] - at / 256) <= 4, (r["off"], at / 256)
    for s in (101, 102, 103):
        r = M.recognize(lib, V.clip_of(V.song(s, 60.0), 20 * int(M.FS), n, 0.5))
        assert not r["match"], (s, r["c1"], r["c2"])


def test_datagrams():
    assert M.dg_write(0x1234, 1, 0x010203, [0x7FFFFF, 5]) == b"W\x12\x34\x01\x01\x02\x03\x7f\xff\xff\x00\x00\x05"
    assert M.dg_write(1, 3, 0, [160, 8]) == b"W\x00\x01\x03\x00\x00\x00\x00\xa0\x00\x08"
    assert M.dg_audio(7, [-1, 256]) == b"A\x00\x07\xff\xff\x01\x00"
    assert len(M.dg_audio(1, np.zeros(M.AUDIO_MAX))) <= 1472
    assert len(M.dg_write(1, 1, 0, [0] * M.WORDS_MAX)) <= 1472
    pl = b"R\x00\x09\x01\x03\x20\x05\x02" + (100).to_bytes(2, "big") + (3).to_bytes(2, "big") + bytes(18)
    r = M.parse_reply(pl)
    assert r["match"] and r["s1"] == 3 and r["c1"] == 32 and r["off"] == 100 and r["secs"] == 3
    lib = V.make_lib([1, 2], 20.0)
    w = M.lib_writes(lib)
    assert sum(len(x[2]) for x in w if x[0] == 0) == 1 << M.P["HB"]
    assert sum(len(x[2]) for x in w if x[0] == 1) == len(lib.words)
    assert sum(len(x[2]) for x in w if x[0] == 2) == 32


def test_generated_tables_current():
    subprocess.run([sys.executable, os.path.join(V.ROOT, "model", "gen.py"), "--check"], check=True)

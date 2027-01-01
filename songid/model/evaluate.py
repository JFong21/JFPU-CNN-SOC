"""How well the song recognizer works, measured on the bit-exact model (what the board computes,
result for result: dv/test_core.py and test_board.py check the RTL against it). Writes
results.md and results.png.

    python3 evaluate.py            (make -C songid eval, ~15 min on 4 cores)
    python3 evaluate.py --quick    (fewer clips, ~3 min)

The songs are synthesized (si_music.py: seeds, nothing copyrighted). The library is as many
120-second songs as the board's 65,536 entries hold. Clips start at random places in a song.
1. The library: entries a song, how full the memory is, what the memories cost.
2. Recognition against clip length (3, 5, 10 s) and what is added: white noise at 10, 5, 0,
   -5 dB SNR, another song (not in the library) mixed in at 5 and 0 dB, a room (reverberation,
   RT60 0.5 s) alone and with 5 dB noise. Right = a match on the right song; wrong = a match on
   another; none = no match.
3. Songs not in the library: how often one is matched (a false match), and the vote counts of
   right answers and of songs not in the library, which set minv and margin.
4. Level: the peak threshold is absolute (thr = 160 log units), so a quiet clip has fewer peaks.
5. Library size: recognition and false matches with 4 .. all songs loaded; and (model only) a
   library 4x the board's memory.
6. The microphone path: clips through the PDM modulator and the board's decimation chain (CIC,
   FIR, DC blocker, the /3 filter) against the same clips handed over directly.
"""
import functools
import multiprocessing as mp
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import si_model as M   # noqa: E402
import si_music as S   # noqa: E402

QUICK = "--quick" in sys.argv
SECONDS = 120.0
PER_SONG = 1 if QUICK else 2              # clips of each library song per condition
N_OUT = 16 if QUICK else 48               # songs not in the library
OUT0 = 1001
LENGTHS = [3, 5, 10]
FS = M.FS


@functools.lru_cache(maxsize=None)
def song(seed):
    return S.song(seed, SECONDS).astype(np.float64)


@functools.lru_cache(maxsize=2)
def room_ir():
    """a room: the direct sound, then exponentially decaying noise (RT60 0.5 s), 0 dB direct to
    reverberant energy; normalized so the sum has the clip's level"""
    r = np.random.default_rng(7)
    n = int(0.6 * FS)
    t = np.arange(n) / FS
    tail = r.normal(0, 1, n) * np.exp(-6.91 * t / 0.5)
    tail[:int(0.005 * FS)] = 0
    tail *= 1.0 / np.sqrt(np.sum(tail ** 2))
    h = tail
    h[0] += 1.0
    return h / np.sqrt(np.sum(h ** 2))


def make_clip(seed, at, secs, cond, rng, gain=1.0):
    """cond: ("clean",) | ("white", snr) | ("music", snr) | ("room",) | ("room", snr)"""
    x = song(seed)
    i = int(at * FS)
    n = int(secs * FS)
    pre = int(0.6 * FS) if cond[0] == "room" else 0
    c = x[max(0, i - pre):i + n].copy()
    if cond[0] == "room":
        c = np.convolve(c, room_ir())[len(c) - n:len(c)] if i >= pre else np.convolve(c, room_ir())[i:i + n]
    p = np.mean(c ** 2) + 1e-12
    if cond[0] == "white" or (cond[0] == "room" and len(cond) > 1):
        c = c + rng.normal(0, np.sqrt(p / 10 ** (cond[-1] / 10)), len(c))
    elif cond[0] == "music":
        o = song(int(OUT0 + 500 + rng.integers(100)))
        j = int(rng.integers(0, len(o) - n))
        m = o[j:j + n]
        c = c + m * np.sqrt(p / (np.mean(m ** 2) + 1e-12) / 10 ** (cond[1] / 10))
    c = c / (np.max(np.abs(c)) + 1e-9) * 0.5 * gain          # the clip's peak at -6 dBFS x gain
    return np.clip(np.round(c * 32767), -32768, 32767).astype(np.int64)


_LIB = {}
_FP = {}                                   # (seed, p_key) -> (keys, t1), filled before the pools fork
BIG = dict(M.P, MAXE=4 * M.P["MAXE"], HB=M.P["HB"] + 2, SONGS=128)   # model only
NOREP = dict(M.P, REP=1 << 30, MAXE=1 << 20)                          # every entry kept


def fp_job(a):
    seed, p_key = a
    keys, t1, _, _ = M.fingerprint(S.to_int16(song(seed)), M.P if p_key == "board" else BIG)
    return (seed, p_key), (keys, t1)


def get_lib(n, p_key="board"):
    key = (n, p_key)
    if key not in _LIB:
        lib = M.Library({"board": M.P, "big": BIG, "norep": NOREP}[p_key])
        fk = "board" if p_key == "norep" else p_key
        for s in range(n):
            if (s + 1, fk) in _FP:
                keys, t1 = _FP[(s + 1, fk)]
                lib.add(s, keys, t1, S.title(s + 1))
            else:
                lib.add_song(s, S.to_int16(song(s + 1)), S.title(s + 1))
        _LIB[key] = lib.build()
    return _LIB[key]


def n_fit():
    """how many 120-second songs fit the board's entries"""
    lib = M.Library()
    n = 0
    tot = 0
    per = []
    for s in range(32):
        keys, t1 = _FP[(s + 1, "board")]
        k = lib.add(s, keys, t1, S.title(s + 1))
        if tot + k > M.P["MAXE"]:
            break
        tot += k
        per.append(k)
        n += 1
    return n, per


def run_job(job):
    """job: (nlib, p_key, seed, idx or -1, at, secs, cond, gain, minv, margin, rngseed) ->
    (idx, match, s1, c1, c2, off, at) with minv/margin applied by the caller later too"""
    nlib, p_key, seed, idx, at, secs, cond, gain, rs = job
    lib = get_lib(nlib, p_key)
    rng = np.random.default_rng(rs)
    x = make_clip(seed, at, secs, cond, rng, gain)
    keys, t1, pk, L = M.fingerprint(x, lib.p)
    v = M.vote(lib, keys, t1, lib.p)
    d = M.decide(v, 0, 0, lib.p)
    tv = tv1 = 0
    if idx >= 0:
        # votes for the right song at the true offset bin (and its neighbours)
        b, tag = M.mix(keys, lib.p)
        tb = int(round(at * FS / 256)) >> lib.p["OBIN"]
        for i in range(len(keys)):
            for e in range(lib.start[b[i]], lib.end[b[i]]):
                if lib.e_tag[e] == tag[i] and lib.e_song[e] == idx:
                    o = (int(lib.e_t[e]) - int(t1[i]) + 2) >> lib.p["OBIN"]
                    tv += abs(o - tb) <= 1
                    tv1 += o == tb
    return dict(idx=idx, s1=d["s1"], c1=d["c1"], c2=d["c2"], off=d["off"], at=at, peaks=sum(len(f) for f in pk),
                true_votes=tv, true_votes1=tv1)


def mic_job(job):
    nlib, seed, idx, at, secs, snr, rs = job
    lib = get_lib(nlib)
    rng = np.random.default_rng(rs)
    fsm = FS * 3
    x = S.song(seed, SECONDS, fs=fsm).astype(np.float64)
    i = int(at * fsm)
    c = x[i:i + int((secs + 0.05) * fsm)]
    if snr is not None:
        c = c + rng.normal(0, np.sqrt(np.mean(c ** 2) / 10 ** (snr / 10)), len(c))
    c = c / (np.max(np.abs(c)) + 1e-9)
    # the microphone: 2nd-order delta-sigma at 1.5625 MHz, then the board's chain
    sys.path.insert(0, os.path.join(HERE, "..", "dv"))
    import sidv as V
    bits = V.mic_bits(c, fsm, scale=0.5)
    y = M.mic_chain(bits, 1)[int(0.05 * FS):]
    out = []
    for xx in (y, None):
        if xx is None:     # the same audio through the same /3 filter only, straight in, same level
            d8 = M.dec3(np.round(c * 16384))[int(0.05 * FS):int(0.05 * FS) + len(y)].astype(np.float64)
            xx = np.clip(np.round(d8 / (np.max(np.abs(d8)) + 1e-9) * np.max(np.abs(y))), -32768, 32767).astype(np.int64)
        keys, t1, pk, L = M.fingerprint(xx)
        d = M.decide(M.vote(lib, keys, t1), 0, 0)
        out.append(dict(idx=idx, s1=d["s1"], c1=d["c1"], c2=d["c2"], off=d["off"], at=at))
    return out


def verdict(r, minv=M.P["MINV"], margin=M.P["MARGIN"]):
    m = r["c1"] >= minv and r["c1"] >= r["c2"] + margin
    if not m:
        return "none"
    return "right" if r["s1"] == r["idx"] else "wrong"


def clip_jobs(nlib, conds, lengths, rs0, p_key="board", per_song=PER_SONG, gain=1.0, out=False):
    jobs = []
    rng = np.random.default_rng(rs0)
    for cond in conds:
        for secs in lengths:
            if out:
                for k in range(N_OUT):
                    at = float(rng.uniform(0, SECONDS - secs))
                    jobs.append((nlib, p_key, OUT0 + k, -1, at, secs, cond, gain, int(rng.integers(1 << 30))))
            else:
                for s in range(nlib):
                    for _ in range(per_song):
                        at = float(rng.uniform(0, SECONDS - secs))
                        jobs.append((nlib, p_key, s + 1, s, at, secs, cond, gain, int(rng.integers(1 << 30))))
    return jobs


def cname(c):
    if c[0] == "clean":
        return "clean"
    if c[0] == "room":
        return "room" if len(c) == 1 else "room + %d dB noise" % c[1]
    return "%s noise %d dB" % ("white" if c[0] == "white" else "another song,", c[1])


def main():
    t0 = time.time()
    out = ["# Song recognizer: measured results", "",
           "Produced by `model/evaluate.py`%s on the bit-exact model; the RTL computes the same results "
           "(dv/test_core.py, test_board.py). Songs are synthesized from seeds (model/si_music.py)." %
           (" --quick" if QUICK else ""), ""]
    with mp.Pool(4) as pool:
        for k, v in pool.map(fp_job, [(s, "board") for s in range(1, 33)]):
            _FP[k] = v
    nlib, per = n_fit()
    big_n = 4 * nlib
    with mp.Pool(4) as pool:
        for k, v in pool.map(fp_job, [(s, "big") for s in range(1, big_n + 1)]):
            _FP[k] = v
    sizes = sorted(set([4, 8, 16, nlib]))
    for n in sizes:
        get_lib(n)
    get_lib(big_n, "big")
    get_lib(nlib, "norep")
    print("fingerprints and libraries (%.0f s)" % (time.time() - t0), flush=True)
    lib = get_lib(nlib)
    tot = len(lib.words)
    out += ["## 1. The library", "",
            "%d songs of %d s fit the board's %d entries (%d used, %.0f%%): %.0f entries a song "
            "(%d .. %d), %.1f a second, keeping at most REP = %d entries of a key in a song (section 3)." % (nlib, SECONDS, M.P["MAXE"], tot, 100.0 * tot / M.P["MAXE"],
                                            np.mean(per), min(per), max(per), np.mean(per) / SECONDS, M.P["REP"]), "",
            "| memory | words x bits | kbit | BRAM36 |", "|---|---|---|---|",
            "| index (bucket ends) | 16,384 x 17 | 272 | 8 |",
            "| entries (song, time, tag) | 65,536 x 23 | 1,472 | 46 |",
            "| vote counters | 65,536 x 8 | 512 | 16 |",
            "| spectrogram screen | 81,920 x 4 | 320 | 10 |", "",
            "The entries are most of it: a 120-second song costs about %.0f kbit, so the "
            "A7-100T's 4,860 kbit of block RAM can't hold more than about %d songs even with "
            "nothing else on the chip; more songs need the board's DDR2." %
            (np.mean(per) * 23 / 1000, int(4860e3 / (np.mean(per) * 23))), ""]
    print("library: %d songs, %d entries" % (nlib, tot), flush=True)

    conds = [("clean",), ("white", 10), ("white", 5), ("white", 0), ("white", -5), ("music", 5),
             ("music", 0), ("room",), ("room", 5)]
    with mp.Pool(4) as pool:
        res = pool.map(run_job, clip_jobs(nlib, conds, LENGTHS, 1), chunksize=4)
        print("in-library clips: %d (%.0f s)" % (len(res), time.time() - t0), flush=True)
        ocs = [("clean",), ("white", 5), ("music", 5)]
        ores = pool.map(run_job, clip_jobs(nlib, ocs, LENGTHS, 2, out=True), chunksize=4)
        nres = pool.map(run_job, [j[:1] + ("norep",) + j[2:] for j in clip_jobs(nlib, conds, LENGTHS, 1)], chunksize=4)
        nores = pool.map(run_job, [j[:1] + ("norep",) + j[2:] for j in clip_jobs(nlib, ocs, LENGTHS, 2, out=True)], chunksize=4)
        print("out-of-library clips: %d (%.0f s)" % (len(ores), time.time() - t0), flush=True)
        gains = [1.0, 1 / 4, 1 / 16, 1 / 64]
        gres = {g: pool.map(run_job, clip_jobs(nlib, [("white", 10)], [5], 3, gain=g), chunksize=4) for g in gains}
        print("levels (%.0f s)" % (time.time() - t0), flush=True)
        sres = {}
        q = clip_jobs(4, [("white", 5)], [5], 4, per_song=6 if QUICK else 12)      # songs 1..4, same clips
        for n in sizes:
            sres[n] = (pool.map(run_job, [(n,) + j[1:] for j in q], chunksize=4),
                       pool.map(run_job, clip_jobs(n, [("white", 5)], [5], 5, out=True), chunksize=4))
        bres = (pool.map(run_job, clip_jobs(big_n, [("white", 5)], [5], 6, p_key="big", per_song=1), chunksize=4),
                pool.map(run_job, clip_jobs(big_n, [("white", 5)], [5], 7, p_key="big", out=True), chunksize=4))
        print("library sizes (%.0f s)" % (time.time() - t0), flush=True)
        mrng = np.random.default_rng(8)
        mjobs = []
        nm = 8 if QUICK else 24
        for snr in (None, 5):
            for k in range(nm):
                s = int(mrng.integers(nlib))
                mjobs.append((nlib, s + 1, s, float(mrng.uniform(0, SECONDS - 6)), 5, snr, int(mrng.integers(1 << 30))))
        mres = pool.map(mic_job, mjobs, chunksize=1)
        print("microphone (%.0f s)" % (time.time() - t0), flush=True)

    # ---- 2. recognition table
    def rate(rs):
        v = [verdict(r) for r in rs]
        return v.count("right"), v.count("wrong"), v.count("none"), len(v)
    out += ["## 2. Recognition", "",
            "%d clips a cell (%d of each library song), minv %d, margin %d. right / wrong song / "
            "no match:" % (nlib * PER_SONG, PER_SONG, M.P["MINV"], M.P["MARGIN"]), "",
            "| added | " + " | ".join("%d s clip" % L for L in LENGTHS) + " |",
            "|---|" + "---|" * len(LENGTHS)]
    table = {}
    k = 0
    for cond in conds:
        row = []
        for secs in LENGTHS:
            rs = res[k:k + nlib * PER_SONG]
            k += nlib * PER_SONG
            r, w, nn, n = rate(rs)
            table[(cname(cond), secs)] = r / n
            row.append("**%d%%** (%d / %d / %d)" % (round(100 * r / n), r, w, nn))
        out.append("| %s | %s |" % (cname(cond), " | ".join(row)))
    right = [r for r in res if verdict(r) == "right"]
    offerr = np.array([abs(r["off"] - r["at"] * FS / 256) for r in right])
    # the rest: did the true place get nearly as many votes (the song repeats that part)?
    rep = sum(r["true_votes"] * 2 >= r["c1"] for r, e in zip(right, offerr) if e > 4 + 1e-9)
    far = int(np.sum(offerr > 4 + 1e-9))
    split = np.mean([r["true_votes1"] < r["true_votes"] for r, e in zip(right, offerr) if e <= 4 + 1e-9])
    out += ["", "Where in the song: of the right answers, %.1f%% put the clip's start within 4 frames "
            "(0.13 s, one offset bin) of the truth. Of the other %d, %d had at least half as many "
            "votes at the true place too: the song repeats that part (these songs repeat their "
            "sections, with small changes), and the board reports the repeat that matched best. "
            "In %.0f%% of the right ones the true place's votes were split over two neighbouring "
            "offset bins (a pair's time difference lands on either side of a bin edge)." %
            (100 * np.mean(offerr <= 4 + 1e-9), far, rep, 100 * split), ""]

    # ---- 3. songs not in the library
    out += ["## 3. Songs not in the library", "",
            "%d songs not in the library, one clip each a cell; a match is a false match:" % N_OUT, "",
            "| added | " + " | ".join("%d s clip" % L for L in LENGTHS) + " |", "|---|" + "---|" * len(LENGTHS)]
    k = 0
    for cond in ocs:
        row = []
        for secs in LENGTHS:
            rs = ores[k:k + N_OUT]
            k += N_OUT
            fm = sum(verdict(r) != "none" for r in rs)
            row.append("%d / %d" % (fm, len(rs)))
        out.append("| %s | %s |" % (cname(cond), " | ".join(row)))
    c1_out = np.array([r["c1"] for r in ores])
    c1_in = np.array([r["c1"] for r in res if r["s1"] == r["idx"]])
    out += ["", "The top vote count of a song not in the library: median %d, 99th percentile %d, "
            "largest %d. Of a right song: median %d." % (np.median(c1_out), np.percentile(c1_out, 99),
                                                         c1_out.max(), np.median(c1_in)), "",
            "The thresholds, over every clip above (in-library clips: right answers; out: false matches):", "",
            "| minv | margin | right (all in-library clips) | false matches (all out-of-library clips) |",
            "|---|---|---|---|"]
    for minv in (6, 8, 10, 12, 14):
        for margin in (2, 4, 6):
            r = sum(verdict(x, minv, margin) == "right" for x in res)
            f = sum(verdict(x, minv, margin) != "none" for x in ores)
            mark = " (default)" if (minv, margin) == (M.P["MINV"], M.P["MARGIN"]) else ""
            out.append("| %d%s | %d | %.1f%% | %d / %d |" % (minv, mark, margin, 100.0 * r / len(res), f, len(ores)))
    r0 = sum(verdict(x) == "right" for x in res)
    f0 = sum(verdict(x) != "none" for x in ores)
    r1 = sum(verdict(x) == "right" for x in nres)
    f1 = sum(verdict(x) != "none" for x in nores)
    out += ["", "Where false matches come from: a key repeated all through a song (a bass note or drum "
            "figure at the song's tempo) meets the same repeated key in another song and piles votes "
            "onto one offset. The library keeps at most REP = %d entries of a key in a song; with "
            "every entry kept (%d entries instead of %d), the same clips give %.1f%% right and %d / %d "
            "false matches, against %.1f%% and %d / %d with REP." %
            (M.P["REP"], len(get_lib(nlib, "norep").words), len(lib.words), 100.0 * r1 / len(nres), f1,
             len(nores), 100.0 * r0 / len(res), f0, len(ores)), ""]

    # ---- 4. level
    out += ["## 4. Level", "",
            "5-second clips with 10 dB white noise, the clip's peak at -6 dBFS times the gain:", "",
            "| gain | peaks a clip (median) | right |", "|---|---|---|"]
    for g in gains:
        rs = gres[g]
        r, w, nn, n = rate(rs)
        out.append("| %s (%.0f dB) | %d | %d%% |" % ("1/%d" % round(1 / g) if g < 1 else "1", 20 * np.log10(g),
                                                    np.median([x["peaks"] for x in rs]), round(100 * r / n)))
    out += ["", "The peak threshold is an absolute log value (thr, a configuration register), so a "
            "quiet enough clip loses peaks; at the default it takes a clip far below full scale before "
            "that happens, since a 512-point FFT of a tone gains about 48 dB over one sample.", ""]

    # ---- 5. library size
    out += ["## 5. Library size", "", "The same 5-second clips of songs 1-4 (5 dB white noise) against "
            "libraries of 4 songs and up; the same songs not in the library:", "",
            "| songs loaded | entries | right | false matches (songs not in the library) |", "|---|---|---|---|"]
    for n in sizes:
        a, b = sres[n]
        r, w, nn, tot_ = rate(a)
        fm = sum(verdict(x) != "none" for x in b)
        out.append("| %d | %d | %d%% (%d wrong) | %d / %d |" % (n, len(get_lib(n).words), round(100 * r / tot_), w, fm, len(b)))
    out += ["", "A model-only library 4x the board's memory, every song loaded, a clip of each, 5 s, 5 dB:", "",
            "| songs loaded | entries | right | false matches |", "|---|---|---|---|"]
    a, b = bres
    r, w, nn, tot_ = rate(a)
    fm = sum(verdict(x) != "none" for x in b)
    out += ["| %d (4x the entries, 64k buckets, 3-bit tags) | %d | %d%% (%d wrong) | %d / %d |" %
            (big_n, len(get_lib(big_n, "big").words), round(100 * r / tot_), w, fm, len(b)), ""]

    # ---- 6. microphone
    out += ["## 6. The microphone path", "",
            "5-second clips through a PDM microphone model (2nd-order delta-sigma at 1.5625 MHz) and the "
            "board's decimation chain, against the same audio taken to 8.14 kHz by the /3 filter alone:", "",
            "| added | through the microphone path | handed over directly |", "|---|---|---|"]
    for j, snr in enumerate((None, 5)):
        part = mres[j * nm:(j + 1) * nm]
        a = sum(verdict(p[0]) == "right" for p in part)
        b = sum(verdict(p[1]) == "right" for p in part)
        out.append("| %s | %d / %d | %d / %d |" % ("clean" if snr is None else "white noise %d dB" % snr, a, nm, b, nm))
    out += ["", "This is the chain's own loss only: no loudspeaker, no room, no real microphone.", ""]
    out.append("(%.0f s)" % (time.time() - t0))
    open(os.path.join(HERE, "results.md"), "w").write("\n".join(out) + "\n")
    print("\n".join(out))

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(11, 4))
        for secs, col in zip(LENGTHS, ["#4a7", "#27c", "#c52"]):
            xs = [20, 10, 5, 0, -5]
            ys = [table[("clean", secs)]] + [table[(cname(("white", s)), secs)] for s in (10, 5, 0, -5)]
            ax[0].plot(xs, [100 * y for y in ys], "o-", color=col, label="%d s clip" % secs)
        ax[0].set_xticks([20, 10, 5, 0, -5])
        ax[0].set_xticklabels(["clean", "10", "5", "0", "-5"])
        ax[0].invert_xaxis()
        ax[0].set_xlabel("SNR, white noise (dB)")
        ax[0].set_ylabel("right song (%)")
        ax[0].set_ylim(0, 100)
        ax[0].grid(alpha=0.3)
        ax[0].legend()
        ax[0].set_title("Recognition, %d songs in the library" % nlib)
        bins = np.arange(0, 60, 2)
        ax[1].hist(np.minimum(c1_out, 58), bins=bins, alpha=0.7, color="#c52", label="songs not in the library")
        ax[1].hist(np.minimum(c1_in, 58), bins=bins, alpha=0.5, color="#27c", label="right song")
        ax[1].axvline(M.P["MINV"] - 0.5, color="k", ls="--", lw=1)
        ax[1].set_xlabel("top vote count (58 = 58 or more)")
        ax[1].set_ylabel("clips")
        ax[1].legend()
        ax[1].set_title("Votes: minv = %d" % M.P["MINV"])
        fig.tight_layout()
        fig.savefig(os.path.join(HERE, "results.png"), dpi=110)
    except ImportError:
        print("(no matplotlib: results.png not written)")


if __name__ == "__main__":
    main()

"""How good and how fast the DNA search engine is, from its bit-exact model (dn_model.py), written to
results.md:

  1. agreement: the engine's scores against two trusted aligners (parasail, Biopython) on random
     problems with random scoring, and every alignment it returns re-scored to its own score
  2. mapping: simulated reads (substitutions, short indels, both strands) on a random 1,048,576-base
     reference, and on one with repeats; is the best hit where the read came from, and does parasail
     find the same best score on the whole reference
  3. speed: the engine's clocks per read (its schedule, checked against the RTL by dv/test_core.py)
     against parasail on one core of this machine

  python3 evaluate.py [--quick]          (~15 min on 4 cores; --quick ~2 min)
"""
import argparse
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "dv"))
import dn_model as M  # noqa: E402
import dndv as V  # noqa: E402

PROCS = int(os.environ.get("PROCS", "3"))


def letters(c):
    return "".join(M.LET[x] for x in c)


def pmat(p):
    import parasail
    mat = parasail.matrix_create("ACGTN", p["ma"], -p["mi"])
    for x in range(5):
        mat[4, x] = -p["mn"]
        mat[x, 4] = -p["mn"]
    return mat


# ---- 1. agreement ------------------------------------------------------------------------------------
def agree_one(k):
    import parasail
    from Bio import Align
    rng = np.random.default_rng(1000 + k)
    n = int(rng.integers(20, 3000))
    m = int(rng.integers(1, M.NPE + 1))
    ref = rng.integers(0, 4, n).astype(np.uint8)
    if k % 2:                                    # a related query: a piece of ref with damage
        s = int(rng.integers(0, max(1, n - m)))
        q = ref[s:s + m].copy()
        for i in rng.integers(0, len(q), max(1, m // 10)):
            q[i] = rng.integers(0, 5 if k % 6 == 1 else 4)
        if k % 4 == 1 and m > 10:                # and an indel
            i = int(rng.integers(1, m - 1))
            q = np.concatenate([q[:i], q[i + int(rng.integers(1, 4)):]]) if k % 8 == 1 else \
                np.concatenate([q[:i], rng.integers(0, 4, int(rng.integers(1, 4))).astype(np.uint8), q[i:]])[:M.NPE]
    else:
        q = rng.integers(0, 5 if k % 10 == 0 else 4, m).astype(np.uint8)
    p = dict(ma=int(rng.integers(1, 16)), mi=int(rng.integers(0, 32)), go=int(rng.integers(0, 32)),
             ge=int(rng.integers(0, 32)), mn=int(rng.integers(0, 32))) if k % 3 else dict(M.DEF)
    r = M.search(ref, n, dict(q=q, p=p, fwd=True, rev=False))
    ps = parasail.sw_trace_scan_32(letters(q), letters(ref), p["go"] + p["ge"], p["ge"], pmat(p)).score
    bs = None
    if 4 not in q:
        al = Align.PairwiseAligner(mode="local", match_score=p["ma"], mismatch_score=-p["mi"],
                                   open_gap_score=-(p["go"] + p["ge"]), extend_gap_score=-p["ge"])
        bs = int(al.score(letters(ref), letters(q)))
    rs_ok = True
    if r["found"]:
        s, ie, je = M.rescore(r["runs"], q, ref, r["ref_start"], r["q_start"], p)
        rs_ok = (s, ie, je) == (r["score"], r["q_end"], r["ref_end"]) and not r["trunc"]
    return r["score"], ps, bs, rs_ok, r["found"], r["clipped"]


def agreement(n):
    with Pool(PROCS) as pool:
        out = pool.map(agree_one, range(n), chunksize=20)
    par = sum(1 for a, b, _, _, _, _ in out if a == b)
    bio = [(a, c) for a, _, c, _, _, _ in out if c is not None]
    bio_ok = sum(1 for a, c in bio if a == c)
    found = sum(1 for o in out if o[4])
    res_ok = sum(1 for o in out if o[4] and not o[5] and o[3])
    res_n = sum(1 for o in out if o[4] and not o[5])
    clipped = sum(1 for o in out if o[5])
    return dict(n=n, parasail=par, bio_n=len(bio), bio=bio_ok, found=found, rescore=res_ok, res_n=res_n, clipped=clipped)


# ---- 2. mapping --------------------------------------------------------------------------------------
REF = None


def ref_of(kind, seed=7):
    rng = np.random.default_rng(seed)
    ref = V.random_ref(rng, 1 << M.REF_AW)
    if kind == "repeats":
        # 10% of the genome made of copies of 20 elements of 1,000-3,000 bases, each copy 1-3% diverged
        # (a crude stand-in for transposons): reads from them have near-equal hits elsewhere
        els = [ref[int(s):int(s) + int(ln)].copy() for s, ln in
               zip(rng.integers(0, len(ref) - 4000, 20), rng.integers(1000, 3001, 20))]
        filled = 0
        while filled < len(ref) // 10:
            e = els[int(rng.integers(0, 20))].copy()
            d = rng.random(len(e)) < rng.uniform(0.01, 0.03)
            e[d] = (e[d] + rng.integers(1, 4, int(d.sum()))) % 4
            at = int(rng.integers(0, len(ref) - len(e)))
            ref[at:at + len(e)] = e
            filled += len(e)
    return ref


def init(kind):
    global REF
    REF = ref_of(kind)


def map_one(a):
    import parasail
    k, m, sub, indel = a
    rng = np.random.default_rng(50_000 + k)
    rev = bool(k % 2)
    s, st = V.read_from(rng, REF, m, sub=sub, indel=indel, rev=rev)
    p = dict(M.DEF)
    q = M.query_codes(s)
    r = M.search(REF, len(REF), dict(qs=s, q=q, p=p, fwd=True, rev=True))
    rl = letters(REF)
    want = max(parasail.sw_striped_32(x, rl, p["go"] + p["ge"], p["ge"], pmat(p)).score
               for x in (s, letters(M.revcomp(q))))
    # where the read's first base would sit (strand-corrected: q_start counts along the aligned strand)
    pos = r["ref_start"] - r["q_start"]
    right = r["found"] and r["rev"] == rev and abs(pos - st) <= 8
    good = r["found"] and 2 * r["score"] >= len(q) * p["ma"]
    unique = r["second"] < r["score"]
    return right, good, unique, r["score"] == want, r["score"], r["second"]


def mapping(cfgs, n, kind):
    rows = []
    with Pool(PROCS, initializer=init, initargs=(kind,)) as pool:
        for m, sub, indel in cfgs:
            t = time.time()
            out = pool.map(map_one, [(k, m, sub, indel) for k in range(n)], chunksize=2)
            right = sum(o[0] for o in out)
            good = sum(o[1] for o in out)
            uniq_right = sum(1 for o in out if o[0] and o[2])
            uniq = sum(1 for o in out if o[2])
            agree = sum(o[3] for o in out)
            rows.append(dict(kind=kind, m=m, sub=sub, indel=indel, n=n, right=right, good=good,
                             uniq=uniq, uniq_right=uniq_right, agree=agree))
            print("  %s m=%d sub=%.3f indel=%.3f: %d/%d right, %d unique (%d of them right), parasail same %d (%.0f s)"
                  % (kind, m, sub, indel, right, n, uniq, uniq_right, agree, time.time() - t), flush=True)
    return rows


# ---- 3. speed ----------------------------------------------------------------------------------------
def clocks(m, n, passes=2, aligned=True, steps=None):
    """the engine's schedule (dv/test_core.py's lower bound plus the window pass and the traceback):
    copy the read, per pass NPE loading + one column per base + NPE drain, then the window pass over
    up to WIN + NPE columns, the traceback at 4 clocks a step, the screen text"""
    c = m + passes * (2 * M.NPE + n)
    if aligned:
        c += (M.WIN + 2 * M.NPE) + 4 * (steps or m) + 152 * 3
    return c


def speed():
    import parasail
    rng = np.random.default_rng(9)
    n = 1 << M.REF_AW
    ref = letters(rng.integers(0, 4, n).astype(np.uint8))
    p = dict(M.DEF)
    mat = pmat(p)
    rows = []
    for m in (32, 64, 100, 128):
        q = letters(rng.integers(0, 4, m).astype(np.uint8))
        ts = []
        for _ in range(5):
            t = time.perf_counter()
            parasail.sw_striped_profile_16(parasail.profile_create_16(q, mat), ref, p["go"] + p["ge"], p["ge"])
            ts.append(time.perf_counter() - t)
        t16 = min(ts)
        hw = clocks(m, n) / 100e6
        rows.append(dict(m=m, hw_ms=hw * 1e3, hw_reads=1 / hw, hw_gcups=2 * m * n / hw / 1e9,
                         cpu_ms=2 * t16 * 1e3, cpu_reads=1 / (2 * t16), cpu_gcups=m * n / t16 / 1e9))
    return rows


def write(ag, maps, sp, path):
    L = ["# DNA search engine: results", "",
         "Written by `model/evaluate.py` from the bit-exact model (`dn_model.py`), which the RTL matches",
         "result for result (`make -C dna test`). Scoring is the board's default unless a row says",
         "otherwise: match +2, mismatch -4, gap of length k costs 4 + 2k, N in the read -1.", "",
         "## 1. Scores against trusted aligners", "",
         "%d random problems: references of 20-3,000 bases, reads of 1-128 bases (half of them a damaged" % ag["n"],
         "piece of the reference with substitutions, N and indels, half unrelated), two thirds of them",
         "with random scoring (match 1-15, mismatch, gap open, gap extend and N 0-31).", "",
         "| check | agree |", "|---|---|",
         "| best score == parasail `sw_trace_scan_32` (open = go + ge, extend = ge) | %d / %d |" % (ag["parasail"], ag["n"]),
         "| best score == Biopython `PairwiseAligner` local (reads without N) | %d / %d |" % (ag["bio"], ag["bio_n"]),
         "| returned alignment re-scores to the reported score and end (not clipped) | %d / %d |" % (ag["rescore"], ag["res_n"]),
         "| alignment clipped by the 896-column window (flagged) | %d of %d found |" % (ag["clipped"], ag["found"]), "",
         "A clipped alignment is one longer than the traceback window (896 reference bases): the board",
         "still reports the right score and end, flags the result, and returns the best alignment that",
         "fits. Only scorings with free or near-free gaps make such long alignments from a 128-base read.", "",
         "## 2. Mapping simulated reads", "",
         "1,048,576 random bases (the board's whole reference memory). Each read is taken from a random",
         "place, on a random strand, with the given rate of substitutions and of short indels (1-3",
         "bases), and searched on both strands. *Right* means the best hit is on the read's strand and",
         "starts within 8 bases of where the read came from. *Unique* means the second-best score (best",
         "elsewhere, more than a read length away, or the other strand) is lower than the best. *parasail*",
         "counts reads whose best score parasail, run over the whole reference on both strands, also finds.",
         "The *repeats* genome has 10% of it made of 1-3% diverged copies of 20 elements of 1-3 kb.", "",
         "| genome | read | subst. | indel | right | unique | right of unique | parasail same |",
         "|---|---|---|---|---|---|---|---|"]
    for r in maps:
        L.append("| %s | %d | %.1f%% | %.1f%% | %d / %d | %d | %d / %d | %d / %d |"
                 % (r["kind"], r["m"], 100 * r["sub"], 100 * r["indel"], r["right"], r["n"], r["uniq"],
                    r["uniq_right"], r["uniq"], r["agree"], r["n"]))
    L += ["", "Reads that aren't placed right on the random genome have a better-scoring place elsewhere",
          "(short reads with many errors score little, and a million bases hold chance matches), so the",
          "engine is right to report them there; the *unique* flag (second < best) is how a user tells.",
          "", "## 3. Speed", "",
          "One read against the full 1,048,576-base reference, both strands, with the alignment.",
          "Board: the engine's schedule at 100 MHz (copy, 2 x (128 + 1,048,576 + 128) columns, the",
          "1,152-column window pass, traceback, screen), checked against the RTL's clock counts by",
          "`dv/test_core.py`. CPU: parasail's fastest score-only kernel (`sw_striped_profile_16`, SIMD,",
          "one core of this container's CPU, best of 5), which finds the score but not the alignment.",
          "Cells are read length x reference length x 2 strands.", "",
          "| read | board ms | board reads/s | board GCUPS | 1 CPU core ms | reads/s | GCUPS |",
          "|---|---|---|---|---|---|---|"]
    for r in sp:
        L.append("| %d | %.1f | %.1f | %.1f | %.1f | %.1f | %.1f |" % (r["m"], r["hw_ms"], r["hw_reads"], r["hw_gcups"],
                                                                     r["cpu_ms"], r["cpu_reads"], r["cpu_gcups"]))
    L += ["", "The array's peak is 128 cells a clock = 12.8 GCUPS; a read shorter than 128 leaves PEs idle,",
          "so the board's rate grows with read length while the CPU's SIMD kernel is about flat. The board",
          "takes the same time per read whatever the read: one column per clock. One SIMD core is in the",
          "same range; a many-core PC, or BWA-style seeding that skips almost all of the reference, is far",
          "faster. The engine's worth here is that it's exact (no seeds to miss) and simple, and it's what",
          "hardware aligners (GPU and FPGA ones) build on.", ""]
    open(path, "w").write("\n".join(L))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    t = time.time()
    ag = agreement(300 if a.quick else 3000)
    print("agreement", ag, "%.0f s" % (time.time() - t), flush=True)
    n = 20 if a.quick else 200
    cfgs = [(100, 0.01, 0.002), (100, 0.03, 0.01), (100, 0.08, 0.02), (128, 0.03, 0.01), (50, 0.03, 0.01),
            (50, 0.12, 0.03), (32, 0.05, 0.01), (24, 0.05, 0.01)]
    maps = mapping(cfgs, n, "random")
    maps += mapping([(100, 0.03, 0.01)], n, "repeats")
    sp = speed()
    print(sp)
    write(ag, maps, sp, os.path.join(HERE, "results.md"))
    print("results.md written, %.0f s" % (time.time() - t))


if __name__ == "__main__":
    main()

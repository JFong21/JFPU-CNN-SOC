"""The model against itself and against trusted aligners (dna/model/dn_model.py is the specification).

    python3 -m pytest -q dna/dv/test_model.py            (make -C dna model)

  * the floored unsigned recurrences == the textbook Gotoh matrices (-infinity boundaries), cell for cell
  * the C scan and window == the Python ones (scores, ends, every direction bit)
  * scores == parasail (Smith-Waterman, affine gaps; its "open" is go + ge) and Biopython's
    PairwiseAligner, on random and planted reads, all scoring ranges, N in the query
  * every alignment the traceback gives rescores to the reported score and ends where reported
  * the window: an alignment longer than the window is reported clipped, never wrong
  * the protocol: datagrams round-trip, the board model's bad-datagram rules
  * the generated font and screen tables are up to date
"""
import os
import subprocess
import sys

import numpy as np
import pytest

import dndv as V
from dndv import M, ROOT


def rand_p(rng):
    return dict(ma=int(rng.integers(0, 16)), mi=int(rng.integers(0, 32)), go=int(rng.integers(0, 32)),
                ge=int(rng.integers(0, 32)), mn=int(rng.integers(0, 32)))


def letters(c):
    return "".join(M.LET[x] for x in c)


def parasail_score(q, ref, p):
    import parasail
    mat = parasail.matrix_create("ACGTN", p["ma"], -p["mi"])
    for x in range(5):
        mat[4, x] = -p["mn"]
        mat[x, 4] = -p["mn"]
    return parasail.sw_trace_scan_32(letters(q), letters(ref), p["go"] + p["ge"], p["ge"], mat).score


def case(rng, k):
    n = int(rng.integers(5, 160))
    m = int(rng.integers(1, 48))
    ref = rng.integers(0, 4, n).astype(np.uint8)
    q = rng.integers(0, 5 if k % 3 == 0 else 4, m).astype(np.uint8)
    if k % 2:
        s = int(rng.integers(0, max(1, n - m)))
        q = ref[s:s + m].copy()
        for i in rng.integers(0, len(q), 3):
            q[i] = rng.integers(0, 5)
    p = rand_p(rng) if k % 4 else dict(M.DEF)
    return ref, q, p


def test_floors_change_nothing():
    rng = np.random.default_rng(1)
    for k in range(400):
        ref, q, p = case(rng, k)
        H = M.ref_dp(ref, q, p)
        h, e = [0] * len(q), [0] * len(q)
        for j in range(len(ref)):
            M.column(q, int(ref[j]), p, h, e)
            assert (np.array(h) == H[:, j]).all(), (k, j)


def test_c_equals_python():
    rng = np.random.default_rng(2)
    for k in range(300):
        ref, q, p = case(rng, k)
        n = len(ref)
        rs = int(rng.integers(0, n // 2)) if k % 5 == 0 else 0
        assert M.scan(ref, rs, n, q, p, fast=False) == M.scan(ref, rs, n, q, p, fast=True), k
        j1 = int(rng.integers(rs, n))
        a, b = M.window(ref, rs, j1, q, p, False), M.window(ref, rs, j1, q, p, True)
        assert (a[0] == b[0]).all() and a[1:] == b[1:], k


def test_scores_vs_parasail_and_biopython():
    from Bio import Align
    rng = np.random.default_rng(3)
    for k in range(400):
        ref, q, p = case(rng, k)
        s1 = M.scan(ref, 0, len(ref), q, p)[0]
        assert s1 == parasail_score(q, ref, p), (k, p)
        if k % 4 == 0 and 4 not in q:
            al = Align.PairwiseAligner(mode="local", match_score=p["ma"], mismatch_score=-p["mi"],
                                       open_gap_score=-(p["go"] + p["ge"]), extend_gap_score=-p["ge"])
            assert s1 == int(al.score(letters(ref), letters(q))), (k, p)


def test_alignments_rescore():
    rng = np.random.default_rng(4)
    n_al = 0
    for k in range(400):
        ref, q, p = case(rng, k)
        qy = dict(q=q, p=p, fwd=True, rev=k % 3 == 0)
        r = M.search(ref, len(ref), qy)
        if not r["found"]:
            assert r["score"] == 0 and not r["aligned"]
            continue
        n_al += 1
        qq = M.revcomp(q) if r["rev"] else q
        s, ie, je = M.rescore(r["runs"], qq, ref, r["ref_start"], r["q_start"], p)
        assert (s, ie, je) == (r["score"], r["q_end"], r["ref_end"]), k
        assert not r["clipped"] and not r["trunc"]
        assert r["second"] <= r["score"]
    assert n_al > 300


def test_long_reads_on_a_long_reference():
    """realistic reads (128 bases, 2% substitutions, indels, both strands) on 200,000 random bases:
    the best hit is where the read came from, and parasail agrees on every score"""
    import parasail
    rng = np.random.default_rng(5)
    ref = V.random_ref(rng, 200_000)
    p = dict(M.DEF)
    mat = parasail.matrix_create("ACGTN", p["ma"], -p["mi"])
    rl = letters(ref)
    for k in range(12):
        s, st = V.read_from(rng, ref, M.NPE, sub=0.02, indel=0.01, rev=bool(k % 2))
        r = M.search(ref, len(ref), dict(qs=s, q=M.query_codes(s), p=p, fwd=True, rev=True))
        assert r["rev"] == bool(k % 2) and abs(r["ref_start"] - st) <= 6, (k, r["ref_start"], st)
        want = max(parasail.sw_striped_32(x, rl, p["go"] + p["ge"], p["ge"], mat).score
                   for x in (s, letters(M.revcomp(M.query_codes(s)))))
        assert r["score"] == want


def test_window_clip():
    """a query whose best alignment spans more than WIN reference columns (a huge deletion paid for by
    free gap extension): reported clipped, with the best alignment that fits in the window"""
    rng = np.random.default_rng(6)
    ref = V.random_ref(rng, 3000)
    q = np.concatenate([ref[100:164], ref[164 + 900:164 + 900 + 64]])
    p = dict(ma=2, mi=4, go=6, ge=0, mn=0)            # joined: 256 - 6 = 250 beats one half (128)
    r = M.search(ref, len(ref), dict(q=q, p=p))
    full = M.ref_dp(ref, q, p).max()
    assert r["score"] == full == 250 and r["clipped"] and r["aligned"]
    s, ie, je = M.rescore(r["runs"], q, ref, r["ref_start"], r["q_start"], p)
    assert je == r["ref_end"] and s < r["score"] and r["ref_end"] - r["ref_start"] < M.WIN


def test_region_and_strands():
    rng = np.random.default_rng(7)
    ref = V.random_ref(rng, 5000)
    q = ref[3000:3060].copy()
    p = dict(M.DEF)
    assert M.search(ref, 5000, dict(q=q, p=p))["ref_end"] == 3059
    r = M.search(ref, 5000, dict(q=q, p=p, rs=0, rlen=2000))
    assert r["ref_end"] < 2000 and r["score"] < 120
    r = M.search(ref, 5000, dict(q=M.revcomp(q), p=p, fwd=True, rev=True))
    assert r["rev"] and r["ref_end"] == 3059 and r["score"] == 120
    r = M.search(ref, 5000, dict(q=q, p=p, rs=6000))
    assert not r["found"] and r["cells"] == 0


def test_protocol():
    rng = np.random.default_rng(8)
    ref = V.random_ref(rng, 777)
    b = M.Board(16)
    for dg in V.ref_datagrams(ref):
        assert b.apply(dg)[:4] == b"DNaW"
    assert b.apply(M.dg_length(777))[:4] == b"DNaL"
    assert (b.ref() == ref).all()
    qy = dict(qs="acgtNNacgtGGT", p=dict(M.DEF), id=513, fwd=False, rev=True, align=False, rs=5, rlen=600)
    r = b.apply(M.dg_query(qy))
    pl = M.result_payload(r, 1234)
    g = M.parse_result(pl)
    assert not M.same(g, r) and g["clocks"] == 1234 and r["rev"] and not r["aligned"]
    assert b.apply(b"DNQ" + M.dg_query(qy)[3:-1]) is None          # one letter short
    assert b.cnt["bad_datagrams"] == 1


def test_generated_tables():
    for s in ("dn_font.py", "dn_screen.py"):
        assert subprocess.run([sys.executable, os.path.join(ROOT, "gfx", s), "--check"]).returncode == 0, s

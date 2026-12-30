"""Tests of the solver core (rtl/sat_core.sv) under Verilator against the reference model.

    python3 -m pytest -q sat/dv/test_core.py        (make -C sat test)

Every problem is compared with model/sat_model.py event for event (decisions, conflicts, learnt
clauses with their LBD and backjump level, restarts, reductions, stamp renumbering), then the
answer, statistics, model (all variables) and DRAT proof bytes. Independently of the model: SAT
models satisfy every clause, the reference solver (CaDiCaL via pysat, or picosat) agrees on
SAT/UNSAT, and UNSAT proofs pass a forward RUP check (model/sat_model.py check_drup, which shares
no code with the solver).
"""
import os
import random
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "model"))
import satsim as S        # noqa: E402
import sat_model as M     # noqa: E402
import puzzles as Z       # noqa: E402


def check_all(name, size, probs, ce=0, bp=0, ref=True, drup_max=4000):
    outs = S.run(name, size, probs, ce=ce, bp=bp)
    res = []
    for p, o in zip(probs, outs):
        s = S.compare(p, o, size)
        if s.result == M.SAT:
            assert M.satisfies(p.cls, o["model"]), p.name
        if ref and s.result in (M.SAT, M.UNSAT):
            assert (s.result == M.SAT) == M.ref_solve(p.nv, p.cls), p.name
        if s.result == M.UNSAT and p.proof and o["stats"]["conflicts"] <= drup_max:
            assert M.check_drup(p.nv, p.cls, o["proof"]), p.name
        res.append((s, o))
    return res


def test_random_3sat_small():
    """200 random 3-SAT problems near the threshold (20..69 variables), small memories so the
    learnt clauses are reduced often; the solver's clock enable and the proof sink stall at random"""
    probs = []
    for seed in range(200):
        nv = 20 + seed % 50
        probs.append(S.Prob(nv, M.random_ksat(nv, int(nv * 4.26), seed=1000 + seed), maxl=20 + seed % 40,
                            name="r%d" % seed))
    res = check_all("rand3", "small", probs, ce=3, bp=3)
    kinds = {e[0] for s, _ in res for e in s.trace}
    assert {"D", "K", "L", "S", "G"} <= kinds
    assert sum(s.result == M.UNSAT for s, _ in res) > 40


def test_random_ksat_mixed():
    """2-SAT, 4-SAT and 5-SAT, long and short clauses, some unit clauses mixed in"""
    probs = []
    r = random.Random(7)
    for seed in range(60):
        k = [2, 4, 5][seed % 3]
        nv = r.randrange(10, 60) if k == 2 else r.randrange(10, 24)
        ratio = {2: 1.0, 4: 9.9, 5: 21.0}[k]
        cls = M.random_ksat(nv, int(nv * ratio), k=k, seed=seed)
        cls += [[r.choice([-1, 1]) * r.randrange(1, nv + 1)] for _ in range(r.randrange(0, 3))]
        # near the threshold some 4/5-SAT ones take long with 50 learnt clauses: a conflict
        # limit keeps the test short (UNKNOWN answers are compared like the rest)
        probs.append(S.Prob(nv, cls, maxl=50, limit=3000, name="k%d_%d" % (k, seed)))
    check_all("ksat", "small", probs)


def test_sudoku_board_size():
    """every built-in Sudoku at the board's memory sizes"""
    probs = [S.Prob(*Z.sudoku(g), name=k) for k, g in Z.SUDOKUS.items()]
    for p, (s, o) in zip(probs, check_all("sudoku", "board", probs, drup_max=0)):
        if s.result == M.SAT:
            assert Z.sudoku_ok(Z.SUDOKUS[p.name], Z.sudoku_decode(o["model"])), p.name


def test_benchmarks_board_size():
    """structured problems: pigeonhole (UNSAT, hard for resolution), adder and multiplier
    equivalence miters (UNSAT), factoring (SAT and prime = UNSAT), N-queens, graph colouring,
    random 3-SAT with 100 variables"""
    r = random.Random(3)
    edges = [(a, b) for a in range(30) for b in range(a + 1, 30) if r.random() < 0.2]
    probs = [S.Prob(*Z.pigeonhole(5), name="php5"), S.Prob(*Z.pigeonhole(6), name="php6"),
             S.Prob(*Z.adder_miter(8), name="add8"), S.Prob(*Z.mult_commute(4), name="mc4"),
             S.Prob(*Z.factor(143, 4), name="f143"), S.Prob(*Z.factor(251, 8), name="f251"),
             S.Prob(*Z.queens(8), name="q8"), S.Prob(*Z.queens(12), name="q12"),
             S.Prob(*Z.coloring(30, edges, 4), name="col4"), S.Prob(*Z.coloring(30, edges, 3), name="col3"),
             S.Prob(100, M.random_ksat(100, 426, seed=100), name="uf100"),
             S.Prob(100, M.random_ksat(100, 426, seed=101), name="uf100b")]
    check_all("bench", "board", probs)


def test_reduce_memory_and_renumber():
    """small memories and a 10-bit stamp: the stamps run out and are renumbered (N events),
    reductions that find the memories nearly full drop glue clauses too, and a problem whose
    original clauses leave no room answers MEMORY (4) at once"""
    probs = [S.Prob(*Z.pigeonhole(6), maxl=400, name="php6_small"),
             S.Prob(*Z.adder_miter(6), maxl=1000, name="add6_tight"),
             S.Prob(60, M.random_ksat(60, 255, seed=60), maxl=1000, name="r60_tight")]
    # originals that fill the literal memory: no room for a learnt clause
    nv = 200
    big = [[v, -(v % nv + 1) if v % nv + 1 != v else v + 1, (v * 7) % nv + 1, (v * 13) % nv + 1, (v * 17) % nv + 1]
           for v in range(1, 450)]
    big = [list(dict.fromkeys(c)) for c in big]
    probs.append(S.Prob(nv, big, name="full"))
    # originals that leave exactly nv free literal slots: room at the start, none after the first
    # learnt clause. Tight reductions must still drop a lone learnt clause (they used to keep it
    # and repeat forever, deaf to the conflict limit and to stop). Then the memories fill again
    # at once: full again fewer than UNIT conflicts after the last time answers MEMORY (it used
    # to churn, a reduction per conflict, until the limit)
    nv, php = Z.pigeonhole(5)
    used = sum(len(c) - 2 for c in php if len(c) > 2)
    pad, target = [], (1 << S.SIZES["small"]["AW"]) - nv
    while target - used >= nv - 1:
        pad.append(list(range(1, nv + 1)))
        used += nv - 2
    if target > used:
        pad.append(list(range(1, target - used + 3)))
    probs.append(S.Prob(nv, php + pad, limit=300, name="full_after_learn"))
    res = check_all("reduce", "small", probs)
    tr = [e[0] for s, _ in res for e in s.trace]
    assert "N" in tr and "G" in tr
    assert res[3][0].result in (M.UNK_MEM, M.ERR_LOAD)
    assert res[4][0].result == M.UNK_MEM and res[4][1]["stats"]["reduces"] <= 2
    # php6_small reduces with full memories hundreds of times and still finishes (UNSAT)
    assert res[0][0].result == M.UNSAT and res[0][1]["stats"]["reduces"] > 100


def test_load_edge_cases():
    """duplicate literals (dropped), tautologies (clause dropped), the empty clause (UNSAT, proof
    'a 0'), contradicting units (UNSAT), a unit already true, invalid literals (var 0 or > nv:
    load error 6), too many clauses / literals for the memories (load error), one variable"""
    nv = 6
    probs = [
        S.Prob(nv, [[1, 1, 2, 1], [2, -2, 3], [-1, -1], [3, 4, 3, -5, 4]], name="dups"),
        S.Prob(nv, [[1, 2], [], [3]], name="empty"),
        S.Prob(nv, [[1], [2, 3], [-1]], name="units_unsat"),
        S.Prob(nv, [[1], [1], [1, 2], [-2, 3]], name="units_true"),
        S.Prob(nv, [], raw=[[2, 4], [0, 4]], name="var0"),
        S.Prob(nv, [], raw=[[2, 4], [2 * 7]], name="var_too_big"),
        S.Prob(1, [[1]], name="one_var"),
        S.Prob(1, [[1], [-1]], name="one_var_unsat"),
        S.Prob(nv, [[x for x in range(1, 7)] + [-x for x in range(1, 7)]], name="taut_long"),
    ]
    probs[4].cls = probs[5].cls = None
    # clause memory overflow (2^10 - 1 clauses in "small") and literal memory overflow (2^11)
    many = [[1 + i % 200, 1 + (i * 7 + 1) % 200] for i in range(1100)]
    many = [c for c in many if c[0] != c[1]]
    probs.append(S.Prob(200, many, name="too_many_clauses"))
    long_cls = [[v for v in range(1, 201)] for _ in range(12)]
    probs.append(S.Prob(200, long_cls, name="too_many_lits"))
    outs = S.run("load", "small", probs)
    for p, o in zip(probs, outs):
        S.compare(p, o, "small")
    want = [M.SAT, M.UNSAT, M.UNSAT, M.SAT, M.ERR_LOAD, M.ERR_LOAD, M.SAT, M.UNSAT, M.SAT, M.ERR_LOAD, M.ERR_LOAD]
    assert [o["result"] for o in outs] == want
    assert outs[1]["proof"] == bytes([0x61, 0])


def test_limits_and_stop():
    """a conflict limit and a stop request answer UNKNOWN (3) at the same point as the model"""
    php = Z.pigeonhole(6)
    probs = [S.Prob(*php, limit=37, name="lim37"), S.Prob(*php, limit=100, name="lim100"),
             S.Prob(*php, stop_at=50, name="stop50"), S.Prob(*php, stop_at=1, name="stop1")]
    outs = S.run("limits", "board", probs)
    for p, o in zip(probs, outs):
        S.compare(p, o, "board")
        assert o["result"] == M.UNK_LIMIT

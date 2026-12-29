"""Checks of the reference models before any RTL is involved.

    python3 -m pytest -q chesshw/dv/test_model.py        (make -C chesshw model)

1. The Python model's move generator against python-chess, an independent implementation:
   the same set of legal moves (UCI strings) in thousands of positions from random games,
   and perft numbers of standard test positions.
2. ch_fast.c against the Python model: the same pseudo-legal move order, legal flags,
   evaluation, perft and complete search results (move, score, depth, nodes) on random
   positions, with and without node limits.
"""
import os
import random
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "model"))
import ch_model as M      # noqa: E402
from positions import PERFT, random_fens, fast   # noqa: E402

chess = pytest.importorskip("chess")


def test_perft_python_model():
    for fen, want in PERFT:
        p = M.from_fen(fen)
        for d, n in enumerate(want[:3]):
            assert M.perft(p, d + 1) == n, (fen, d + 1)


def test_legal_moves_vs_python_chess():
    n = 0
    for fen in random_fens(3000, seed=11):
        b = chess.Board(fen)
        want = sorted(m.uci() for m in b.legal_moves)
        p = M.from_fen(fen)
        got = sorted(M.uci_str(p, m) for m in M.legal_moves(p))
        assert got == want, fen
        assert M.in_check(p, p.stm) == b.is_check(), fen
        n += 1
    assert n == 3000


def test_perft_fast_model():
    f = fast()
    for fen, want in PERFT:
        for d, n in enumerate(want):
            assert f.perft(fen, d + 1) == n, (fen, d + 1)


def test_fast_equals_python_moves_eval():
    f = fast()
    for fen in random_fens(1500, seed=12):
        p = M.from_fen(fen)
        mine = []
        for m in M.gen_moves(p):
            mine.append(M.uci_str(p, m) + ("" if M.legal_after(M.make(p, m)) else "x"))
        assert f.moves(fen) == mine, fen
        assert f.eval(fen) == M.evaluate(p), fen


@pytest.mark.parametrize("seed,depth,limit", [(13, 2, 0), (14, 3, 0), (15, 4, 3000), (16, 9, 700)])
def test_fast_equals_python_search(seed, depth, limit):
    f = fast()
    for fen in random_fens(60 if depth < 4 else 30, seed=seed):
        r = M.search(M.from_fen(fen), max_depth=depth, node_limit=limit)
        want = (M.uci_str(M.from_fen(fen), r["move"]), r["score"], r["depth"], r["nodes"])
        assert f.search(fen, depth, limit) == want, fen

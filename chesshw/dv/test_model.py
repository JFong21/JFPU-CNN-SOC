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
from positions import PERFT, random_fens, shuffle_games, fast   # noqa: E402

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


@pytest.mark.parametrize("seed,depth,limit", [(17, 3, 0), (18, 5, 4000)])
def test_fast_equals_python_draws(seed, depth, limit):
    """searches with a game history: repetitions, fifty-move rule, dead positions"""
    f = fast()
    for fen, hist in shuffle_games(60, seed=seed):
        r = M.search(M.from_fen(fen), max_depth=depth, node_limit=limit, hist=[M.from_fen(h) for h in hist])
        want = (M.uci_str(M.from_fen(fen), r["move"]), r["score"], r["depth"], r["nodes"])
        assert f.search(fen, depth, limit, hist) == want, (fen, hist)


def test_dead_position_vs_python_chess():
    """every dead position of the model is insufficient material for python-chess"""
    rng = random.Random(19)
    for _ in range(3000):
        b = chess.Board(None)
        sq = rng.sample(range(64), 6)
        b.set_piece_at(sq[0], chess.Piece(chess.KING, chess.WHITE))
        b.set_piece_at(sq[1], chess.Piece(chess.KING, chess.BLACK))
        for s in sq[2:2 + rng.randint(0, 4)]:
            b.set_piece_at(s, chess.Piece(rng.choice([chess.KNIGHT, chess.BISHOP, chess.BISHOP, chess.ROOK, chess.PAWN]),
                                          rng.choice([chess.WHITE, chess.BLACK])))
        p = M.from_fen(b.fen())
        if M.dead_position(p):
            assert b.is_insufficient_material(), b.fen()


def test_draw_rules_in_search():
    """the search sees a repetition with the game before the root, the fifty-move rule and a
    dead position, in both models"""
    f = fast()
    # KB vs K: a dead position after any move -> 0
    assert M.search(M.from_fen("8/8/8/4k3/8/8/2B5/4K3 w - - 0 1"), 3)["score"] == 0
    # fifty-move rule: with the clock at 99 every move but a capture or pawn move draws
    assert M.search(M.from_fen("7k/8/8/8/8/8/8/R6K w - - 99 1"), 3)["score"] == 0
    assert M.search(M.from_fen("7k/8/8/8/8/8/8/R6K w - - 0 1"), 3)["score"] > 300
    # ... but a mate on the hundredth halfmove stands (FIDE 9.3): Rd8# with the clock at 99
    mate = "6k1/5ppp/8/8/8/8/5PPP/3R2K1 w - - 99 1"
    r = M.search(M.from_fen(mate), 3)
    assert r["score"] == M.MATE - 1 and M.uci_str(M.from_fen(mate), r["move"]) == "d1d8"
    assert f.search(mate, 3, 0) == ("d1d8", r["score"], r["depth"], r["nodes"])
    # a check on that move that isn't mate is still the fifty-move draw
    assert M.search(M.from_fen("6k1/8/8/8/8/8/8/3R2K1 w - - 99 1"), 3)["score"] == 0
    # repetition: white, a queen for a rook down, has played Kh2 Qc5 Kh1 Qc4; Kh2 again repeats
    p = M.from_fen("7k/8/8/8/2q5/8/8/R6K w - - 0 1")
    game = [p]
    for m in ((7, 15, 0), (26, 34, 0), (15, 7, 0), (34, 26, 0)):
        game.append(M.make(game[-1], m))
    root, hist = game[-1], game[:-1]
    assert root.hm == 4 and root.key() == p.key()
    lost = M.search(root, 4)
    assert lost["score"] < -300
    r = M.search(root, 4, hist=hist)
    assert r["score"] == 0 and r["move"] == (7, 15, 0)
    want = (M.uci_str(root, r["move"]), r["score"], r["depth"], r["nodes"])
    assert f.search(M.to_fen(root), 4, 0, [M.to_fen(q) for q in hist]) == want

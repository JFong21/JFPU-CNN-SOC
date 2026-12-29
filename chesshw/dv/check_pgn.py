#!/usr/bin/env python3
"""Replay a PGN written by host/ch_match.py and check every move the engine side played
against the model searching the same position to the same node limit.

    python3 chesshw/dv/check_pgn.py games.pgn --name "JFPU-Chess" --nodes 5000

Used on the games played through the board simulation (make pty): they must be the
model's moves exactly, which is also why model-played games stand for the board's.
"""
import argparse
import os
import sys

import chess.pgn

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from positions import fast            # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pgn")
    ap.add_argument("--name", default="JFPU-Chess")
    ap.add_argument("--nodes", type=int, required=True)
    ap.add_argument("--skip", type=int, default=4, help="opening plies played from the book")
    a = ap.parse_args()
    n = bad = 0
    with open(a.pgn) as fh:
        while (g := chess.pgn.read_game(fh)) is not None:
            side = chess.WHITE if g.headers["White"].startswith(a.name) else chess.BLACK
            b = g.board()
            for k, mv in enumerate(g.mainline_moves()):
                if k >= a.skip and b.turn == side:
                    want = fast().search(b.fen(), 48, a.nodes)[0]
                    n += 1
                    if want != mv.uci():
                        bad += 1
                        print("round %s ply %d: played %s, model %s  (%s)" % (g.headers["Round"], k + 1, mv.uci(), want, b.fen()))
                b.push(mv)
    print("%d engine moves checked, %d differ from the model" % (n, bad))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()

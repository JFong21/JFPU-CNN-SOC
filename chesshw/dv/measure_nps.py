#!/usr/bin/env python3
"""Measure the engine's search speed (nodes per clock) in the RTL simulation.

    python3 chesshw/dv/measure_nps.py [--nodes 20000] [--clk 100e6]   (make -C chesshw nps)

Positions: the 16 opening lines the match script uses, each followed by a few moves of the
model's own play, so they are real middle-game positions rather than random ones. Each is
searched (iterative deepening, node limit) by the RTL engine; the answer is checked against
the model (same move, score, nodes), and the clock cycles are added up. Nodes per second at
the board clock = nodes / cycles * clk.
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "host"))
from positions import fast, M                       # noqa: E402
from test_engine import req, run_rtl, uci           # noqa: E402
from ch_match import OPENINGS                       # noqa: E402


def positions(extra=6):
    out = []
    for line in OPENINGS:
        p = M.from_fen(M.START_FEN)
        for u in line.split():
            p = M.make(p, M.parse_uci(p, u))
        fen = M.to_fen(p)
        for k in range(extra):                      # a few moves of the model's own play
            mv = fast().search(fen, 64, 3000)[0]
            if mv == "0000":
                break
            p = M.from_fen(fen)
            p = M.make(p, M.parse_uci(p, mv))
            fen = M.to_fen(p)
            if k % 2 == 1:
                out.append(fen)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--nodes", type=int, default=20000)
    ap.add_argument("--clk", type=float, default=100e6)
    a = ap.parse_args()
    fens = positions()
    outs = run_rtl("nps", [req(f, 0, 48, a.nodes) for f in fens])
    tn = tc = 0
    for fen, o in zip(fens, outs):
        r = o["res"]
        got = (uci(fen, r["mv_v"], r["move"]), r["score"], r["depth"], r["nodes"])
        assert got == fast().search(fen, 48, a.nodes), fen
        tn += r["nodes"]
        tc += r["cycles"]
    print("positions %d  nodes %d  cycles %d  cycles/node %.2f  nodes/s at %.0f MHz: %.0f"
          % (len(fens), tn, tc, tc / tn, a.clk / 1e6, tn / tc * a.clk))


if __name__ == "__main__":
    main()

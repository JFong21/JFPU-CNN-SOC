#!/usr/bin/env python3
"""Clock cycles of the solver core (board sizes) on the Sudokus and benchmarks, next to the time
CaDiCaL takes on this PC for the same CNF.  python3 sat/dv/perf.py  -> table on stdout, perf.txt

The core's numbers are simulated clocks (exact); seconds assume the board's 100 MHz.
"""
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "model"))
import satsim as S        # noqa: E402
import sat_model as M     # noqa: E402
import puzzles as Z       # noqa: E402


def cadical_time(nv, cls, reps=5):
    try:
        from pysat.solvers import Solver
    except ImportError:
        return None
    best = 1e9
    for _ in range(reps):
        t0 = time.perf_counter()
        with Solver(name="cadical153", bootstrap_with=cls) as s:
            s.solve()
        best = min(best, time.perf_counter() - t0)
    return best


def main():
    probs = [S.Prob(*Z.sudoku(g), proof=False, name="sudoku " + k) for k, g in Z.SUDOKUS.items()]
    probs += [S.Prob(*Z.pigeonhole(6), proof=False, name="pigeonhole 7 in 6"),
              S.Prob(*Z.adder_miter(8), proof=False, name="8-bit adder miter"),
              S.Prob(*Z.mult_commute(5), proof=False, name="5-bit a*b = b*a"),
              S.Prob(*Z.factor(251, 8), proof=False, name="factor 251 (prime)"),
              S.Prob(*Z.queens(12), proof=False, name="12 queens"),
              S.Prob(100, M.random_ksat(100, 426, seed=100), proof=False, name="random 3-SAT 100 vars")]
    outs = S.run("perf", "board", probs)
    rows = []
    hdr = "%-24s %-6s %8s %8s %9s %11s %9s %8s %10s" % (
        "problem", "result", "conflict", "decision", "props", "clocks", "ms@100MHz", "clk/prop", "CaDiCaL ms")
    rows.append(hdr)
    for p, o in zip(probs, outs):
        st, cyc = o["stats"], o["cycles"]
        t = cadical_time(p.nv, p.cls)
        rows.append("%-24s %-6s %8d %8d %9d %11d %9.2f %8.1f %10s" % (
            p.name, {1: "SAT", 2: "UNSAT"}.get(o["result"], str(o["result"])), st["conflicts"], st["decisions"],
            st["props"], cyc, cyc / 1e5, cyc / max(1, st["props"]), "%.2f" % (t * 1e3) if t else "-"))
    txt = "\n".join(rows)
    print(txt)
    open(os.path.join(HERE, "build", "perf.txt"), "w").write(txt + "\n")


if __name__ == "__main__":
    main()

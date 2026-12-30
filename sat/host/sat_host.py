#!/usr/bin/env python3
"""Solve a CNF or a Sudoku on the board (or on the reference model) and check the answer.

    python3 sat/host/sat_host.py problem.cnf --port COM6          # DIMACS file on the board
    python3 sat/host/sat_host.py problem.cnf --model              # same, on the Python model
    python3 sat/host/sat_host.py --sudoku 4.....8.5.3.......... --port COM6
    python3 sat/host/sat_host.py --sudoku golden --port COM6      # a built-in puzzle by name
    options: --proof out.drat (binary DRAT proof of UNSAT, checked here with a RUP checker)
             --limit N (conflicts, 0 = none)  --maxl N (learnt clauses before a reduction)
             --ref (compare SAT/UNSAT with CaDiCaL from python-sat)  --show (VGA shows the grid)

Every SAT answer is checked against the clauses here; an UNSAT answer with --proof is checked
with the proof. The board speaks rtl/sat_link.sv at 1 Mbaud (host/sat_proto.py); --port needs
pyserial. The board must not be busy with a local solve when the command arrives.
"""
import argparse
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import sat_proto as sp          # noqa: E402
import sat_model as sm          # noqa: E402
import puzzles                  # noqa: E402


def on_board(port, payload, timeout, baud=1_000_000):
    """send the command bytes, read until one 'R' answer is complete"""
    import serial
    with serial.Serial(port, baud, timeout=0.05) as ser:
        ser.reset_input_buffer()
        ser.write(payload)
        data, t0, last_p, shown = bytearray(), time.time(), time.time(), 0
        while time.time() - t0 < timeout:
            data += ser.read(65536)
            prog = []
            ans = sp.parse_stream(bytes(data), prog)
            if ans:
                return ans[0]
            for p in prog[shown:]:
                print("  ... %d conflicts, %d decisions" % (p["conflicts"], p["decisions"]), file=sys.stderr)
            shown = len(prog)
            if time.time() - last_p > 2:            # ask for progress every 2 s
                ser.write(sp.QUERY)
                last_p = time.time()
        ser.write(sp.STOP)
        time.sleep(0.2)
        data += ser.read(65536)
        ans = sp.parse_stream(bytes(data))
        if not ans:
            raise TimeoutError("no answer from the board")
        return ans[0]


def on_model(nv, cls, limit, maxl, proof):
    s = sm.solve_cnf(nv, cls, limit=limit, maxlearnt=maxl, proof=proof)
    a = dict(result=s.result, **{k: s.stats[k] for k in ("conflicts", "decisions", "props", "restarts", "reduces")})
    a["cycles"] = None
    a["nv"] = nv
    if s.result == sm.SAT:
        a["model"] = s.model()
    a["proof"] = bytes(s.proof) if proof else b""
    return a


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("cnf", nargs="?", help="DIMACS CNF file")
    ap.add_argument("--sudoku", help="81 digits/dots, or a puzzle name: " + ", ".join(puzzles.SUDOKUS))
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--port", help="serial port of the board")
    g.add_argument("--model", action="store_true", help="run the Python reference model instead")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--maxl", type=int, default=2000)
    ap.add_argument("--proof", help="write the DRAT proof here (and check it)")
    ap.add_argument("--ref", action="store_true", help="also solve with CaDiCaL and compare")
    ap.add_argument("--show", action="store_true", help="board VGA shows the Sudoku grid")
    ap.add_argument("--timeout", type=float, default=600)
    a = ap.parse_args(argv)

    grid = None
    if a.sudoku:
        grid = puzzles.SUDOKUS.get(a.sudoku, a.sudoku)
        nv, cls = puzzles.sudoku(grid)
    elif a.cnf:
        nv, cls = sm.read_dimacs(open(a.cnf).read())
    else:
        ap.error("give a CNF file or --sudoku")

    proof = bool(a.proof)
    t0 = time.time()
    if a.model:
        ans = on_model(nv, cls, a.limit, a.maxl, proof)
    elif grid is not None:          # the board encodes the Sudoku itself
        ans = on_board(a.port, sp.grid_cmd(grid) + sp.sudoku_cmd(a.limit, proof), a.timeout)
    else:
        ans = on_board(a.port, sp.load_cmd(nv, cls) + sp.solve_cmd(a.limit, a.maxl, proof, a.show), a.timeout)
    wall = time.time() - t0

    res = ans["result"]
    name = sp.RESULTS.get(res, str(res))
    print("s %s" % {"SAT": "SATISFIABLE", "UNSAT": "UNSATISFIABLE"}.get(name, "UNKNOWN (%s)" % name))
    cyc = ans.get("cycles")
    print("c conflicts %d decisions %d propagations %d restarts %d reductions %d%s, %.2f s on the PC side"
          % (ans["conflicts"], ans["decisions"], ans["props"], ans["restarts"], ans["reduces"],
             (", %d clocks = %.3f ms at 100 MHz" % (cyc, cyc / 1e5)) if cyc else "", wall))
    ok = True
    if res == sm.SAT:
        m = ans["model"]
        good = sm.satisfies(cls, m)
        print("c model %s every clause" % ("satisfies" if good else "DOES NOT SATISFY"))
        ok &= good
        if grid is not None:
            sol = puzzles.sudoku_decode(m)
            for r in range(9):
                print("c   " + " ".join(str(sol[9 * r + c]) for c in range(9)))
        else:
            print("v " + " ".join(str(v if m[v] else -v) for v in range(1, nv + 1)) + " 0")
    if proof:
        open(a.proof, "wb").write(ans["proof"])
        if res == sm.UNSAT:
            good = sm.check_drup(nv, cls, ans["proof"])
            print("c proof (%d bytes) %s" % (len(ans["proof"]), "checks" if good else "DOES NOT CHECK"))
            ok &= good
    if a.ref and res in (sm.SAT, sm.UNSAT):
        want = sm.ref_solve(nv, cls)
        agree = (res == sm.SAT) == bool(want)
        print("c reference solver %s" % ("agrees" if agree else "DISAGREES"))
        ok &= agree
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

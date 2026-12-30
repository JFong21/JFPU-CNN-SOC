"""The whole board top in simulation on its pins (dv/tb/sat_board_tb.sv): a PC on the UART, a
keyboard on PS/2, buttons, and the VGA picture.

    python3 -m pytest -q sat/dv/test_board.py            (make -C sat board)

Checks: CNFs loaded over the UART get the model's answer, statistics, model and proof bytes, and
UNSAT proofs check; the board's own Sudoku encoder ('G' grid + 'Y') solves like the PC encoding;
keyboard entry + Enter; built-in grids by button; stop; progress packets; bad input; the VGA frame.
"""
import os
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "model"))
sys.path.insert(0, os.path.join(ROOT, "host"))
import satsim as S        # noqa: E402
import sat_model as M     # noqa: E402
import puzzles as Z       # noqa: E402
import sat_proto as P     # noqa: E402

BUILD = S.BUILD
SRCS = [os.path.join(ROOT, "rtl", l.strip()) for l in open(os.path.join(ROOT, "rtl", "board.f")) if l.strip()] + [
    os.path.join(REPO, "chesshw", "rtl", "ch_uart.sv"), os.path.join(REPO, "synth", "rtl", "sy_ps2.sv"),
    os.path.join(ROOT, "board", "nexys_a7_sat_top.sv"), os.path.join(HERE, "tb", "sat_board_tb.sv")]


def build():
    obj = os.path.join(BUILD, "obj_board")
    exe = os.path.join(obj, "Vsat_board_tb")
    deps = SRCS + [os.path.join(ROOT, "rtl", "sat_puzzles.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
        return exe
    os.makedirs(obj, exist_ok=True)
    cmd = ["verilator", "--binary", "--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "-I" + os.path.join(ROOT, "rtl"),
           "-I" + os.path.join(REPO, "chesshw", "rtl"), "--top-module", "sat_board_tb", "--Mdir", obj,
           "-o", "Vsat_board_tb"] + SRCS
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def run(name, script, timeout=3600):
    exe = build()
    d = os.path.join(BUILD, "board_" + name)
    os.makedirs(d, exist_ok=True)
    fin, fout = os.path.join(d, "in.txt"), os.path.join(d, "out.txt")
    open(fin, "w").write("\n".join(script) + "\n")
    r = subprocess.run([exe, "+in=" + fin, "+out=" + fout], cwd=d, capture_output=True, text=True, timeout=timeout)
    assert "DONE" in r.stdout, r.stdout[-3000:] + r.stderr[-3000:]
    return bytes.fromhex(open(fout).read().replace("\n", "")), d


def U(data):
    return "U " + data.hex()


def check_answer(p, ans, size="board"):
    """a parsed 'R' answer against the model (same config as the board)"""
    s = S.model_of(p, size)
    assert ans["result"] == s.result, (p.name, ans["result"], s.result)
    for k in ("conflicts", "decisions", "props", "restarts", "reduces"):
        assert ans[k] == s.stats[k], (p.name, k, ans[k], s.stats[k])
    if s.result == M.SAT:
        assert ans["model"][1:] == s.model()[1:], p.name
        assert M.satisfies(p.cls, ans["model"]), p.name
    if p.proof:
        assert ans["proof"] == bytes(s.proof), p.name
    return s


def test_cnf_over_uart():
    """CNFs over the UART, answers == model; proofs (backpressured by the UART) == model; UNSAT
    proofs check with the independent RUP checker, answers agree with the reference solver"""
    probs = [S.Prob(3, [[1, 2], [-1, 2], [-2, 3], [-3, -1]], name="tiny"),
             S.Prob(20, M.random_ksat(20, 91, seed=5), name="r20"),
             S.Prob(*Z.pigeonhole(4), name="php4"),
             S.Prob(*Z.adder_miter(4), name="add4"),
             S.Prob(40, M.random_ksat(40, 170, seed=7), proof=False, name="r40"),
             S.Prob(*Z.queens(6), name="q6")]
    script = []
    for p in probs:
        script += [U(P.load_cmd(p.nv, p.cls)), U(P.solve_cmd(p.limit, p.maxl, p.proof)), "A"]
    data, _ = run("cnf", script)
    answers = P.parse_stream(data)
    assert len(answers) == len(probs)
    for p, a in zip(probs, answers):
        s = check_answer(p, a)
        assert (s.result == M.SAT) == M.ref_solve(p.nv, p.cls)
        if s.result == M.UNSAT and p.proof:
            assert M.check_drup(p.nv, p.cls, a["proof"]), p.name

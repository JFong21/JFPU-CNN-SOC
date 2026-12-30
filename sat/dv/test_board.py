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


def grid_digits(g):
    return [0 if ch in ".0" else int(ch) for ch in g if ch in ".0123456789"]


def test_sudoku_on_board():
    """'G' grid + 'Y': the board's own encoder (sat_sudoku) gives the solver the same CNF as
    model/puzzles.py: same answer, statistics and proof as the model on that CNF"""
    names = ["hard", "inkala", "17clue", "contradiction"]
    script = []
    for nm in names:
        script += [U(P.grid_cmd(Z.SUDOKUS[nm])), U(P.sudoku_cmd(0, proof=(nm == "contradiction"))), "A"]
    data, _ = run("sudoku", script)
    answers = P.parse_stream(data)
    assert len(answers) == len(names)
    for nm, a in zip(names, answers):
        p = S.Prob(*Z.sudoku(Z.SUDOKUS[nm]), proof=(nm == "contradiction"), name=nm)
        check_answer(p, a)
        if a["result"] == M.SAT:
            assert Z.sudoku_ok(Z.SUDOKUS[nm], Z.sudoku_decode(a["model"]))


KEY = {d: c for d, c in zip(range(10), ["45", "16", "1e", "26", "25", "2e", "36", "3d", "3e", "46"])}


def keys(codes):
    out = []
    for c in codes:
        ext = c.startswith("e0")
        b = c[2:] if ext else c
        out += (["K e0"] if ext else []) + ["K " + b] + (["K e0"] if ext else []) + ["K f0", "K " + b]
    return out


def test_keyboard_and_buttons(tmp_path):
    """F1 clears the grid; a puzzle typed on the keyboard (digits, arrows) and Enter: solved
    (answer packet == model of the typed grid); the VGA frame shows the solved grid. BTNL loads
    built-in grid SW[2:0] (golden), BTNC solves it; Esc stops a slowed-down solve (UNKNOWN)."""
    # type the first two rows of 'escargot' and a cell further down with arrows
    g = [0] * 81
    seq = ["05"]                                   # F1: clear
    row0 = grid_digits(Z.SUDOKUS["escargot"])[:18]
    for i, d in enumerate(row0):
        g[i] = d
        seq.append(KEY[d] if d else "29")          # Space clears
        seq.append("e074")                         # right arrow
    # cursor is now at cell 18; move down 2 rows (cell 36) and type 7
    seq += ["e072", "e072", KEY[7], "5a"]          # down, down, 7, Enter
    g[36] = 7
    frame = str(tmp_path / "kb.ppm")
    script = keys(seq) + ["A", "F " + frame,
                          "S 0004", "B l", "B c", "A",                       # golden by button
                          "S 1004", "B c", "W 3000000", "K 76", "A"]         # slowed, Esc
    data, _ = run("keys", script)
    answers = P.parse_stream(data)
    assert len(answers) == 3
    p = S.Prob(*Z.sudoku(g), proof=False, name="typed")
    check_answer(p, answers[0])
    p = S.Prob(*Z.sudoku(Z.SUDOKUS["golden"]), proof=False, name="golden")
    check_answer(p, answers[1])
    assert answers[2]["result"] == M.UNK_LIMIT
    # the frame: every cell's digit drawn where expected (white givens, green solved)
    from vga_read import read_ppm, sudoku_digits
    img = read_ppm(frame)
    sol = Z.sudoku_decode(answers[0]["model"])
    digs, colours = sudoku_digits(img)
    assert digs == sol
    assert all(colours[i] == ("given" if g[i] else "solved") for i in range(81))
    # the text panel: result and counters of that solve, in decimal
    from vga_read import text_line
    a = answers[0]
    assert text_line(img, 4) == "SAT"
    assert text_line(img, 8) == str(a["conflicts"]) and text_line(img, 11) == str(a["decisions"])
    assert text_line(img, 14) == str(a["props"]) and text_line(img, 17) == str(a["cycles"])
    assert text_line(img, 20) == "729"


def test_progress_stop_and_errors():
    """'Q' answers a progress packet while solving; 'X' stops (UNKNOWN); a conflict limit gives
    UNKNOWN once that many conflicts are reached (as the model); a bad literal, too many variables and a solve
    without a load give 6 (load error); the empty clause gives UNSAT."""
    php = S.Prob(*Z.pigeonhole(6), proof=False, name="php6")
    script = [U(P.load_cmd(php.nv, php.cls)), U(P.solve_cmd()), "W 200000", U(P.QUERY), "W 100000",
              U(P.STOP), "A",
              U(P.load_cmd(php.nv, php.cls)), U(P.solve_cmd(limit=100)), "A",
              U(P.load_cmd(3, [[1, 2], [4]])), U(P.solve_cmd()), "A",
              U(P.load_cmd(5000, [[1]])), U(P.solve_cmd()), "A",
              U(P.solve_cmd()), "A",
              U(P.load_cmd(3, [[1], []])), U(P.solve_cmd(proof=True)), "A"]
    data, _ = run("errors", script)
    prog = []
    answers = P.parse_stream(data, prog)
    assert len(answers) == 6 and len(prog) == 1
    assert prog[0]["result"] == 0 and 0 < prog[0]["conflicts"] <= answers[0]["conflicts"]
    assert answers[0]["result"] == M.UNK_LIMIT
    s = S.model_of(S.Prob(php.nv, php.cls, limit=100), "board")
    # the limit is checked at decisions, and conflicts can come in a row: >= 100, == the model
    assert answers[1]["result"] == M.UNK_LIMIT and answers[1]["conflicts"] == s.stats["conflicts"] >= 100
    assert [a["result"] for a in answers[2:5]] == [M.ERR_LOAD] * 3
    assert answers[5]["result"] == M.UNSAT and answers[5]["proof"] == bytes([0x61, 0])


def test_board_solve_during_upload():
    """the board's own solve (BTNC) pressed while the PC is uploading a CNF is ignored: it used to
    take the solver from under the upload and freeze the link until reset. Then the PC's 'L'
    and 'S' sent while the board's encoder is loading the solver wait in the receive buffer
    (they used to start the solver on a half-loaded Sudoku, another freeze); the 'L' ends the
    board's solve ('C', no answer for it) and the PC's CNF gets its answer. A press in the gap
    between an 'L' and its 'S' is ignored too (act stays up 2^15 clocks after the last byte)."""
    p1 = S.Prob(40, M.random_ksat(40, 170, seed=11), proof=False, name="r40")
    p2 = S.Prob(*Z.pigeonhole(4), name="php4")
    script = ["Z 20000 c", U(P.load_cmd(p1.nv, p1.cls)), U(P.solve_cmd(p1.limit, p1.maxl, p1.proof)), "A",
              "B c", U(P.load_cmd(p2.nv, p2.cls)), U(P.solve_cmd(p2.limit, p2.maxl, p2.proof)), "A",
              # a press in the gap between an 'L' and its 'S' (before the S's first byte is in)
              U(P.load_cmd(p1.nv, p1.cls)), "Z 300 c", U(P.solve_cmd(p1.limit, p1.maxl, p1.proof)), "A"]
    data, _ = run("upload_race", script)
    cancels = []
    answers = P.parse_stream(data, cancels=cancels)
    assert len(answers) == 3 and cancels == [1]
    check_answer(p1, answers[0])
    check_answer(p2, answers[1])
    assert M.check_drup(p2.nv, p2.cls, answers[1]["proof"])
    check_answer(p1, answers[2])


def test_reload_mid_solve_drops_proof():
    """a new 'L' while a proof is being written: the old solve's proof tokens and bytes still in
    the board are dropped and 'C' tells the PC to throw away the ones it has, so the next
    answer's proof is exactly its own (stale bytes used to come first and the check failed).
    A stop ('X') sent just before the reload must not stop the next solve."""
    big = S.Prob(*Z.pigeonhole(7), name="php7")
    p = S.Prob(*Z.pigeonhole(4), name="php4")
    script = [U(P.load_cmd(big.nv, big.cls)), U(P.solve_cmd(proof=True)), "W 400000",
              U(P.load_cmd(p.nv, p.cls)), U(P.solve_cmd(p.limit, p.maxl, p.proof)), "A",
              # slowed right down so the stop can't land before the reload
              "S f000", U(P.load_cmd(big.nv, big.cls)), U(P.solve_cmd(proof=True)), "W 20000",
              U(P.STOP + P.load_cmd(p.nv, p.cls)), "S 0000", U(P.solve_cmd(p.limit, p.maxl, p.proof)), "A"]
    data, _ = run("reload", script)
    cancels = []
    answers = P.parse_stream(data, cancels=cancels)
    # the first proof bytes reached the PC before the reload (packets of 64 and more)
    assert data.index(b"D") < data.index(b"C")
    assert cancels == [0, 1] and len(answers) == 2, (cancels, [a["result"] for a in answers])
    for a in answers:
        check_answer(p, a)
        assert M.check_drup(p.nv, p.cls, a["proof"])

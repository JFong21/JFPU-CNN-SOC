"""Tests of the search engine RTL (chesshw/rtl/ch_engine.sv) under Verilator.

    python3 -m pytest -q chesshw/dv/test_engine.py        (make -C chesshw test)

The testbench (dv/tb/ch_tb.sv) takes a file of requests (position, mode, limits) and writes
the engine's answers. Every answer is compared with the reference model:
  - perft of the standard positions (published node counts)
  - the legal moves of random positions, in the order the hardware generates them
    (perft depth 1 writes them out), against ch_model.legal_moves
  - searches of random positions: best move, score, depth, node count and every
    iteration's report, against ch_fast (== ch_model, see test_model.py)
  - node-limited searches (stopped mid-iteration) and the clock-cycle limit
"""
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from positions import PERFT, random_fens, shuffle_games, fast, M      # noqa: E402

BUILD = os.path.join(HERE, "build")
VCOV = os.environ.get("CH_VCOV") == "1"
COV_MAIN = os.path.join(os.path.dirname(ROOT), "beamformer", "dv", "tb", "bf_cov_main.cpp")
RTL = [os.path.join(ROOT, "rtl", l.strip()) for l in open(os.path.join(ROOT, "rtl", "engine.f")) if l.strip()]


def build(top, srcs, tag=""):
    name = top + tag + ("_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    deps = srcs + [os.path.join(ROOT, "rtl", "ch_tables.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-INITIALDLY", "-I" + os.path.join(ROOT, "rtl"),
           "--top-module", top, "--Mdir", obj, "-o", "V" + top] + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def pos_fields(p):
    return "%s %d %d %d %d" % ("".join("%x" % v for v in p.b), p.stm, p.castle, 1 if p.ep >= 0 else 0, max(p.ep, 0))


def req(fen, mode, depth, nodes=0, cycles=0, hist=()):
    """one request (and its game history lines, FENs oldest first)"""
    p = M.from_fen(fen)
    return "\n".join(["%s %d %d %d %d %d %d" % (pos_fields(p), mode, depth, nodes, cycles, p.hm, len(hist))] +
                     [pos_fields(M.from_fen(h)) for h in hist])


def run_rtl(name, reqs):
    """-> one dict per request: res (the R line fields), info [...], moves [...]"""
    exe = build("ch_tb", RTL + [os.path.join(HERE, "tb", "ch_tb.sv")])
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    fin, fout = os.path.join(d, "in.txt"), os.path.join(d, "out.txt")
    open(fin, "w").write("\n".join(reqs) + "\n")
    args = [exe, "+in=" + fin, "+out=" + fout]
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
    r = subprocess.run(args, cwd=d, capture_output=True, text=True, timeout=7200)
    assert "DONE" in r.stdout, r.stdout[-3000:] + r.stderr[-3000:]
    out, cur = [], dict(info=[], moves=[])
    for line in open(fout):
        f = line.split()
        if f[0] == "I":
            cur["info"].append(tuple(int(x) for x in f[1:]))
        elif f[0] == "L":
            cur["moves"].append(tuple(int(x) for x in f[2:]))
        else:
            v = [int(x) for x in f[1:]]
            cur["res"] = dict(mv_v=v[0], move=(v[1], v[2], v[3]), score=v[4], depth=v[5], nodes=v[6],
                              cycles=v[7], pcount=v[8], chk=v[9])
            out.append(cur)
            cur = dict(info=[], moves=[])
    assert len(out) == len(reqs)
    return out


def uci(fen, mv_v, m):
    return M.uci_str(M.from_fen(fen), m) if mv_v else "0000"


def test_perft_standard():
    """the published perft numbers, to depth 3 (depth 4 for the endgame position)"""
    reqs, want = [], []
    for fen, counts in PERFT:
        depth = 4 if fen.startswith("8/2p5") else 3
        reqs.append(req(fen, 1, depth))
        want.append(counts[depth - 1])
    got = [o["res"]["pcount"] for o in run_rtl("perft", reqs)]
    assert got == want


def test_move_order_random():
    """legal moves, in generator order, and the in-check flag, on 400 random positions"""
    fens = random_fens(400, seed=21)
    outs = run_rtl("order", [req(f, 1, 1) for f in fens])
    for fen, o in zip(fens, outs):
        p = M.from_fen(fen)
        want = M.legal_moves(p)
        assert o["moves"] == want, fen
        assert o["res"]["pcount"] == len(want), fen
        assert o["res"]["chk"] == int(M.in_check(p, p.stm)), fen


def test_perft_random():
    fens = random_fens(40, seed=22)
    outs = run_rtl("perft_rand", [req(f, 1, 3) for f in fens])
    for fen, o in zip(fens, outs):
        assert o["res"]["pcount"] == fast().perft(fen, 3), fen


@pytest.mark.parametrize("seed,n,depth,limit", [(23, 120, 3, 0), (24, 40, 4, 0), (25, 60, 9, 1500)])
def test_search_random(seed, n, depth, limit):
    fens = random_fens(n, seed=seed)
    outs = run_rtl("search_%d" % seed, [req(f, 0, depth, limit) for f in fens])
    for fen, o in zip(fens, outs):
        r = o["res"]
        got = (uci(fen, r["mv_v"], r["move"]), r["score"], r["depth"], r["nodes"])
        assert got == fast().search(fen, depth, limit), fen
        # every iteration's report matches the model's
        if depth <= 3:
            res = M.search(M.from_fen(fen), depth, limit)
            want = [(d, s, nn, M.uci_str(M.from_fen(fen), m)) for d, s, nn, m in res["iters"]]
            assert [(i[0], i[1], i[2], uci(fen, i[4], i[5:8])) for i in o["info"]] == want, fen


def test_search_tactics():
    """mates and stalemate at the root, a mate in 2, promotions, en passant"""
    cases = [
        "6k1/5ppp/8/8/8/8/5PPP/3R2K1 w - - 0 1",          # back-rank mate in 1
        "r1bqkb1r/pppp1ppp/2n2n2/4p2Q/2B1P3/8/PPPP1PPP/RNB1K1NR w KQkq - 4 4",   # Qxf7#
        "7k/5Q2/6K1/8/8/8/8/8 b - - 0 1",                  # black stalemated
        "7k/6Q1/6K1/8/8/8/8/8 b - - 0 1",                  # black mated
        "2k5/8/1K6/8/8/8/8/3R4 w - - 0 1",                 # mate in 2 (Rd1-... )
        "8/P7/8/8/8/8/6k1/4K3 w - - 0 1",                  # promote
        "4k3/8/8/3pP3/8/8/8/4K3 w - d6 0 1",               # en passant available
    ]
    outs = run_rtl("tactics", [req(f, 0, 5) for f in cases])
    for fen, o in zip(cases, outs):
        r = o["res"]
        assert (uci(fen, r["mv_v"], r["move"]), r["score"], r["depth"], r["nodes"]) == fast().search(fen, 5, 0), fen
    assert outs[0]["res"]["score"] == M.MATE - 1
    assert outs[2]["res"]["mv_v"] == 0 and outs[2]["res"]["score"] == 0
    assert outs[3]["res"]["mv_v"] == 0 and outs[3]["res"]["score"] == -M.MATE and outs[3]["res"]["chk"] == 1


def test_cycle_limit():
    """a clock-cycle limit stops the search close to the limit with a legal move"""
    fens = random_fens(8, seed=26)
    lim = 40000
    outs = run_rtl("cyclim", [req(f, 0, 30, 0, lim) for f in fens])
    for fen, o in zip(fens, outs):
        r = o["res"]
        p = M.from_fen(fen)
        legal = M.legal_moves(p)
        if not legal:
            continue
        assert r["mv_v"] == 1 and r["move"] in legal, fen
        # stops within one node's work after the limit (unless iteration 1 alone took longer)
        it1 = o["info"][0][3] if o["info"] else 0
        assert r["cycles"] < max(lim, it1) + 200, (fen, r["cycles"])


@pytest.mark.parametrize("seed,n,depth,limit", [(27, 80, 4, 0), (28, 40, 9, 3000)])
def test_search_draws(seed, n, depth, limit):
    """searches with a game history (repetitions in the line and before the root, the
    fifty-move rule, dead positions) against the model, node for node"""
    games = shuffle_games(n, seed=seed)
    outs = run_rtl("draws_%d" % seed, [req(f, 0, depth, limit, 0, h) for f, h in games])
    for (fen, hist), o in zip(games, outs):
        r = o["res"]
        got = (uci(fen, r["mv_v"], r["move"]), r["score"], r["depth"], r["nodes"])
        assert got == fast().search(fen, depth, limit, hist), (fen, hist)


def test_search_repetition_rescue():
    """a queen for a rook down, white repeats the position from before the root: score 0"""
    p = M.from_fen("7k/8/8/8/2q5/8/8/R6K w - - 0 1")
    game = [p]
    for m in ((7, 15, 0), (26, 34, 0), (15, 7, 0), (34, 26, 0)):
        game.append(M.make(game[-1], m))
    fen, hist = M.to_fen(game[-1]), [M.to_fen(q) for q in game[:-1]]
    o = run_rtl("rescue", [req(fen, 0, 4, 0, 0, hist), req(fen, 0, 4)])
    assert o[0]["res"]["score"] == 0 and o[0]["res"]["move"] == (7, 15, 0)
    assert o[1]["res"]["score"] < -300


def test_fifty_move_mate_stands():
    """with the halfmove clock at 99, Rd8# is still mate (FIDE 9.3), a check that isn't mate
    is the fifty-move draw, and a quiet move is a draw at once; == model node for node"""
    cases = ["6k1/5ppp/8/8/8/8/5PPP/3R2K1 w - - 99 1", "6k1/8/8/8/8/8/8/3R2K1 w - - 99 1",
             "7k/8/8/8/8/8/8/R6K w - - 99 1", "6k1/5ppp/8/8/8/8/5PPP/3R2K1 w - - 98 1"]
    outs = run_rtl("fifty", [req(f, 0, 4) for f in cases])
    for fen, o in zip(cases, outs):
        r = o["res"]
        assert (uci(fen, r["mv_v"], r["move"]), r["score"], r["depth"], r["nodes"]) == fast().search(fen, 4, 0), fen
    assert outs[0]["res"]["score"] == M.MATE - 1
    assert outs[1]["res"]["score"] == 0 and outs[2]["res"]["score"] == 0

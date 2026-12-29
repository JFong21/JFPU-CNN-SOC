#!/usr/bin/env python3
"""Play games between two UCI engines and write them out as PGN, with a score summary.

    python3 ch_match.py --a "python3 ch_uci.py --model --nps 4800000" \
                        --b /usr/games/stockfish --b-opt UCI_LimitStrength=true --b-opt UCI_Elo=1500 \
                        --movetime 1.0 --games 20 --pgn games.pgn

Each opening in OPENINGS is played twice, once with each engine as white, so a
deterministic engine doesn't play the same game over and over. Draws by threefold repetition
and the 50-move rule are claimed for either side (the hardware doesn't detect repetition
itself). Games may run in parallel (--jobs).
"""
import argparse
import concurrent.futures as cf
import math
import shlex
import sys

import chess
import chess.engine
import chess.pgn

# Common opening lines (a few moves each), to start games in different positions
OPENINGS = [
    "e2e4 e7e5 g1f3 b8c6", "e2e4 c7c5 g1f3 d7d6", "e2e4 e7e6 d2d4 d7d5", "e2e4 c7c6 d2d4 d7d5",
    "d2d4 d7d5 c2c4 e7e6", "d2d4 g8f6 c2c4 g7g6", "c2c4 e7e5 b1c3 g8f6", "g1f3 d7d5 g2g3 g8f6",
    "e2e4 d7d5 e4d5 d8d5", "d2d4 g8f6 c2c4 e7e6", "e2e4 e7e5 f1c4 g8f6", "d2d4 d7d5 g1f3 g8f6",
    "e2e4 g7g6 d2d4 f8g7", "c2c4 c7c5 b1c3 b8c6", "e2e4 e7e5 g1f3 g8f6", "d2d4 f7f5 g2g3 g8f6",
]


def parse_opts(lst):
    out = {}
    for kv in lst or []:
        k, v = kv.split("=", 1)
        out[k] = int(v) if v.lstrip("-").isdigit() else (v.lower() == "true" if v.lower() in ("true", "false") else v)
    return out


def play(i, args):
    opening = OPENINGS[(i // 2) % len(OPENINGS)].split()
    a_white = i % 2 == 0
    ea = chess.engine.SimpleEngine.popen_uci(shlex.split(args.a))
    eb = chess.engine.SimpleEngine.popen_uci(shlex.split(args.b))
    try:
        ea.configure(parse_opts(args.a_opt))
        eb.configure(parse_opts(args.b_opt))
        board = chess.Board()
        for u in opening:
            board.push_uci(u)
        lim_a = chess.engine.Limit(time=args.movetime) if not args.a_nodes else chess.engine.Limit(nodes=args.a_nodes)
        lim_b = chess.engine.Limit(time=args.b_movetime or args.movetime)
        while not board.is_game_over(claim_draw=True) and board.fullmove_number < args.maxmoves:
            a_turn = (board.turn == chess.WHITE) == a_white
            r = (ea if a_turn else eb).play(board, lim_a if a_turn else lim_b)
            board.push(r.move)
        res = board.result(claim_draw=True)
        if not board.is_game_over(claim_draw=True):
            res = "1/2-1/2"                                   # move limit: adjudicated draw
        game = chess.pgn.Game.from_board(board)
        game.headers["White"] = args.a_name if a_white else args.b_name
        game.headers["Black"] = args.b_name if a_white else args.a_name
        game.headers["Result"] = res
        game.headers["Event"] = "JFPU-Chess match"
        game.headers["Round"] = str(i + 1)
        pts = {"1-0": 1.0, "0-1": 0.0}.get(res, 0.5)
        return i, (pts if a_white else 1.0 - pts), str(game), res
    finally:
        ea.quit()
        eb.quit()


def elo_diff(score, n):
    if n == 0:
        return float("nan"), float("nan")
    p = min(max(score / n, 1e-3), 1 - 1e-3)
    d = -400 * math.log10(1 / p - 1)
    se = math.sqrt(p * (1 - p) / n)                            # rough 95% interval from the score's spread
    lo = -400 * math.log10(1 / min(max(p - 1.96 * se, 1e-3), 1 - 1e-3) - 1)
    hi = -400 * math.log10(1 / min(max(p + 1.96 * se, 1e-3), 1 - 1e-3) - 1)
    return d, (lo, hi)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--a", required=True, help="engine A command")
    ap.add_argument("--b", required=True, help="engine B command")
    ap.add_argument("--a-opt", action="append", help="engine A UCI option name=value")
    ap.add_argument("--b-opt", action="append", help="engine B UCI option name=value")
    ap.add_argument("--a-name", default="JFPU-Chess")
    ap.add_argument("--b-name", default="Opponent")
    ap.add_argument("--movetime", type=float, default=1.0, help="seconds per move")
    ap.add_argument("--b-movetime", type=float, default=0.0, help="seconds per move for B (default: --movetime)")
    ap.add_argument("--a-nodes", type=int, default=0, help="nodes per move for A instead of time")
    ap.add_argument("--games", type=int, default=2)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--maxmoves", type=int, default=200)
    ap.add_argument("--pgn", default="games.pgn")
    args = ap.parse_args()

    results = []
    with cf.ThreadPoolExecutor(args.jobs) as ex, open(args.pgn, "w") as pgn:
        for i, pts, text, res in ex.map(lambda k: play(k, args), range(args.games)):
            results.append(pts)
            pgn.write(text + "\n\n")
            pgn.flush()
            print("game %d: %s  (A %s)  running score %.1f/%d" % (i + 1, res, ["lost", "drew", "won"][int(pts * 2)],
                                                              sum(results), len(results)), flush=True)
    s, n = sum(results), len(results)
    w, d, l = results.count(1.0), results.count(0.5), results.count(0.0)
    diff, ci = elo_diff(s, n)
    print("A: +%d =%d -%d, %.1f/%d (%.0f%%), Elo difference %+.0f (95%% roughly %+.0f..%+.0f)" %
          (w, d, l, s, n, 100 * s / max(n, 1), diff, ci[0], ci[1]))


if __name__ == "__main__":
    main()

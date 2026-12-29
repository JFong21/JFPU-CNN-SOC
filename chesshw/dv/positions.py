"""Test positions shared by the chess tests, and a wrapper around the fast C model."""
import os
import random
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "model"))
import ch_model as M      # noqa: E402

# Standard perft positions (chessprogramming.org "Perft Results"): start, "Kiwipete",
# positions 3..6. The numbers are the published node counts.
PERFT = [
    (M.START_FEN, [20, 400, 8902, 197281, 4865609]),
    ("r3k2r/p1ppqpb1/bn2pnp1/3PN3/1p2P3/2N2Q1p/PPPBBPPP/R3K2R w KQkq - 0 1", [48, 2039, 97862, 4085603]),
    ("8/2p5/3p4/KP5r/1R3p1k/8/4P1P1/8 w - - 0 1", [14, 191, 2812, 43238, 674624]),
    ("r3k2r/Pppp1ppp/1b3nbN/nP6/BBP1P3/q4N2/Pp1P2PP/R2Q1RK1 w kq - 0 1", [6, 264, 9467, 422333]),
    ("rnbq1k1r/pp1Pbppp/2p5/8/2B5/8/PPP1NnPP/RNBQK2R w KQ - 1 8", [44, 1486, 62379, 2103487]),
    ("r4rk1/1pp1qppp/p1np1n2/2b1p1B1/2B1P1b1/P1NP1N2/1PP1QPPP/R4RK1 w - - 0 10", [46, 2079, 89890, 3894594]),
]


def random_fens(n, seed=1, plies=(4, 120)):
    """positions from random legal games (the Python model plays both sides); en passant
    square kept only after a double push (as the hardware does)"""
    rng = random.Random(seed)
    out = []
    while len(out) < n:
        p = M.from_fen(M.START_FEN)
        for _ in range(rng.randint(*plies)):
            ms = M.legal_moves(p)
            if not ms:
                break
            # prefer captures a little so material comes off and endgames appear
            caps = [m for m in ms if M.order_key(p, m)[0] < 5]
            m = rng.choice(caps) if caps and rng.random() < 0.4 else rng.choice(ms)
            p = M.make(p, m)
        if M.legal_moves(p) or rng.random() < 0.2:
            out.append(M.to_fen(p))
    return out


def shuffle_games(n, seed=1):
    """(fen, [history fens, oldest first]) from random games that end with a run of quiet
    piece moves, so the halfmove clock is high and positions repeat in the history and in the
    search (draws by repetition, the fifty-move rule, dead positions). The history is the
    game's positions since its last capture or pawn move."""
    rng = random.Random(seed)
    out = []
    while len(out) < n:
        p = M.from_fen(M.START_FEN)
        game = [p]
        for _ in range(rng.randint(10, 90)):
            ms = M.legal_moves(p)
            if not ms:
                break
            caps = [m for m in ms if M.order_key(p, m)[0] < 5]
            m = rng.choice(caps) if caps and rng.random() < 0.5 else rng.choice(ms)
            p = M.make(p, m)
            game.append(p)
        # quiet piece moves, often straight back (a shuffle), so that positions repeat
        last = {}
        for _ in range(rng.randint(0, 40)):
            ms = [m for m in M.legal_moves(p) if M.order_key(p, m)[0] == 5 and p.b[m[0]] & 7 != M.P]
            if not ms:
                break
            back = [m for m in ms if last.get(p.stm) == (m[1], m[0])]
            m = back[0] if back and rng.random() < 0.6 else rng.choice(ms)
            last[p.stm] = m
            p = M.make(p, m)
            game.append(p)
        if rng.random() < 0.15:
            p.hm = min(M.HM_MAX, p.hm + rng.choice([60, 90, 97, 98]))   # near the fifty-move rule
        hist = game[-1 - min(p.hm, len(game) - 1):-1]
        out.append((M.to_fen(p), [M.to_fen(q) for q in hist]))
    return out


class Fast:
    """ch_fast serve, one process"""
    def __init__(self):
        exe = os.path.join(ROOT, "model", "ch_fast")
        src = os.path.join(ROOT, "model", "ch_fast.c")
        hdr = os.path.join(ROOT, "model", "ch_tables.h")
        if not os.path.exists(exe) or os.path.getmtime(exe) < max(os.path.getmtime(src), os.path.getmtime(hdr)):
            subprocess.run(["cc", "-O2", "-o", exe, src], check=True)
        self.p = subprocess.Popen([exe, "serve"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def _ask(self, s):
        self.p.stdin.write(s + "\n")
        self.p.stdin.flush()
        return self.p.stdout.readline().split()

    def perft(self, fen, d):
        return int(self._ask("perft|%s|%d" % (fen, d))[0])

    def eval(self, fen):
        return int(self._ask("eval|" + fen)[0])

    def moves(self, fen):
        return self._ask("moves|" + fen)

    def search(self, fen, depth, nodes=0, hist=()):
        r = self._ask("search|%s|%d|%d" % (fen, depth, nodes) + ("|" + ";".join(hist) if hist else ""))
        return (r[1], int(r[2]), int(r[3]), int(r[4]))


_fast = None


def fast():
    global _fast
    if _fast is None:
        _fast = Fast()
    return _fast

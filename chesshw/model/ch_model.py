"""Reference model of the chess computer in chesshw/: the specification the RTL must match.

Everything the hardware decides is defined here, in the same order the hardware does it:
the order moves come out of the move generator, the evaluation, the alpha-beta search with
quiescence, killer moves, check extension, iterative deepening and the node limit. A test
gives the RTL and this model the same position and limits and requires the same best move,
the same score, the same depth and the same number of nodes, exactly.

The model is written for reading, not speed (a few thousand nodes a second). ch_fast.c is
the same thing in C, checked against this file, for games and long tests.

Board
    squares 0..63, a1 = 0, b1 = 1, ... h1 = 7, a2 = 8, ... h8 = 63 (sq = rank * 8 + file)
    piece code, 4 bits: bit 3 = black, bits 2..0 = type: 0 empty, 1 pawn, 2 knight, 3 bishop,
    4 rook, 5 queen, 6 king
    castling rights, 4 bits: 1 white king side, 2 white queen side, 4 black king side,
    8 black queen side; en passant: the square a pawn just skipped, or -1

Move order (see order_key)
    every pseudo-legal move gets the key (victim, to, attacker, from, promotion): victim rank
    of the piece on the target square (queen 0, rook 1, bishop 2, knight 3, pawn 4, empty 5;
    the en passant square counts as a pawn), attacker rank (pawn 0, knight 1, bishop 2, rook 3,
    queen 4, king 5), promotion index (queen 0, knight 1, rook 2, bishop 3). Moves come out
    in increasing key: captures first, most valuable victim first, least valuable attacker
    first ("MVV/LVA"), then quiet moves. The hardware finds the next move from the last one
    alone, so it needs no move list.
"""
import sys

EMPTY, P, N, B, R, Q, K = range(7)
BLACK = 8
WK_C, WQ_C, BK_C, BQ_C = 1, 2, 4, 8
PROMO = (Q, N, R, B)                    # promotion index -> piece type
MATE = 30000
INF = 32000
MAXPLY = 64                             # search stack depth (plies)
MAXDEPTH = 48                           # deepest iteration
HM_MAX = 127                            # the halfmove clock saturates here (7 bits)

FILES = "abcdefgh"
FEN_PC = {"P": P, "N": N, "B": B, "R": R, "Q": Q, "K": K}
START_FEN = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1"
M64 = (1 << 64) - 1


def sqname(s):
    return FILES[s & 7] + str((s >> 3) + 1)


def sqparse(t):
    return FILES.index(t[0]) + 8 * (int(t[1]) - 1)


# ---------------------------------------------------------------------------------------
# Position
class Pos:
    __slots__ = ("b", "stm", "castle", "ep", "hm")

    def __init__(self, b=None, stm=0, castle=0, ep=-1, hm=0):
        self.b = list(b) if b else [0] * 64
        self.stm = stm
        self.castle = castle
        self.ep = ep
        self.hm = hm               # halfmove clock: plies since the last capture or pawn move (max HM_MAX)

    def copy(self):
        return Pos(self.b, self.stm, self.castle, self.ep, self.hm)

    def key(self):
        """what makes two positions the same for repetition (not the halfmove clock)"""
        return (tuple(self.b), self.stm, self.castle, self.ep)


def from_fen(fen):
    f = fen.split()
    p = Pos()
    r, c = 7, 0
    for ch in f[0]:
        if ch == "/":
            r, c = r - 1, 0
        elif ch.isdigit():
            c += int(ch)
        else:
            p.b[r * 8 + c] = FEN_PC[ch.upper()] | (0 if ch.isupper() else BLACK)
            c += 1
    p.stm = 0 if f[1] == "w" else 1
    for ch in f[2] if len(f) > 2 else "-":
        p.castle |= {"K": WK_C, "Q": WQ_C, "k": BK_C, "q": BQ_C}.get(ch, 0)
    p.ep = sqparse(f[3]) if len(f) > 3 and f[3] != "-" else -1
    p.hm = min(int(f[4]), HM_MAX) if len(f) > 4 and f[4].isdigit() else 0
    return p


def to_fen(p):
    rows = []
    for r in range(7, -1, -1):
        s, e = "", 0
        for c in range(8):
            v = p.b[r * 8 + c]
            if not v:
                e += 1
                continue
            if e:
                s, e = s + str(e), 0
            ch = " PNBRQK"[v & 7]
            s += ch if v < BLACK else ch.lower()
        rows.append(s + (str(e) if e else ""))
    cs = "".join(ch for bit, ch in ((WK_C, "K"), (WQ_C, "Q"), (BK_C, "k"), (BQ_C, "q")) if p.castle & bit)
    return "%s %s %s %s %d 1" % ("/".join(rows), "wb"[p.stm], cs or "-", sqname(p.ep) if p.ep >= 0 else "-", p.hm)


def color(v):
    return v >> 3


# ---------------------------------------------------------------------------------------
# Attacks: att[f] = the squares the piece on f attacks (a 64-bit mask), whatever its colour.
# A slider attacks along each ray up to and including the first occupied square. A pawn
# attacks its two forward diagonals (not the square in front).
KN_D = ((1, 2), (2, 1), (2, -1), (1, -2), (-1, -2), (-2, -1), (-2, 1), (-1, 2))
KG_D = ((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))
ROOK_D = ((1, 0), (0, 1), (-1, 0), (0, -1))
BISH_D = ((1, 1), (-1, 1), (-1, -1), (1, -1))


def _step(s, df, dr):
    f, r = (s & 7) + df, (s >> 3) + dr
    return r * 8 + f if 0 <= f < 8 and 0 <= r < 8 else -1


def _leaper(dirs):
    t = []
    for s in range(64):
        m = 0
        for df, dr in dirs:
            u = _step(s, df, dr)
            if u >= 0:
                m |= 1 << u
        t.append(m)
    return t


KN_ATT = _leaper(KN_D)
KG_ATT = _leaper(KG_D)
PW_ATT = _leaper(((-1, 1), (1, 1)))     # white pawn
PB_ATT = _leaper(((-1, -1), (1, -1)))   # black pawn
RAYS = [[[] for _ in range(8)] for _ in range(64)]      # RAYS[s][d] = squares outward
for _s in range(64):
    for _d, (_df, _dr) in enumerate(ROOK_D + BISH_D):
        _u = _step(_s, _df, _dr)
        while _u >= 0:
            RAYS[_s][_d].append(_u)
            _u = _step(_u, _df, _dr)


def piece_att(p, s):
    v = p.b[s]
    t = v & 7
    if t == EMPTY:
        return 0
    if t == P:
        return PB_ATT[s] if v & BLACK else PW_ATT[s]
    if t == N:
        return KN_ATT[s]
    if t == K:
        return KG_ATT[s]
    dirs = range(4) if t == R else range(4, 8) if t == B else range(8)
    m = 0
    for d in dirs:
        for u in RAYS[s][d]:
            m |= 1 << u
            if p.b[u]:
                break
    return m


def attacks(p):
    return [piece_att(p, s) for s in range(64)]


def attacked_by(p, att, side):
    """mask of squares attacked by the pieces of side (0 white, 1 black)"""
    m = 0
    for s in range(64):
        v = p.b[s]
        if v and color(v) == side:
            m |= att[s]
    return m


def king_sq(p, side):
    k = K | (BLACK if side else 0)
    for s in range(64):
        if p.b[s] == k:
            return s
    return -1


def in_check(p, side, att=None):
    att = att if att is not None else attacks(p)
    k = king_sq(p, side)
    return k >= 0 and (attacked_by(p, att, side ^ 1) >> k) & 1 == 1


# ---------------------------------------------------------------------------------------
# Pseudo-legal moves. A move is (f, t, pr): pr = promotion index 0..3 (0 when not a promotion).
def victim_rank(p, t):
    v = p.b[t]
    if v:
        return (5, 4, 3, 2, 1, 0, 0)[v & 7]     # P->4 N->3 B->2 R->1 Q->0 K->0
    return 4 if t == p.ep else 5


def attacker_rank(p, f):
    return (p.b[f] & 7) - 1


def is_promo(p, f, t):
    return (p.b[f] & 7) == P and (t >> 3) in (0, 7)


def order_key(p, m):
    f, t, pr = m
    return (victim_rank(p, t), t, attacker_rank(p, f), f, pr)


def move_matrix(p, att=None):
    """mv[f] = mask of target squares of the side to move's pseudo-legal moves from f"""
    att = att if att is not None else attacks(p)
    s = p.stm
    own = sum(1 << i for i in range(64) if p.b[i] and color(p.b[i]) == s)
    enemy = sum(1 << i for i in range(64) if p.b[i] and color(p.b[i]) != s)
    occ = own | enemy
    epm = (1 << p.ep) if p.ep >= 0 else 0
    mv = [0] * 64
    for f in range(64):
        if not (own >> f) & 1:
            continue
        t = p.b[f] & 7
        if t != P:
            mv[f] = att[f] & ~own & M64
            continue
        m = att[f] & (enemy | epm)
        fwd = 8 if s == 0 else -8
        one = f + fwd
        if 0 <= one < 64 and not (occ >> one) & 1:
            m |= 1 << one
            two = one + fwd
            if (f >> 3) == (1 if s == 0 else 6) and not (occ >> two) & 1:
                m |= 1 << two
        mv[f] = m
    # castling: rights, rook in place, squares between empty, king's path not attacked
    them = attacked_by(p, att, s ^ 1)
    base = 0 if s == 0 else 56
    kk, rr = (K | (s << 3)), (R | (s << 3))
    if p.b[base + 4] == kk:
        if p.castle & (WK_C if s == 0 else BK_C) and p.b[base + 7] == rr and \
                not (occ >> (base + 5)) & 3 and not (them >> (base + 4)) & 7:
            mv[base + 4] |= 1 << (base + 6)
        if p.castle & (WQ_C if s == 0 else BQ_C) and p.b[base] == rr and \
                not (occ >> (base + 1)) & 7 and not (them >> (base + 2)) & 7:
            mv[base + 4] |= 1 << (base + 2)
    return mv


def gen_moves(p, att=None):
    """all pseudo-legal moves of the side to move, in hardware order"""
    mv = move_matrix(p, att)
    ms = []
    for f in range(64):
        m = mv[f]
        while m:
            t = (m & -m).bit_length() - 1
            m &= m - 1
            if is_promo(p, f, t):
                ms.extend((f, t, pr) for pr in range(4))
            else:
                ms.append((f, t, 0))
    ms.sort(key=lambda mm: order_key(p, mm))
    return ms


def make(p, m):
    """copy-make: the position after move m (pseudo-legal)"""
    f, t, pr = m
    q = p.copy()
    v = p.b[f]
    typ = v & 7
    s = p.stm
    q.b[f] = 0
    q.b[t] = (PROMO[pr] | (s << 3)) if is_promo(p, f, t) else v
    if typ == P and t == p.ep and p.b[t] == 0:
        q.b[t - 8 if s == 0 else t + 8] = 0                    # en passant victim
    if typ == K and abs(t - f) == 2:                            # castling: move the rook
        if t > f:
            q.b[f + 3], q.b[f + 1] = 0, R | (s << 3)
        else:
            q.b[f - 4], q.b[f - 1] = 0, R | (s << 3)
    for sq, bit in ((4, WK_C | WQ_C), (7, WK_C), (0, WQ_C), (60, BK_C | BQ_C), (63, BK_C), (56, BQ_C)):
        if f == sq or t == sq:
            q.castle &= ~bit
    q.ep = (f + t) // 2 if typ == P and abs(t - f) == 16 else -1
    q.stm = s ^ 1
    q.hm = 0 if typ == P or p.b[t] != 0 else min(p.hm + 1, HM_MAX)
    return q


def dead_position(p):
    """neither side can ever mate: no pawns, rooks or queens, and either at most one knight or
    bishop on the board, or only bishops, all on squares of one colour (a subset of FIDE's
    dead positions; python-chess calls all of these insufficient material)"""
    n = light = dark = 0
    for s, v in enumerate(p.b):
        t = v & 7
        if t in (P, R, Q):
            return False
        if t == N:
            n += 1
        elif t == B:
            if ((s >> 3) + s) & 1:
                light += 1
            else:
                dark += 1
    return n + light + dark <= 1 or (n == 0 and (light == 0 or dark == 0))


def legal_after(q):
    """q = position after a move: legal if the side that moved isn't in check"""
    return not in_check(q, q.stm ^ 1)


def legal_moves(p):
    return [m for m in gen_moves(p) if legal_after(make(p, m))]


def perft(p, d):
    if d == 0:
        return 1
    n = 0
    for m in gen_moves(p):
        q = make(p, m)
        if legal_after(q):
            n += 1 if d == 1 else perft(q, d - 1)
    return n


def move_str(m):
    if m is None:
        return "0000"
    f, t, pr = m
    return sqname(f) + sqname(t)


def uci_str(p, m):
    if m is None:
        return "0000"
    return move_str(m) + ("qnrb"[m[2]] if is_promo(p, m[0], m[1]) else "")


def parse_uci(p, u):
    f, t = sqparse(u[0:2]), sqparse(u[2:4])
    pr = "qnrb".index(u[4]) if len(u) > 4 else 0
    return (f, t, pr)


# ---------------------------------------------------------------------------------------
# Evaluation (centipawns, from the side to move's point of view). Tables come from the
# rules below; ch_tables.py writes them out for the RTL and the C model.
VAL = (0, 100, 320, 330, 500, 900, 0)
MOB = 2                    # per square attacked that isn't one of the side's own pieces
BPAIR = 30                 # two or more bishops
ISO = 12                   # pawn with no friendly pawn on a neighbouring file
DBL = 12                   # each pawn after the first on a file
PASSED = (0, 5, 10, 18, 30, 50, 80, 0)    # by rank, counted from the pawn's own side
PH_W = (0, 0, 1, 1, 3, 6, 0)               # game phase weight per piece type (max 32)


def _pst(typ, s):
    """white's piece-square bonus, square s seen from white"""
    f, r = s & 7, s >> 3
    fc, rc = min(f, 7 - f), min(r, 7 - r)
    if typ == P:
        v = (0, 0, 4, 8, 14, 24, 40, 0)[r]
        if f in (3, 4):
            v += {1: -6, 2: 6, 3: 12, 4: 12}.get(r, 0)
        if f in (0, 7):
            v -= 4
        return v
    if typ == N:
        return 6 * (fc + rc) - 18
    if typ == B:
        return 3 * (fc + rc) - 9 - (6 if r == 0 else 0)
    if typ == R:
        return (15 if r == 6 else 0) + (4 if r == 0 and f in (3, 4) else 0)
    if typ == Q:
        return 2 * (fc + rc) - 6
    return 0


def _kmg(s):
    f, r = s & 7, s >> 3
    if r == 0:
        return (15, 20, 5, 0, 0, 5, 25, 15)[f]
    if r == 1:
        return -5
    return max(-40, -20 - 5 * (r - 2))


def _keg(s):
    f, r = s & 7, s >> 3
    return 6 * (min(f, 7 - f) + min(r, 7 - r)) - 18


# BASE[code][sq]: material + table for every non-king piece, white positive, black negative
BASE = [[0] * 64 for _ in range(16)]
for _t in (P, N, B, R, Q):
    for _s in range(64):
        BASE[_t][_s] = VAL[_t] + _pst(_t, _s)
        BASE[_t | BLACK][_s] = -(VAL[_t] + _pst(_t, _s ^ 56))
KMG = [_kmg(s) for s in range(64)]
KEG = [_keg(s) for s in range(64)]
FILE_M = [sum(1 << (r * 8 + f) for r in range(8)) for f in range(8)]
# squares in front of a pawn on its own and neighbouring files (for "passed")
SPAN_W = [0] * 64
SPAN_B = [0] * 64
for _s in range(64):
    _f, _r = _s & 7, _s >> 3
    for _ff in (_f - 1, _f, _f + 1):
        if 0 <= _ff < 8:
            for _rr in range(8):
                if _rr > _r:
                    SPAN_W[_s] |= 1 << (_rr * 8 + _ff)
                if _rr < _r:
                    SPAN_B[_s] |= 1 << (_rr * 8 + _ff)


def popcount(x):
    return bin(x).count("1")


def evaluate_white(p, att=None):
    att = att if att is not None else attacks(p)
    b = p.b
    e = 0
    cnt = [0] * 16
    for s in range(64):
        v = b[s]
        cnt[v] += 1
        e += BASE[v][s]
    # king tables, tapered by game phase
    ph = min(32, sum(PH_W[t] * (cnt[t] + cnt[t | BLACK]) for t in (N, B, R, Q)))
    wk, bk = king_sq(p, 0), king_sq(p, 1)
    mg = (KMG[wk] if wk >= 0 else 0) - (KMG[bk ^ 56] if bk >= 0 else 0)
    eg = (KEG[wk] if wk >= 0 else 0) - (KEG[bk ^ 56] if bk >= 0 else 0)
    e += (mg * ph + eg * (32 - ph)) >> 5
    # mobility: squares attacked, not counting the side's own pieces
    occw = sum(1 << s for s in range(64) if b[s] and b[s] < BLACK)
    occb = sum(1 << s for s in range(64) if b[s] >= BLACK)
    aw, ab = attacked_by(p, att, 0), attacked_by(p, att, 1)
    e += MOB * (popcount(aw & ~occw) - popcount(ab & ~occb))
    # bishop pair
    e += (BPAIR if cnt[B] >= 2 else 0) - (BPAIR if cnt[B | BLACK] >= 2 else 0)
    # pawns
    pw = sum(1 << s for s in range(64) if b[s] == P)
    pb = sum(1 << s for s in range(64) if b[s] == (P | BLACK))
    for f in range(8):
        nw, nb = popcount(pw & FILE_M[f]), popcount(pb & FILE_M[f])
        nbr = (FILE_M[f - 1] if f > 0 else 0) | (FILE_M[f + 1] if f < 7 else 0)
        e -= DBL * (max(nw - 1, 0) - max(nb - 1, 0))
        if not pw & nbr:
            e -= ISO * nw
        if not pb & nbr:
            e += ISO * nb
    for s in range(64):
        if (pw >> s) & 1 and not pb & SPAN_W[s]:
            e += PASSED[s >> 3]
        if (pb >> s) & 1 and not pw & SPAN_B[s]:
            e -= PASSED[7 - (s >> 3)]
    return e


def evaluate(p, att=None):
    e = evaluate_white(p, att)
    return -e if p.stm else e


# ---------------------------------------------------------------------------------------
# Search. Negamax alpha-beta, fail-soft, with:
#   - quiescence search at depth 0: stand pat on the evaluation, then captures only
#     (moves whose victim rank < 5), in generator order
#   - check extension: a node (not the root) whose side to move is in check searches 1 deeper
#   - move order at a main-search node: the previous iteration's best move (root only), then
#     captures, then killer 1, killer 2 (if they are quiet pseudo-legal moves here), then the
#     other quiet moves; a move already tried is skipped
#   - killers: 2 per ply; a quiet move that causes a beta cutoff becomes killer 1 (the old
#     killer 1 moves to killer 2) unless it already is killer 1. Cleared at the start of a search.
#   - mate scores: a side with no legal move scores -(MATE - ply) in check, 0 if not
#   - iterative deepening 1, 2, ... up to max depth; stop early after an iteration that
#     found a mate score
#   - limits: node limit (nodes = legal moves made), checked before each make; the hardware
#     also has a clock-cycle limit. Iteration 1 is never stopped (there is always a move).
#     A stopped iteration still counts if at least one root move finished: its best move so
#     far is played (the previous iteration's best is tried first, so this is never worse
#     informed). A stopped iteration's depth isn't reported as completed.
#   - draws: every node but the root (main search and quiescence) first checks, before
#     anything else, whether its position is a draw and if so scores 0 with no moves made:
#     the halfmove clock has reached 100 (fifty-move rule; but a side in check is searched as
#     usual and scores 0 at the end only if it has a legal move, so a mate on that move
#     stands, as FIDE 9.3 says. Such a node is never a quiescence node: the check extension
#     keeps it in the main search, and quiescence moves are captures, which reset the
#     clock), it is a dead position
#     (dead_position), or it repeats an earlier position. Earlier positions are the line from
#     the root and then the game before the root (hist, oldest first); only those 4, 6, ...
#     plies back and no further back than the halfmove clock can be the same (an
#     irreversible move lies in between otherwise); "the same" is Pos.key(). One repetition
#     counts as a draw, as in most engines (the repeating side can always repeat again).
class Abort(Exception):
    pass


class Search:
    def __init__(self, p, max_depth=MAXDEPTH, node_limit=0, info=None, hist=None):
        self.root = p
        self.hist = list(hist or [])   # game positions before the root, oldest first
        self.path = [None] * MAXPLY    # the position at each ply of the current line
        self.max_depth = min(max_depth, MAXDEPTH)
        self.node_limit = node_limit
        self.nodes = 0
        self.killers = [[None, None] for _ in range(MAXPLY)]
        self.armed = False             # limits active (iteration 2 on)
        self.info = info
        self.rootdone = 0

    def _count(self):
        if self.armed and self.node_limit and self.nodes >= self.node_limit:
            raise Abort()
        self.nodes += 1

    def is_draw(self, p, ply):
        # fifty-move rule: a draw now unless the side to move is in check, which might be
        # mate (FIDE 9.3: a mate on that move stands); negamax settles that case at its end
        if (p.hm >= 100 and not in_check(p, p.stm)) or dead_position(p):
            return True
        k = p.key()
        d = 4
        while d <= p.hm:
            if d <= ply:
                q = self.path[ply - d]
            elif d - ply <= len(self.hist):
                q = self.hist[len(self.hist) - (d - ply)]
            else:
                break
            if q.key() == k:
                return True
            d += 2
        return False

    def qsearch(self, p, alpha, beta, ply):
        self.path[ply] = p
        if self.is_draw(p, ply):
            return 0
        att = attacks(p)
        stand = evaluate(p, att)
        if ply >= MAXPLY - 1 or stand >= beta:
            return stand
        if stand > alpha:
            alpha = stand
        best = stand
        for m in gen_moves(p, att):
            if order_key(p, m)[0] == 5:
                break
            q = make(p, m)
            if not legal_after(q):
                continue
            self._count()
            s = -self.qsearch(q, -beta, -alpha, ply + 1)
            if s > best:
                best = s
                if s > alpha:
                    alpha = s
                    if alpha >= beta:
                        break
        return best

    def ordered(self, p, ply, pv, att):
        """the main-search move order at one node; yields (move, is_quiet)"""
        ms = gen_moves(p, att)
        tried = []
        if pv is not None and pv in ms:
            tried.append(pv)
            yield pv, order_key(p, pv)[0] == 5
        caps = [m for m in ms if order_key(p, m)[0] < 5]
        quiet = [m for m in ms if order_key(p, m)[0] == 5]
        for m in caps:
            if m not in tried:
                yield m, False
        for k in self.killers[ply]:
            if k is not None and k in quiet and k not in tried:
                tried.append(k)
                yield k, True
        for m in quiet:
            if m not in tried:
                yield m, True

    def negamax(self, p, depth, alpha, beta, ply, pv=None):
        self.path[ply] = p
        if ply > 0 and self.is_draw(p, ply):
            return 0, None
        if ply >= MAXPLY - 1:
            return evaluate(p), None
        att = attacks(p)
        chk = in_check(p, p.stm, att)
        if chk and ply > 0:
            depth += 1
        fifty = ply > 0 and p.hm >= 100     # (in check here, see is_draw)
        if depth <= 0:
            return self.qsearch(p, alpha, beta, ply), None
        best, bm, legal = -INF, None, False
        for m, quiet in self.ordered(p, ply, pv, att):
            q = make(p, m)
            if not legal_after(q):
                continue
            self._count()
            legal = True
            s = -self.negamax(q, depth - 1, -beta, -alpha, ply + 1)[0]
            if ply == 0:
                self.rootdone += 1
            if s > best:
                best, bm = s, m
                if ply == 0:
                    self.it_best = (bm, best)
                if s > alpha:
                    alpha = s
                    if alpha >= beta:
                        if quiet and self.killers[ply][0] != m:
                            self.killers[ply] = [m, self.killers[ply][0]]
                        break
        if not legal:
            return (-(MATE - ply) if chk else 0), None
        if fifty:                           # not mate: the fifty-move draw
            return 0, bm
        return best, bm

    def run(self):
        """-> dict(move, score, depth, nodes, iters=[(depth, score, nodes, move)])"""
        best, score, depth = None, 0, 0
        iters = []
        for d in range(1, self.max_depth + 1):
            self.armed = d > 1
            self.rootdone = 0
            self.it_best = None
            try:
                s, m = self.negamax(self.root, d, -INF, INF, 0, best)
            except Abort:
                if self.it_best is not None:
                    best, score = self.it_best
                break
            best, score, depth = m, s, d
            iters.append((d, s, self.nodes, m))
            if self.info:
                self.info(d, s, self.nodes, m)
            if m is None or abs(s) >= MATE - MAXPLY:
                break
        return dict(move=best, score=score, depth=depth, nodes=self.nodes, iters=iters)


def search(p, max_depth=MAXDEPTH, node_limit=0, info=None, hist=None):
    return Search(p, max_depth, node_limit, info, hist).run()


if __name__ == "__main__":
    # quick self-check against well-known perft numbers
    cases = [(START_FEN, [20, 400, 8902]),
             ("r3k2r/p1ppqpb1/bn2pnp1/3PN3/1p2P3/2N2Q1p/PPPBBPPP/R3K2R w KQkq - 0 1", [48, 2039]),
             ("8/2p5/3p4/KP5r/1R3p1k/8/4P1P1/8 w - - 0 1", [14, 191, 2812]),
             ("r3k2r/Pppp1ppp/1b3nbN/nP6/BBP1P3/q4N2/Pp1P2PP/R2Q1RK1 w kq - 0 1", [6, 264, 9467]),
             ("rnbq1k1r/pp1Pbppp/2p5/8/2B5/8/PPP1NnPP/RNBQK2R w KQ - 1 8", [44, 1486]),
             ("r4rk1/1pp1qppp/p1np1n2/2b1p1B1/2B1P1b1/P1NP1N2/1PP1QPPP/R4RK1 w - - 0 10", [46, 2079])]
    ok = True
    for fen, want in cases:
        p = from_fen(fen)
        got = [perft(p, d + 1) for d in range(len(want))]
        print("%-5s %s %s" % ("ok" if got == want else "FAIL", got, fen))
        ok &= got == want
    r = search(from_fen(START_FEN), max_depth=3)
    print("start depth 3:", move_str(r["move"]), r["score"], r["nodes"])
    sys.exit(0 if ok else 1)

"""Bit-exact model of the DNA search engine (dna/rtl/). It is the specification: the RTL does exactly
this, integer for integer, and dna/dv compares the two. dn_fast.c does the same scan in C for long
references (the tests check that the two agree).

Problem. The board holds a reference sequence (up to REF_MAX bases of A, C, G, T). A query is a
short read (1..NPE bases; any letter but A C G T is N). The engine finds the best LOCAL alignment
of the query against the reference (Smith-Waterman with affine gaps, Gotoh), on the forward
strand, the reverse-complement strand or both, and returns its score, where it lies and the
alignment itself (as a CIGAR-like list of runs).

Scoring (per query): a matching pair +ma, a mismatch -mi, a query N against anything -mn, a gap
of length k -(go + k*ge) (BWA's convention; parasail's "open" is go + ge). Ranges: ma 0..15,
mi, go, ge, mn 0..31.

Recurrences. Query row i (0..m-1), reference column j. With goe = go + ge:
    E(i,j) = max(H(i,j-1) - goe, E(i,j-1) - ge)       a gap in the query (CIGAR D)
    F(i,j) = max(H(i-1,j) - goe, F(i-1,j) - ge)       a gap in the reference (CIGAR I)
    H(i,j) = max(0, H(i-1,j-1) + s(i,j), E(i,j), F(i,j))
with H, E, F = 0 outside the matrix (row -1, the column before the first). The hardware keeps
every value unsigned: E, F and H - s floor at 0 (x - y below 0 is 0). That changes no H: a
negative E or F can't win against the 0 in H's max, and floored values only ever feed later
E/F/H through the same max with a 0 floor. ref_dp() is the textbook version with -infinity
boundaries and no floors; the tests check that both give the same H everywhere.

Direction bits of each cell (for the traceback), with ties broken the same way everywhere:
    hdir = 0 if H == 0, else 1 if H == diag term, else 2 if H == E, else 3 (F)
    eb   = 1 if E came from extending E (E - ge > H - goe, strictly), else 0 (opening)
    fb   = the same for F

Search pass. The columns j = rs .. re-1 of the chosen region go through the array in order. Each
column's best cell (largest H, the smallest i on ties) feeds a tracker:
    if s > s1:  if j > j1 + m: s2 = s1        (the old best was far away: it becomes the second)
                s1, i1, j1 = s, i, j
    elif j > j1 + m and s > s2:  s2 = s       (a second hit, away from the best)
s1 is the best score (first column wins ties), (i1, j1) where the alignment ends, s2 a second
best that does not overlap it (a mapping-quality hint; a heuristic, exactly this one). With both
strands the reverse strand wins only if its s1 is strictly larger; s2 = max(winner's s2, the
other strand's s1).

Window pass (the traceback). The array runs again over the columns j0 .. j1, j0 = max(rs, j1 -
WIN + 1), with zero boundaries at j0, and stores every cell's direction bits. If the window cut
the alignment short, the last column's best is below s1: the result says "clipped" and the
traceback shows the best alignment that fits. (A window of WIN columns always holds the
alignment when ma * m <= ge * (WIN - m): the gaps in the reference are paid for by matches.)
Traceback from (i1, j1) in state H:
    H: hdir 1 -> '=' or 'X' (query and reference base equal or not), i -= 1, j -= 1
       hdir 2 -> state E;  hdir 3 -> state F;  hdir 0 -> stop
    E: 'D', j -= 1, then state E if eb else H       F: 'I', i -= 1, then state F if fb else H
and stop when i or j leaves the window. The alignment starts at (i + 1, j + 1) of the stop.
Runs of the same operation are merged (at most RMAX of them are sent, the first ones).

The reverse strand. The query is replaced by its reverse complement (N stays N); positions on
the query are then counted along that reverse complement, as SAM does.
"""
import ctypes
import os
import subprocess

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

NPE = 128                 # processing elements = the longest query
DIRD = 1024               # direction memory words
WIN = DIRD - NPE          # window pass columns (896)
REF_AW = 20               # reference capacity: 2^20 bases (4 a byte: 256 KB of block RAM)
REF_MAX = 1 << REF_AW
SB = 12                   # score bits (ma * NPE <= 1920 < 4096)
RMAX = 600                # runs in a result datagram
CODE = {"A": 0, "C": 1, "G": 2, "T": 3}
LET = "ACGTN"
PORT = 28700
DEF = dict(ma=2, mi=4, go=4, ge=2, mn=1)       # match, mismatch, gap open, gap extend, N
OPS = "=XID"


# ---- sequences -----------------------------------------------------------------------------------
def ref_codes(s):
    """reference letters -> codes 0..3 (anything else must not be there: the host maps it)"""
    return np.array([CODE[c] for c in s.upper()], np.uint8)


def query_codes(s):
    """query letters -> codes, N (4) for anything but A C G T"""
    return np.array([CODE.get(c, 4) for c in s.upper()], np.uint8)


def revcomp(q):
    """reverse complement of query codes (N stays N)"""
    q = np.asarray(q, np.uint8)[::-1]
    return np.where(q == 4, 4, 3 - q).astype(np.uint8)


def pack(codes):
    """reference codes -> bytes, 4 bases a byte, the first in bits 7:6 (the length padded with A)"""
    c = np.asarray(codes, np.uint8)
    pad = (-len(c)) % 4
    c = np.concatenate([c, np.zeros(pad, np.uint8)]).reshape(-1, 4)
    return bytes((c[:, 0] << 6) | (c[:, 1] << 4) | (c[:, 2] << 2) | c[:, 3])


def unpack(b, n):
    a = np.frombuffer(bytes(b), np.uint8)
    c = np.stack([(a >> 6) & 3, (a >> 4) & 3, (a >> 2) & 3, a & 3], 1).reshape(-1)
    return c[:n].astype(np.uint8)


# ---- the cell recurrences ------------------------------------------------------------------------
def sub0(a, b):
    return a - b if a > b else 0


def column(q, r, p, h, e, want_dir=False):
    """one reference column r through the query rows; h, e: the previous column's H, E (updated in
    place). -> (best, best_i, dir list or None)"""
    goe, ge = p["go"] + p["ge"], p["ge"]
    hup = fup = hdiag = 0
    best = bi = 0
    dirs = [] if want_dir else None
    for i in range(len(q)):
        hleft = h[i]
        if q[i] == 4:
            d = sub0(hdiag, p["mn"])
        elif q[i] == r:
            d = hdiag + p["ma"]
        else:
            d = sub0(hdiag, p["mi"])
        eo, ex = sub0(hleft, goe), sub0(e[i], ge)
        en, eb = (ex, 1) if ex > eo else (eo, 0)
        fo, fx = sub0(hup, goe), sub0(fup, ge)
        fn, fb = (fx, 1) if fx > fo else (fo, 0)
        hn = max(d, en, fn)
        hd = 0 if hn == 0 else 1 if hn == d else 2 if hn == en else 3
        if want_dir:
            dirs.append(hd | eb << 2 | fb << 3)
        if hn > best:
            best, bi = hn, i
        hdiag = hleft
        h[i], e[i] = hn, en
        hup, fup = hn, fn
    return best, bi, dirs


def ref_dp(ref, q, p):
    """the textbook Gotoh matrices (-inf boundaries, no floors): H as a (m, n) array"""
    NEG = -10 ** 9
    m, n = len(q), len(ref)
    H = np.zeros((m + 1, n + 1), np.int64)
    E = np.full((m + 1, n + 1), NEG, np.int64)
    F = np.full((m + 1, n + 1), NEG, np.int64)
    goe, ge = p["go"] + p["ge"], p["ge"]
    for i in range(1, m + 1):
        for j in range(1, n + 1):
            E[i, j] = max(H[i, j - 1] - goe, E[i, j - 1] - ge)
            F[i, j] = max(H[i - 1, j] - goe, F[i - 1, j] - ge)
            qi, rj = q[i - 1], ref[j - 1]
            s = -p["mn"] if qi == 4 else (p["ma"] if qi == rj else -p["mi"])
            H[i, j] = max(0, H[i - 1, j - 1] + s, E[i, j], F[i, j])
    return H[1:, 1:]


# ---- the C version ---------------------------------------------------------------------------------
_LIB = None


def lib():
    global _LIB
    if _LIB is None:
        src = os.path.join(HERE, "dn_fast.c")
        so = os.path.join(HERE, "build", "dn_fast.so")
        if not os.path.exists(so) or os.path.getmtime(so) < os.path.getmtime(src):
            os.makedirs(os.path.dirname(so), exist_ok=True)
            subprocess.run(["gcc", "-O2", "-shared", "-fPIC", "-o", so, src], check=True)
        L = ctypes.CDLL(so)
        ip = ctypes.POINTER(ctypes.c_int)
        L.dn_scan.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_void_p] + \
            [ctypes.c_int] * 6 + [ip]
        L.dn_window.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_void_p] + \
            [ctypes.c_int] * 6 + [ctypes.c_void_p, ip]
        _LIB = L
    return _LIB


def _cargs(q, p):
    return [len(q), p["ma"], p["mi"], p["go"], p["ge"], p["mn"]]


def scan(ref, rs, re, q, p, fast=True):
    """the search pass -> (s1, s2, i1, j1)"""
    m = len(q)
    if fast:
        ref = np.ascontiguousarray(ref, np.uint8)
        qa = np.ascontiguousarray(q, np.uint8)
        out = (ctypes.c_int * 4)()
        lib().dn_scan(ref.ctypes.data, rs, re, qa.ctypes.data, *_cargs(q, p), out)
        return tuple(out)
    h, e = [0] * m, [0] * m
    s1 = s2 = i1 = j1 = 0
    for j in range(rs, re):
        b, bi, _ = column(q, int(ref[j]), p, h, e)
        far = j > j1 + m
        if b > s1:
            if far:
                s2 = s1
            s1, i1, j1 = b, bi, j
        elif far and b > s2:
            s2 = b
    return s1, s2, i1, j1


def window(ref, j0, j1, q, p, fast=True):
    """the window pass -> (dir (n, m) uint8, last column best, its row)"""
    m, n = len(q), j1 - j0 + 1
    if fast:
        ref = np.ascontiguousarray(ref, np.uint8)
        qa = np.ascontiguousarray(q, np.uint8)
        d = np.zeros((n, m), np.uint8)
        out = (ctypes.c_int * 2)()
        lib().dn_window(ref.ctypes.data, j0, j1, qa.ctypes.data, *_cargs(q, p), d.ctypes.data, out)
        return d, out[0], out[1]
    h, e = [0] * m, [0] * m
    d = np.zeros((n, m), np.uint8)
    b = bi = 0
    for j in range(j0, j1 + 1):
        b, bi, dirs = column(q, int(ref[j]), p, h, e, True)
        d[j - j0] = dirs
    return d, b, bi


def traceback(d, q, wref, i1, jn):
    """-> (ops in reverse order (op codes 0..3), i_start, j_start (window column))"""
    i, j, st = i1, jn, "H"
    ops = []
    while i >= 0 and j >= 0:
        v = int(d[j, i])
        if st == "H":
            hd = v & 3
            if hd == 0:
                break
            if hd == 1:
                ops.append(0 if q[i] == wref[j] else 1)
                i, j = i - 1, j - 1
            else:
                st = "E" if hd == 2 else "F"
        elif st == "E":
            ops.append(3)
            st = "E" if v >> 2 & 1 else "H"
            j -= 1
        else:
            ops.append(2)
            st = "F" if v >> 3 & 1 else "H"
            i -= 1
    return ops, i + 1, j + 1


def runs_of(ops_rev):
    """reverse-order ops -> forward runs [(op, len)]"""
    runs = []
    for o in reversed(ops_rev):
        if runs and runs[-1][0] == o:
            runs[-1][1] += 1
        else:
            runs.append([o, 1])
    return [tuple(r) for r in runs]


# ---- a whole query ---------------------------------------------------------------------------------
def search(ref, reflen, qy, fast=True):
    """ref: codes (len >= reflen); qy: dict(q codes, p scoring, fwd, rev, align, rs, rlen, id).
    -> the result dict, as the board's result datagram carries it (plus internals for the tests)"""
    q = np.asarray(qy["q"], np.uint8)
    p = qy["p"]
    m = len(q)
    rs = min(qy.get("rs", 0), reflen)
    rl = qy.get("rlen", 0)
    re = reflen if rl == 0 else min(reflen, rs + rl)
    fwd, rev = qy.get("fwd", True), qy.get("rev", False)
    if not fwd and not rev:
        fwd = True
    res = {}
    for name, want, qq in (("f", fwd, q), ("r", rev, revcomp(q))):
        if want:
            res[name] = scan(ref, rs, re, qq, p, fast) if re > rs else (0, 0, 0, 0)
    if "f" in res and "r" in res:
        wr = res["r"][0] > res["f"][0]
        win, lose = (res["r"], res["f"]) if wr else (res["f"], res["r"])
        s2 = max(win[1], lose[0])
    else:
        wr = "r" in res
        win = res["r" if wr else "f"]
        s2 = win[1]
    s1, _, i1, j1 = win
    out = dict(id=qy.get("id", 0), found=s1 > 0, rev=wr, clipped=False, trunc=False, aligned=False,
               score=s1, second=s2, ref_start=0, ref_end=j1, q_start=0, q_end=i1, runs=[],
               cells=m * (re - rs) * (int(fwd) + int(rev)), m=m, rs=rs, re=re, passes=int(fwd) + int(rev))
    if s1 > 0 and qy.get("align", True):
        qq = revcomp(q) if wr else q
        j0 = max(rs, j1 - WIN + 1)
        d, lb, _ = window(ref, j0, j1, qq, p, fast)
        wref = np.asarray(ref[j0:j1 + 1], np.uint8)
        ops, i_s, j_s = traceback(d, qq, wref, i1, j1 - j0)
        runs = runs_of(ops)
        out.update(aligned=True, clipped=lb != s1, ref_start=j0 + j_s, q_start=i_s,
                   trunc=len(runs) > RMAX, runs=runs[:RMAX], runs_all=runs, j0=j0, nops=len(ops))
    return out


def rescore(runs, q, ref, ref_start, q_start, p):
    """the score of an alignment given as runs (checks a result against itself)"""
    i, j, s = q_start, ref_start, 0
    for op, n in runs:
        if op in (0, 1):
            for _ in range(n):
                qi, rj = int(q[i]), int(ref[j])
                if op == 0:
                    assert qi == rj and qi != 4, (i, j)
                else:
                    assert qi != rj or qi == 4, (i, j)
                s += -p["mn"] if qi == 4 else (p["ma"] if qi == rj else -p["mi"])
                i, j = i + 1, j + 1
        else:
            s -= p["go"] + n * p["ge"]
            if op == 2:
                i += n
            else:
                j += n
    return s, i - 1, j - 1


def cigar(res, m):
    """SAM CIGAR string (soft clips for the unaligned query ends, = and X merged into M)"""
    if not res["aligned"]:
        return "*"
    out = []
    if res["q_start"]:
        out.append((res["q_start"], "S"))
    for op, n in res["runs"]:
        c = "M" if op < 2 else OPS[op]
        if out and out[-1][1] == c:
            out[-1] = (out[-1][0] + n, c)
        else:
            out.append((n, c))
    tail = m - 1 - res["q_end"]
    if tail:
        out.append((tail, "S"))
    return "".join("%d%s" % t for t in out)


def pretty(res, q, ref):
    """the alignment as three text lines (reference, bars, query)"""
    qq = revcomp(q) if res["rev"] else np.asarray(q)
    i, j = res["q_start"], res["ref_start"]
    a, b, c = [], [], []
    for op, n in res["runs"]:
        for _ in range(n):
            if op < 2:
                a.append(LET[ref[j]]); c.append(LET[qq[i]]); b.append("|" if op == 0 else " ")
                i, j = i + 1, j + 1
            elif op == 2:
                a.append("-"); c.append(LET[qq[i]]); b.append(" ")
                i += 1
            else:
                a.append(LET[ref[j]]); c.append("-"); b.append(" ")
                j += 1
    return "".join(a), "".join(b), "".join(c)


# ---- the protocol (dna/README.md) ------------------------------------------------------------------
# PC -> board, UDP port PORT. Every datagram starts 'D' 'N' <type>:
#   'W' write reference:  [3] 0, [4..7] first base (a multiple of 4, big-endian), [8..] packed bases
#                          (4 a byte, the first in bits 7:6), up to 1400 bytes -> ack
#   'L' reference length: [3] 0, [4..7] bases -> ack
#   'Q' query:            [3] flags (bit 0 forward, bit 1 reverse strand (neither = forward), bit 2
#                          no alignment), [4,5] id, [6] ma [7] mi [8] go [9] ge [10] mn, [11] m
#                          (1..NPE), [12..15] region start, [16..19] region length (0 = to the end),
#                          [20..] the m query letters (ASCII) -> result
#   'S' statistics -> statistics reply
# Board -> PC, from PORT to the sender's address and port:
#   'D' 'N' 'a' ack: [3] the request's type, [4..7] its first base / length, [8,9] bytes written
#   'D' 'N' 'r' result: [3] flags (0 found, 1 reverse, 2 clipped, 3 runs truncated, 4 aligned),
#        [4,5] id, [6,7] score, [8,9] second, [10..13] ref start, [14..17] ref end (0-based,
#        inclusive), [18] query start, [19] query end, [20..23] engine clocks, [24,25] runs, then
#        each run as 2 bytes: op << 14 | length (op 0 '=', 1 'X', 2 'I', 3 'D')
#   'D' 'N' 's' statistics: NSTAT 32-bit counters (STATS)
QHDR = 20
STATS = ["datagrams", "bad_datagrams", "ref_bytes", "ref_length", "queries", "results", "good_hits",
         "cells_lo", "cells_hi", "busy_clocks", "last_clocks", "clipped", "rx_wait", "stack_drop_bad",
         "config", "ref_capacity"]
NSTAT = len(STATS)


def be(v, n):
    return int(v).to_bytes(n, "big")


def dg_write(first_base, data):
    assert first_base % 4 == 0 and len(data) <= 1400
    return b"DNW\x00" + be(first_base, 4) + bytes(data)


def dg_length(n):
    return b"DNL\x00" + be(n, 4)


def dg_query(qy):
    q = qy["qs"] if "qs" in qy else "".join(LET[c] for c in qy["q"])
    p = qy["p"]
    fl = int(qy.get("fwd", True)) | int(qy.get("rev", False)) << 1 | int(not qy.get("align", True)) << 2
    return (b"DNQ" + bytes([fl]) + be(qy.get("id", 0), 2) +
            bytes([p["ma"], p["mi"], p["go"], p["ge"], p["mn"], len(q)]) +
            be(qy.get("rs", 0), 4) + be(qy.get("rlen", 0), 4) + q.encode())


def parse_result(pl):
    assert pl[:3] == b"DNr", pl[:4]
    f = pl[3]
    n = int.from_bytes(pl[24:26], "big")
    runs = [(int.from_bytes(pl[26 + 2 * k:28 + 2 * k], "big") >> 14,
             int.from_bytes(pl[26 + 2 * k:28 + 2 * k], "big") & 0x3FFF) for k in range(n)]
    assert len(pl) == 26 + 2 * n, (len(pl), n)
    return dict(found=bool(f & 1), rev=bool(f & 2), clipped=bool(f & 4), trunc=bool(f & 8),
                aligned=bool(f & 16), id=int.from_bytes(pl[4:6], "big"),
                score=int.from_bytes(pl[6:8], "big"), second=int.from_bytes(pl[8:10], "big"),
                ref_start=int.from_bytes(pl[10:14], "big"), ref_end=int.from_bytes(pl[14:18], "big"),
                q_start=pl[18], q_end=pl[19], clocks=int.from_bytes(pl[20:24], "big"), runs=runs)


def parse_stats(pl):
    assert pl[:3] == b"DNs" and len(pl) == 3 + 4 * NSTAT, pl[:4]
    v = [int.from_bytes(pl[3 + 4 * k:7 + 4 * k], "big") for k in range(NSTAT)]
    d = dict(zip(STATS, v))
    d["cells"] = d["cells_lo"] | d["cells_hi"] << 32
    return d


RESULT_KEYS = ("found", "rev", "clipped", "trunc", "aligned", "id", "score", "second", "ref_start", "ref_end",
               "q_start", "q_end", "runs")


def same(a, b):
    """result fields the board sends, compared -> list of differences"""
    return ["%s %r vs %r" % (k, a[k], b[k]) for k in RESULT_KEYS if a[k] != b[k]]


# ---- the whole board: requests in, answers out, and what the screen shows --------------------------------
def result_payload(r, clocks=0):
    fl = int(r["found"]) | int(r["rev"]) << 1 | int(r["clipped"]) << 2 | int(r["trunc"]) << 3 | int(r["aligned"]) << 4
    out = (b"DNr" + bytes([fl]) + be(r["id"], 2) + be(r["score"], 2) + be(r["second"], 2) + be(r["ref_start"], 4) +
           be(r["ref_end"], 4) + bytes([r["q_start"], r["q_end"]]) + be(clocks, 4) + be(len(r["runs"]), 2))
    return out + b"".join(be(op << 14 | n, 2) for op, n in r["runs"])


def bin_shift(reflen):
    return 0 if reflen <= 512 else max(0, (reflen - 1).bit_length() - 9)


class Board:
    """the board as the PC sees it (dn_cmd, dn_engine, dn_tx); apply() takes one datagram's payload and
    returns the answer's payload (or None)"""

    def __init__(self, ref_aw=REF_AW):
        self.cap = 1 << ref_aw
        self.mem = bytearray(self.cap // 4)
        self.reflen = 0
        self.cov = [[0, 0] for _ in range(512)]
        self.last_bin = None
        self.last = None
        self.cnt = dict(datagrams=0, bad_datagrams=0, ref_bytes=0, queries=0, results=0, good_hits=0,
                        cells=0, clipped=0)

    def ref(self):
        return unpack(self.mem, self.reflen)

    def _bad(self):
        self.cnt["bad_datagrams"] += 1
        return None

    def apply(self, pl, fast=True):
        pl = bytes(pl)
        if len(pl) < 3 or pl[:2] != b"DN" or pl[2:3] not in (b"W", b"L", b"Q", b"S"):
            return self._bad()
        t = pl[2:3]
        if t == b"S":
            self.cnt["datagrams"] += 1
            return "stats"
        if len(pl) < 8:
            return self._bad()
        w = int.from_bytes(pl[4:8], "big")
        if t == b"W":
            data = pl[8:]
            if data:
                if w % 4 or w >= self.cap:
                    return self._bad()
                for k, v in enumerate(data):
                    a = w // 4 + k
                    if k >= 1400 or a >= self.cap // 4:
                        return self._bad()
                    self.mem[a] = v
            self.cnt["datagrams"] += 1
            self.cnt["ref_bytes"] += len(data)
            return b"DNaW" + be(w, 4) + be(len(data), 2)
        if t == b"L":
            if len(pl) != 8 or w > self.cap:
                return self._bad()
            self.cnt["datagrams"] += 1
            self.reflen = w
            self.cov = [[0, 0] for _ in range(512)]
            self.last_bin = None
            return b"DNaL" + be(w, 4) + be(0, 2)
        # 'Q'
        if len(pl) < QHDR or max(pl[7:11]) > 31:
            return self._bad()
        m = pl[11]
        if pl[6] > 15 or not 1 <= m <= NPE or len(pl) != QHDR + m:
            return self._bad()
        self.cnt["datagrams"] += 1
        fl = pl[3]
        qy = dict(q=query_codes(pl[QHDR:].decode("latin-1")), id=int.from_bytes(pl[4:6], "big"),
                  p=dict(ma=pl[6], mi=pl[7], go=pl[8], ge=pl[9], mn=pl[10]),
                  fwd=bool(fl & 1), rev=bool(fl & 2), align=not fl & 4,
                  rs=int.from_bytes(pl[12:16], "big"), rlen=int.from_bytes(pl[16:20], "big"))
        r = search(self.ref(), self.reflen, qy, fast)
        self.cnt["queries"] += 1
        self.cnt["results"] += 1
        self.cnt["cells"] += r["cells"]
        self.cnt["clipped"] += int(r["clipped"])
        if r["found"] and 2 * r["score"] >= m * qy["p"]["ma"]:
            self.cnt["good_hits"] += 1
            b = r["ref_end"] >> bin_shift(self.reflen)
            self.cov[b][int(r["rev"])] = min(255, self.cov[b][int(r["rev"])] + 1)
            self.last_bin = b
        self.last = r
        self._lastq = qy["q"]
        self._allruns = r.get("runs_all", [])
        return r

    def screen(self, cps=0, clocks=0):
        """the VGA picture (480, 640) of 12-bit colours, as dn_vga draws it"""
        sys_path_gfx()
        import dn_font as F
        import dn_screen as S
        r = self.last
        val = dict(reflen=self.reflen, queries=self.cnt["queries"], good=self.cnt["good_hits"], clocks=clocks,
                   cells=self.cnt["cells"], cps=cps, span=512 << bin_shift(self.reflen))
        if r is not None:
            val.update(id=r["id"], score=r["score"], second=r["second"], ref_start1=r["ref_start"] + 1,
                       ref_end1=r["ref_end"] + 1, q_start1=r["q_start"] + 1, q_end1=r["q_end"] + 1)
        else:
            val.update(id=0, score=0, second=0, ref_start1=1, ref_end1=1, q_start1=1, q_end1=1)
        cells = {}                                  # (row, col) -> (code, colour)
        for (rr, cc), lst in S.static_cells().items():
            code, col, cond = lst[0]
            if cond == 0 or (cond == 1 and r is not None and not r["found"]) or \
                    (cond == 2 and r is not None and r["clipped"]):
                cells[(rr, cc)] = (code, S.COLOUR[col])
        for (rr, cc), (v, d, u) in S.number_cells().items():
            s = "%015d" % val[S.VALUES[v]]
            digs = [int(c) for c in reversed(s)]
            if digs[d] or any(digs[d + 1:]) or u:
                cells[(rr, cc)] = (F.code(str(digs[d])), 0xFFF)
            else:
                cells.pop((rr, cc), None)
        cells[S.STRAND] = (F.code("-" if r is not None and r["rev"] else "+"), 0xFFF)
        txt = self.text_lines()
        for rr, (blk, line) in S.ALIGN_ROWS.items():
            for c in range(S.ALIGN_W):
                ch, cls = txt[blk][line][c]
                cells[(rr, S.ALIGN_COL + c)] = (F.code(ch), S.TXT_COLOUR[cls])
        img = np.zeros((480, 640), np.int64)
        for (rr, cc), (code, col) in cells.items():
            if code == 0:
                continue
            ch = F.FONT_ORDER[code]
            for fy, bits in enumerate(F.rows(ch)):
                for fx in range(8):
                    if bits >> (7 - fx) & 1:
                        img[rr * 16 + 2 * fy:rr * 16 + 2 * fy + 2, cc * 8 + fx] = col
        for b in range(S.PLOT_W):
            hf = min(self.cov[b][0], 128)
            hr = min(self.cov[b][1], 128 - hf)
            for h in range(S.PLOT_H):
                c = S.PLOT_F if h < hf else S.PLOT_R if h < hf + hr else \
                    S.PLOT_CUR if self.last_bin == b else S.PLOT_BG
                img[S.PLOT_Y + S.PLOT_H - 1 - h, S.PLOT_X + b] = c
        return img

    def text_lines(self):
        """the text memory: [block][line][col] = (char, class)"""
        out = [[[(" ", 0)] * 76 for _ in range(3)] for _ in range(2)]
        r = self.last
        if r is None or not r["aligned"]:
            return out
        ref = self.ref()
        q = self._lastq
        qq = revcomp(q) if r["rev"] else q
        i, j, c = r["q_start"], r["ref_start"], 0
        for op, n in self._allruns:
            for _ in range(n):
                if c >= 152:
                    return out
                blk, col = divmod(c, 76)
                if op == 0:
                    cs = [(LET[ref[j]], 1), ("|", 1), (LET[qq[i]], 1)]
                elif op == 1:
                    cs = [(LET[ref[j]], 2), (" ", 0), (LET[qq[i]], 2)]
                elif op == 2:
                    cs = [("-", 3), (" ", 0), (LET[qq[i]], 3)]
                else:
                    cs = [(LET[ref[j]], 3), (" ", 0), ("-", 3)]
                for line in range(3):
                    out[blk][line][col] = cs[line]
                if op != 3:
                    i += 1
                if op != 2:
                    j += 1
                c += 1
        return out


def sys_path_gfx():
    import sys
    g = os.path.join(HERE, "..", "gfx")
    if g not in sys.path:
        sys.path.insert(0, g)

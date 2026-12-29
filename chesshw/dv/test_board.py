"""Whole-board tests: nexys_a7_chess_top in Verilator with only its pins driven.

    python3 -m pytest -q chesshw/dv/test_board.py        (make -C chesshw board)

A PS/2 keyboard model types on the keyboard pins, a PC talks on the UART pins, the VGA pins
are captured into a picture. The board's own moves are checked against the reference model:
a search stopped by its clock-cycle limit is the same as a search stopped by a node limit of
the node count it reports, so ch_fast must find the same move with that limit.
"""
import os
import struct
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, HERE)
from positions import fast, M          # noqa: E402
from test_engine import build as _build, BUILD   # noqa: E402

THINK_Q = 30000                         # level-0 think time in the simulation, clocks
SRCS = [os.path.join(ROOT, "rtl", l.strip()) for l in open(os.path.join(ROOT, "rtl", "board.f")) if l.strip()] + \
    [os.path.join(ROOT, "board", "nexys_a7_chess_top.sv"), os.path.join(HERE, "tb", "chess_board_tb.sv")]

SC = {"up": "E0 75", "down": "E0 72", "left": "E0 6B", "right": "E0 74", "enter": "5A", "space": "29",
      "esc": "76", "back": "66", "q": "15", "r": "2D", "b": "32", "n": "31", "f1": "05", "f2": "06",
      "f3": "04", "f4": "0C", "a": "1C"}


def _build_board():
    obj = os.path.join(BUILD, "obj_chess_board_tb")
    exe = os.path.join(obj, "Vchess_board_tb")
    deps = SRCS + [os.path.join(ROOT, "rtl", "ch_tables.svh"), os.path.join(ROOT, "rtl", "ch_art.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
        return exe
    os.makedirs(obj, exist_ok=True)
    cmd = ["verilator", "--binary", "--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-INITIALDLY", "-DTHINK_Q=%d" % THINK_Q,
           "-I" + os.path.join(ROOT, "rtl"), "--top-module", "chess_board_tb", "--Mdir", obj,
           "-o", "Vchess_board_tb"] + SRCS
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


class Script:
    def __init__(self):
        self.L = []

    def key(self, *names):
        for nm in names:
            codes = SC[nm].split()
            for c in codes:
                self.L.append("K " + c)
            # release: F0 before the last byte (after E0 for extended keys)
            for c in codes[:-1]:
                self.L.append("K " + c)
            self.L.append("K F0")
            self.L.append("K " + codes[-1])
        return self

    def uart(self, data):
        for b in data:
            self.L.append("U %02x" % b)
        return self

    def idle(self):
        self.L.append("I")
        return self

    def wait(self, n):
        self.L.append("W %d" % n)
        return self

    def sw(self, v):
        self.L.append("S 0 %x" % v)
        return self

    def button(self, n):
        self.L.append("B %d" % n)
        return self

    def frame(self, path):
        self.L.append("F " + path)
        return self

    def dump(self):
        self.L.append("D")
        return self


def pos_packet(fen, cmd=b"P"):
    p = M.from_fen(fen)
    body = bytes(p.b) + bytes([p.stm | (p.castle << 1), (0x80 | p.ep) if p.ep >= 0 else 0])
    if cmd == b"P":
        body += bytes([p.hm])
    return cmd + body + bytes([sum(body) & 0xFF])


def hist_packets(fens):
    return b"".join(pos_packet(f, b"H") for f in fens)


def go_packet(depth, nodes=0, cyc256=0):
    body = bytes([depth]) + struct.pack("<II", nodes, cyc256)
    return b"G" + body + bytes([sum(body) & 0xFF])


def perft_packet(depth):
    return b"T" + bytes([depth, depth])


def run_board(name, script):
    exe = _build_board()
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    fin, fout = os.path.join(d, "in.txt"), os.path.join(d, "out.txt")
    open(fin, "w").write("\n".join(script.L) + "\n")
    r = subprocess.run([exe, "+in=" + fin, "+out=" + fout], cwd=d, capture_output=True, text=True, timeout=7200)
    assert "DONE" in r.stdout, r.stdout[-3000:] + r.stderr[-3000:]
    rx, dumps, frames = bytearray(), [], []
    for line in open(fout):
        f = line.split()
        if f[0] == "R":
            rx.append(int(f[1], 16))
        elif f[0] == "D":
            dumps.append(parse_dump(f))
        elif f[0] == "F":
            frames.append((f[1], int(f[2]), int(f[3])))
    return bytes(rx), dumps, frames


def parse_dump(f):
    d = dict(board=[int(c, 16) for c in f[1]], stm=int(f[2]), castle=int(f[3]), ep=int(f[5]) if f[4] == "1" else -1)
    for kv in f[6:]:
        k, v = kv.split("=")
        d[k] = v
    return d


def dump_fen(d):
    p = M.Pos(d["board"], d["stm"], d["castle"], d["ep"], int(d.get("hm", 0)))
    return M.to_fen(p)


def parse_packets(rx):
    """board -> PC bytes into packets"""
    out, i = [], 0
    while i < len(rx):
        c = chr(rx[i])
        if c in "IB":
            b = rx[i:i + 16]
            assert len(b) == 16 and sum(b[1:15]) & 0xFF == b[15], b
            depth, score, nodes = b[1], struct.unpack("<h", b[2:4])[0], struct.unpack("<I", b[4:8])[0]
            cyc = int.from_bytes(b[8:13], "little")
            m16 = struct.unpack("<H", b[13:15])[0]
            mv = (m16 & 63, (m16 >> 6) & 63, (m16 >> 12) & 3, m16 >> 15)
            out.append((c, depth, score, nodes, cyc, mv))
            i += 16
        elif c == "R":
            b = rx[i:i + 12]
            assert sum(b[1:11]) & 0xFF == b[11]
            out.append(("R", int.from_bytes(b[1:6], "little"), int.from_bytes(b[6:11], "little")))
            i += 12
        elif c == "V":
            out.append(("V", rx[i:i + 12].decode()))
            i += 12
        else:
            out.append((c,))
            i += 1
    return out


def check_engine_move(fen_before, move, nodes):
    """the board's timed move == the model's move with a node limit of the reported nodes"""
    want = fast().search(fen_before, 48, nodes)
    p = M.from_fen(fen_before)
    assert M.uci_str(p, move) == want[0], (fen_before, move, want)


def test_keyboard_game():
    """play 1. e4 from the keyboard, the engine answers; a piece with no moves can't be picked;
    take back; the buttons move the cursor; 7-seg and LEDs"""
    s = Script().idle().dump()
    s.key("a", "enter").idle().dump()                  # a key that does nothing; e2 picked up
    s.key("up", "up", "enter").idle().dump()           # e2-e4, engine replies
    s.key("left", "left", "left", "left", "down", "down", "down", "enter").idle().dump()   # a1 rook: no moves
    s.key("back").idle().dump()                        # take back e4 and the reply
    s.button(3).button(1).idle().dump()                # buttons: up, left
    r, dumps, _ = run_board("kbd", s)
    d0, d1, d2, d3, d4, d5 = dumps
    assert dump_fen(d0) == M.START_FEN and d0["nlegal"] == "20" and d0["cur"] == "12"
    assert d1["sel"] == "1,12" and d1["tgt"] == "%016x" % ((1 << 20) | (1 << 28))
    # after e2e4 the engine (black) moved: its move must be the model's move
    p = M.make(M.from_fen(M.START_FEN), (12, 28, 0))
    res = tuple(int(x) for x in d2["res"].split(","))
    assert res[0] == 1
    check_engine_move(M.to_fen(p), res[1:], int(d2["nodes"]))
    q = M.make(p, res[1:])
    assert dump_fen(d2) == M.to_fen(q)
    assert d2["last"] == "1,%d,%d,%d" % res[1:]
    assert d3["cur"] == "0" and d3["sel"].startswith("0,")
    assert dump_fen(d4) == M.START_FEN and d4["last"].startswith("0,")
    assert d5["cur"] == "8"                            # from a1: up -> a2, left stays on the a-file


KIWI = "r3k2r/p1ppqpb1/bn2pnp1/3PN3/1p2P3/2N2Q1p/PPPBBPPP/R3K2R w KQkq - 0 1"


def test_uart_link():
    """version, a bad checksum, position, perft, a depth-limited search (== model, every
    iteration), a node-limited one, and stop"""
    mid = "r1bq1rk1/pp2bppp/2n1pn2/3p4/2PP4/2N1PN2/PP3PPP/R2QKB1R w KQ - 0 8"
    s = Script().idle()
    s.uart(b"V").wait(20000)
    bad = bytearray(pos_packet(M.START_FEN))
    bad[-1] ^= 1
    s.uart(bad).wait(5000)
    s.uart(pos_packet(KIWI)).idle().dump()
    s.uart(perft_packet(3)).idle()
    s.uart(pos_packet(mid)).idle()
    s.uart(go_packet(4)).idle()
    s.uart(go_packet(30, nodes=3000)).idle()
    s.uart(go_packet(30)).wait(150000).uart(b"S").idle().wait(30000)
    rx, dumps, _ = run_board("link", s)
    pk = parse_packets(rx)
    assert pk[0] == ("V", "VJFPU-CHESS1")
    assert pk[1] == ("E",) and pk[2] == ("K",)
    assert dump_fen(dumps[0]) == KIWI and dumps[0]["link"] == "1" and dumps[0]["nlegal"] == "48"
    assert pk[3][0] == "R" and pk[3][1] == 97862
    assert pk[4] == ("K",)
    rest = pk[5:]
    # depth 4: an 'I' per iteration then 'B', all equal to the model
    want = M.search(M.from_fen(mid), 4)
    its = [x for x in rest[:5] if x[0] == "I"]
    assert [(x[1], x[2], x[3], M.uci_str(M.from_fen(mid), x[5][:3])) for x in its] == \
        [(d, sc, n, M.uci_str(M.from_fen(mid), m)) for d, sc, n, m in want["iters"]]
    b = rest[4]
    assert b[0] == "B" and (b[1], b[2], b[3]) == (want["depth"], want["score"], want["nodes"])
    # node limit 3000
    rest = rest[5:]
    bi = [i for i, x in enumerate(rest) if x[0] == "B"]
    b = rest[bi[0]]
    w = fast().search(mid, 30, 3000)
    assert (M.uci_str(M.from_fen(mid), b[5][:3]), b[2], b[1], b[3]) == w
    # stop: a 'B' comes back with a legal move, long before the depth limit
    b = rest[bi[1]]
    assert b[0] == "B" and b[5][3] == 1 and b[5][:3] in M.legal_moves(M.from_fen(mid)) and b[1] < 30
    check_engine_move(mid, b[5][:3], b[3])


def test_promotion_mate_screen():
    """a position from the link, then back to keyboard play (Esc); promote to a knight
    with N; the engine mates; mate and stalemate on screen; a VGA frame from the pins"""
    promo = "8/P6k/8/7p/8/8/6K1/8 w - - 0 1"     # (the black pawn: K+N v K alone would be a dead draw)
    mated = "R5k1/5ppp/8/8/8/8/5PPP/6K1 b - - 0 1"
    stale = "7k/5Q2/6K1/8/8/8/8/8 b - - 0 1"
    s = Script().idle()
    s.uart(pos_packet(promo)).idle()
    s.key("esc").idle().dump()                                  # leave link mode: keyboard plays white
    # cursor e2 (12) -> a7 (48): left x4, up x5
    s.key("left", "left", "left", "left", "up", "up", "up", "up", "up", "enter", "up", "n").idle().dump()
    s.uart(pos_packet(mated)).idle().dump()
    s.uart(pos_packet(stale)).idle().dump()
    s.uart(pos_packet("r1bqkb1r/pppp1ppp/2n2n2/4p2Q/2B1P3/8/PPPP1PPP/RNB1K1NR w KQkq - 4 4")).idle()
    s.key("esc").idle()                                         # keyboard has white
    s.key("f3").idle().dump()                                    # F3: the engine plays white: Qxf7#
    s.key("f4").frame("mate.ppm").dump()
    rx, dumps, frames = run_board("promo", s)
    d0, d1, d2, d3, d4, d5 = dumps
    assert d0["link"] == "0" and d0["human"] == "0" and dump_fen(d0) == promo
    p = M.make(M.from_fen(promo), (48, 56, 1))
    assert dump_fen(d1).split()[0].startswith("N")              # a white knight on a8
    res = tuple(int(x) for x in d1["res"].split(","))
    check_engine_move(M.to_fen(p), res[1:], int(d1["nodes"]))
    assert d2["over"] == "1" and d2["chk"] == "1" and d2["nlegal"] == "0"
    assert d3["over"] == "1" and d3["chk"] == "0"
    assert d4["over"] == "1" and d4["chk"] == "1" and d4["last"] == "1,39,53,0"    # Qh5xf7#
    assert int(d4["score"]) == M.MATE - 1
    name, hsn, lines = frames[0]
    assert lines == 480 and hsn == 513
    img = open(os.path.join(BUILD, "promo", name), "rb").read()
    hdr = b"P6\n640 480\n255\n"
    assert img.startswith(hdr) and len(img) == len(hdr) + 640 * 480 * 3
    px = lambda x, y: tuple(img[len(hdr) + 3 * (640 * y + x): len(hdr) + 3 * (640 * y + x) + 3])
    assert px(5, 5) == (0x33, 0x44, 0x55)                       # background
    # flipped board: the top-left square is h1 (light) and holds nothing at its corner
    assert px(50, 60) == (0xEE, 0xDD, 0xBB)
    assert px(50 + 48, 60) == (0xBB, 0x88, 0x55)


def rescue_game():
    """a queen for a rook down, white has played Kh2 Qc5 Kh1 Qc4: Kh2 repeats"""
    p = M.from_fen("7k/8/8/8/2q5/8/8/R6K w - - 0 1")
    game = [p]
    for m in ((7, 15, 0), (26, 34, 0), (15, 7, 0), (34, 26, 0)):
        game.append(M.make(game[-1], m))
    return M.to_fen(game[-1]), [M.to_fen(q) for q in game[:-1]]


def test_draw_rules():
    """draws on the board: threefold repetition, fifty-move rule, dead position (screen and
    game over); the engine uses the game history sent with H packets; and the link: a stop
    that comes while a search waits to start, a command cut short (dropped after the byte
    timeout, the next command works)"""
    fen, hist = rescue_game()
    s = Script().idle()
    # the same position three times: the root and 4 and 8 plies back
    three = hist + [fen]
    g = [M.from_fen(three[0])]
    for m in ((7, 15, 0), (26, 34, 0), (15, 7, 0), (34, 26, 0)) * 2:
        g.append(M.make(g[-1], m))
    s.uart(hist_packets([M.to_fen(q) for q in g[:-1]]) + pos_packet(M.to_fen(g[-1]))).idle().dump()
    s.uart(pos_packet("7k/8/8/8/8/8/8/R6K w - - 100 80")).idle().dump()        # fifty moves
    s.uart(pos_packet("7k/8/8/8/8/8/8/R6K w - - 99 80")).idle().dump()         # not yet
    s.uart(pos_packet("7k/8/8/8/8/8/2B5/6K1 w - - 0 80")).idle().dump()        # KB v K
    # the engine with and without the history: the repetition saves white
    s.uart(hist_packets(hist) + pos_packet(fen)).idle().dump()
    s.uart(go_packet(4)).idle()
    s.uart(pos_packet(fen)).idle()
    s.uart(go_packet(4)).idle()
    # stop while queued: a long perft runs, a search is asked for, then stopped before it starts
    s.uart(pos_packet(KIWI)).idle()
    s.uart(perft_packet(3) + go_packet(0) + b"S").idle()
    # a 'P' cut short, a pause longer than the byte timeout, then V
    s.uart(pos_packet(KIWI)[:20]).wait(1_000_200).uart(b"V").wait(20000)
    rx, dumps, _ = run_board("draws", s)
    d0, d1, d2, d3, d4 = dumps
    assert d0["over"] == "1" and d0["drawr"] == "1" and d0["nlegal"] != "0" and d0["hval"] == "8"
    assert d1["over"] == "1" and d1["drawr"] == "2"
    assert d2["over"] == "0" and d2["drawr"] == "0" and d2["hm"] == "99"
    assert d3["over"] == "1" and d3["drawr"] == "3"
    assert d4["over"] == "0" and d4["hval"] == "4" and d4["hm"] == "4"      # twice is not yet a draw
    pk = [x for x in parse_packets(rx) if x[0] in "BRV"]
    with_h, without = pk[0], pk[1]
    want = fast().search(fen, 4, 0, hist)
    assert (M.uci_str(M.from_fen(fen), with_h[5][:3]), with_h[2], with_h[1], with_h[3]) == want
    assert with_h[2] == 0 and with_h[5][:3] == (7, 15, 0)
    assert without[2] < -300
    assert pk[2][0] == "R" and pk[2][1] == 97862
    assert pk[3][0] == "B" and pk[3][5][3] == 1 and pk[3][1] <= 2        # stopped right after it started
    assert pk[4] == ("V", "VJFPU-CHESS1")

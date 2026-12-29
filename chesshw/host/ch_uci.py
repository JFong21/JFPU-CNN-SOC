#!/usr/bin/env python3
"""UCI engine front end for the chess computer: chess programs (GUIs, cutechess, python-chess,
another engine's match runner) talk UCI to this script, which talks to the board.

    python3 ch_uci.py --port COM6                  the board over its USB-UART (1 Mbaud)
    python3 ch_uci.py --port /dev/pts/5            the board simulation (make -C chesshw pty)
    python3 ch_uci.py --model --nps 3540000        the reference model (model/ch_fast) instead
                                                   of hardware: identical moves for the same
                                                   node limit; time becomes nodes at --nps

Before each "go" the game since the last capture or pawn move is sent to the board (H, one
per position, for the repetition rule), then the position (P), then the search request (G) with a
clock-cycle limit from the time control; the board's per-iteration reports (I) become "info"
lines and its final packet (B) the "bestmove". "stop" sends S. The protocol is described in
rtl/ch_link.sv. Needs python-chess (pip install chess) and, for --port, pyserial.
"""
import argparse
import os
import struct
import subprocess
import sys
import threading
import time

import chess

HERE = os.path.dirname(os.path.abspath(__file__))
MATE = 30000


def score_str(s):
    if abs(s) >= MATE - 64:
        plies = MATE - abs(s)
        return "mate %d" % ((plies + 1) // 2 if s > 0 else -((plies + 1) // 2))
    return "cp %d" % s


def move_uci(board, m16):
    f, t, pr, v = m16 & 63, (m16 >> 6) & 63, (m16 >> 12) & 3, m16 >> 15
    if not v:
        return None
    u = chess.square_name(f) + chess.square_name(t)
    p = board.piece_at(f)
    if p and p.piece_type == chess.PAWN and chess.square_rank(t) in (0, 7):
        u += "qnrb"[pr]
    return u


def board_ep(board):
    """the board marks en passant after every double push, whether a capture is possible or not"""
    if board.move_stack:
        last = board.peek()
        p = board.piece_at(last.to_square)
        if p and p.piece_type == chess.PAWN and abs(last.to_square - last.from_square) == 16:
            return (last.from_square + last.to_square) // 2
        return None
    return board.ep_square


def history(board):
    """the positions before board since the last capture or pawn move (at most 100), oldest
    first, as boards"""
    out, b = [], board.copy()
    while b.move_stack and len(out) < min(board.halfmove_clock, 100):
        b.pop()
        out.append(b.copy())
    return out[::-1]


def pos_packet(board, cmd=b"P"):
    b = bytearray(64)
    for sq, p in board.piece_map().items():
        b[sq] = p.piece_type | (8 if p.color == chess.BLACK else 0)
    cs = (1 if board.has_kingside_castling_rights(chess.WHITE) else 0) | \
         (2 if board.has_queenside_castling_rights(chess.WHITE) else 0) | \
         (4 if board.has_kingside_castling_rights(chess.BLACK) else 0) | \
         (8 if board.has_queenside_castling_rights(chess.BLACK) else 0)
    e = board_ep(board)
    ep = 0 if e is None else 0x80 | e
    body = bytes(b) + bytes([(0 if board.turn == chess.WHITE else 1) | (cs << 1), ep])
    if cmd == b"P":
        body += bytes([min(board.halfmove_clock, 127)])
    return cmd + body + bytes([sum(body) & 0xFF])


def model_fen(board):
    """FEN with the board's en passant convention"""
    f = board.fen().split()
    e = board_ep(board)
    f[3] = "-" if e is None else chess.square_name(e)
    return " ".join(f)


def go_packet(depth, nodes, cycles):
    body = bytes([depth]) + struct.pack("<II", nodes, min((cycles + 255) // 256, 0xFFFFFFFF))
    return b"G" + body + bytes([sum(body) & 0xFF])


class Board:
    """the hardware (or its simulation) behind a serial port"""
    def __init__(self, port, baud, clk_hz):
        import serial
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.clk = clk_hz
        self.lock = threading.Lock()
        time.sleep(0.02)                     # longer than the board's byte timeout: a command
        self.ser.reset_input_buffer()        # cut short earlier is dropped

    def _read(self, n, deadline=None):
        out = b""
        while len(out) < n:
            c = self.ser.read(n - len(out))
            out += c
            if not c and deadline and time.time() > deadline:
                raise TimeoutError("board did not answer")
        return out

    def hello(self):
        self.ser.write(b"V")
        return self._read(12, time.time() + 5).decode(errors="replace")

    def set_pos(self, board):
        data = b"".join(pos_packet(h, b"H") for h in history(board)) + pos_packet(board)
        for attempt in range(2):
            self.ser.write(data)
            r = self._read(1, time.time() + 5)
            if r == b"K":
                return
            time.sleep(0.02)                 # 'E' (bad sum): let the board drop the rest, retry
            self.ser.reset_input_buffer()
        raise IOError("board refused the position (%r)" % r)

    def search(self, board, depth, nodes, cycles, on_info):
        self.set_pos(board)
        self.ser.write(go_packet(depth, nodes, cycles))
        while True:
            c = self._read(1)
            pk = c + self._read(15)
            if sum(pk[1:15]) & 0xFF != pk[15]:
                raise IOError("bad packet from the board")
            d, s, n = pk[1], struct.unpack("<h", pk[2:4])[0], struct.unpack("<I", pk[4:8])[0]
            cyc = int.from_bytes(pk[8:13], "little")
            m16 = struct.unpack("<H", pk[13:15])[0]
            if c == b"I":
                on_info(d, s, n, cyc, m16)
            elif c == b"B":
                return d, s, n, cyc, m16

    def stop(self):
        self.ser.write(b"S")


class Model:
    """the C reference model: same moves as the hardware for the same node limit"""
    def __init__(self, nps, clk):
        exe = os.path.join(HERE, "..", "model", "ch_fast")
        src = exe + ".c"
        if not os.path.exists(exe) or os.path.getmtime(exe) < os.path.getmtime(src):
            subprocess.run(["cc", "-O2", "-o", exe, src], check=True)
        self.p = subprocess.Popen([exe, "serve"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        self.nps = nps
        self.clk = clk

    def hello(self):
        return "model"

    def search(self, board, depth, nodes, cycles, on_info):
        if cycles:
            lim = max(1, int(cycles / self.clk * self.nps))
            nodes = min(nodes, lim) if nodes else lim
        hist = ";".join(model_fen(h) for h in history(board))
        self.p.stdin.write("search|%s|%d|%d%s\n" % (model_fen(board), depth, nodes, "|" + hist if hist else ""))
        self.p.stdin.flush()
        r = self.p.stdout.readline().split()       # best <uci> <score> <depth> <nodes>
        mv = r[1]
        n = int(r[4])
        cyc = int(n / self.nps * self.clk)
        if mv == "0000":
            m16 = 0
        else:
            m = chess.Move.from_uci(mv)
            m16 = m.from_square | (m.to_square << 6) | ((("q", "n", "r", "b").index(mv[4]) if len(mv) > 4 else 0) << 12) | 0x8000
        return int(r[3]), int(r[2]), n, cyc, m16

    def stop(self):
        pass


def think_time(board, args, go):
    """clocks to think from a UCI go command"""
    if "movetime" in go:
        return int(go["movetime"] / 1000 * args.clk * 0.95)
    side = "wtime" if board.turn == chess.WHITE else "btime"
    inc = "winc" if board.turn == chess.WHITE else "binc"
    if side in go:
        left, add = go[side], go.get(inc, 0)
        mtg = go.get("movestogo", 30)
        t = left / max(mtg, 1) + add * 0.8
        t = min(t, left * 0.5 - args.overhead)
        return max(int(t / 1000 * args.clk), args.clk // 100)
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port of the board (or a pty of the simulation)")
    ap.add_argument("--baud", type=int, default=1_000_000)
    ap.add_argument("--clk", type=int, default=75_000_000, help="board clock, Hz (time -> cycles)")
    ap.add_argument("--model", action="store_true", help="use the reference model instead of a board")
    ap.add_argument("--nps", type=int, default=3_540_000, help="with --model: nodes per second to assume (the board: 3.54 M at 75 MHz)")
    ap.add_argument("--overhead", type=int, default=30, help="ms kept back per move for the link")
    args = ap.parse_args()
    eng = Model(args.nps, args.clk) if args.model else Board(args.port, args.baud, args.clk)

    board = chess.Board()
    worker = None
    out_lock = threading.Lock()

    def say(s):
        with out_lock:
            sys.stdout.write(s + "\n")
            sys.stdout.flush()

    def run_go(b, depth, nodes, cycles):
        def info(d, s, n, cyc, m16):
            ms = max(1, cyc * 1000 // args.clk)
            mv = move_uci(b, m16)
            say("info depth %d score %s nodes %d nps %d time %d%s" %
                (d, score_str(s), n, n * args.clk // max(cyc, 1), ms, (" pv " + mv) if mv else ""))
        d, s, n, cyc, m16 = eng.search(b, depth, nodes, cycles, info)
        ms = max(1, cyc * 1000 // args.clk)
        mv = move_uci(b, m16)
        say("info depth %d score %s nodes %d nps %d time %d" % (d, score_str(s), n, n * args.clk // max(cyc, 1), ms))
        say("bestmove %s" % (mv or "0000"))

    for line in sys.stdin:
        tok = line.split()
        if not tok:
            continue
        cmd = tok[0]
        if cmd == "uci":
            say("id name JFPU-Chess (%s)" % ("model" if args.model else "FPGA"))
            say("id author the JFPU-CNN-SOC project")
            say("uciok")
        elif cmd == "isready":
            say("readyok")
        elif cmd == "ucinewgame":
            board = chess.Board()
        elif cmd == "position":
            i = 1
            if tok[1] == "startpos":
                board = chess.Board()
                i = 2
            elif tok[1] == "fen":
                j = tok.index("moves") if "moves" in tok else len(tok)
                board = chess.Board(" ".join(tok[2:j]))
                i = j
            if i < len(tok) and tok[i] == "moves":
                for u in tok[i + 1:]:
                    board.push_uci(u)
        elif cmd == "go":
            go = {}
            k = 1
            while k < len(tok):
                if tok[k] in ("wtime", "btime", "winc", "binc", "movestogo", "movetime", "depth", "nodes"):
                    go[tok[k]] = int(tok[k + 1])
                    k += 2
                else:
                    go[tok[k]] = True
                    k += 1
            depth = min(go.get("depth", 48), 48)
            nodes = go.get("nodes", 0)
            cycles = 0 if go.get("infinite") else think_time(board, args, go)
            if worker:
                worker.join()
            worker = threading.Thread(target=run_go, args=(board.copy(), depth, nodes, cycles), daemon=True)
            worker.start()
        elif cmd == "stop":
            eng.stop()
            if worker:
                worker.join()
                worker = None
        elif cmd == "quit":
            eng.stop()
            break
    if worker:
        worker.join(timeout=5)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Compress a file on the FPGA: send it to the board over Ethernet, get a .gz file back.

    python3 gz_send.py notes.txt                 -> notes.txt.gz (open it with gunzip, 7-Zip...)
    python3 gz_send.py big.bin -o big.gz --board 192.168.7.10

The board (deflate/board/nexys_a7_gzip_top.sv) answers on UDP port 5005; the protocol is in
deflate/rtl/dfl_udp.sv. Stop-and-wait: each request carries the next piece of the file and its
reply carries the next piece of the .gz file. A lost datagram (either way) is fixed by sending
the same request again after --timeout; the board answers a repeat with the very same reply.
Only the Python standard library is needed.
"""
import argparse
import os
import random
import socket
import struct
import sys
import time

PORT = 5005
ST_ACCEPTED, ST_DONE, ST_TOOK = 1, 2, 4


class UdpLink:
    """the real cable: a UDP socket to the board"""

    def __init__(self, board, port=PORT):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.connect((board, port))

    def send(self, payload):
        self.s.send(payload)

    def recv(self, timeout):
        self.s.settimeout(timeout)
        try:
            return self.s.recv(2048)
        except socket.timeout:
            return None


class GzClient:
    def __init__(self, link, timeout=0.2, tries=100, chunk=1400, log=None):
        self.link, self.timeout, self.tries, self.chunk = link, timeout, tries, chunk
        self.log = log or (lambda *a: None)
        self.resends = self.fulls = self.requests = 0

    def _ask(self, req, match):
        """send req until a reply that match() likes arrives (resending on each timeout)"""
        for _ in range(self.tries):
            self.link.send(req)
            self.requests += 1
            t_end = time.monotonic() + self.timeout
            while True:
                left = t_end - time.monotonic()
                if left <= 0:
                    break
                rep = self.link.recv(left)
                if rep is None:
                    break
                if match(rep):
                    return rep
            self.resends += 1
            self.log("timeout, sending again")
        raise TimeoutError("the board doesn't answer")

    def compress(self, data, sid=None):
        sid = sid if sid is not None else random.randrange(1, 0x10000)
        self._ask(b"ZS" + struct.pack(">H", sid),
                  lambda r: len(r) == 5 and r[:2] == b"zS" and struct.unpack(">H", r[2:4])[0] == sid)
        out = bytearray()
        seq = 0
        pieces = [data[i:i + self.chunk] for i in range(0, len(data), self.chunk)] or [b""]
        k = 0
        poll = False                     # the board was full: send an empty piece first
        while True:
            if poll:
                payload, flags = b"", 0
            elif k < len(pieces):
                payload, flags = pieces[k], int(k == len(pieces) - 1)
            else:
                payload, flags = b"", 0                         # polls for the rest
            req = b"ZD" + struct.pack(">HHB", sid, seq & 0xFFFF, flags) + payload
            want = struct.pack(">HH", sid, seq & 0xFFFF)
            rep = self._ask(req, lambda r: len(r) >= 7 and r[:2] == b"zD" and r[2:6] == want)
            st = rep[6]
            if not st & ST_ACCEPTED:
                self.fulls += 1          # its input is full: a poll drains its output first
                poll = True
                continue
            out += rep[7:]
            seq += 1
            # the reply says whether the board took a piece or a poll: a poll can get the reply
            # of the piece sent with the same seq (a late "full" made the PC poll, but the
            # piece's resend had already gone in), so go by the reply, not by what was sent
            if st & ST_TOOK:
                k += 1
            poll = False
            if len(rep) == 7 and not st & (ST_TOOK | ST_DONE):
                time.sleep(0.0005)       # a poll and nothing came out yet: give it a moment
            if st & ST_DONE:
                if k < len(pieces):
                    raise RuntimeError("done before the whole file was sent")
                return bytes(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("file")
    ap.add_argument("-o", "--out", help="output file (default: <file>.gz)")
    ap.add_argument("--board", default="192.168.7.10")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--timeout", type=float, default=0.2, help="seconds before sending again")
    ap.add_argument("--tries", type=int, default=100)
    ap.add_argument("--chunk", type=int, default=1400, help="file bytes a datagram (1..1400)")
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args()
    data = open(a.file, "rb").read()
    cli = GzClient(UdpLink(a.board, a.port), a.timeout, a.tries, a.chunk,
                   (lambda *m: print(*m, file=sys.stderr)) if a.verbose else None)
    t = time.monotonic()
    gz = cli.compress(data)
    dt = time.monotonic() - t
    out = a.out or a.file + ".gz"
    with open(out, "wb") as f:
        f.write(gz)
    print("%s: %d -> %d bytes (%.1f%%), %.2f s, %.2f MB/s, %d requests, %d resent, %d full" % (
        out, len(data), len(gz), 100.0 * len(gz) / max(1, len(data)), dt, len(data) / max(dt, 1e-9) / 1e6,
        cli.requests, cli.resends, cli.fulls))


if __name__ == "__main__":
    main()

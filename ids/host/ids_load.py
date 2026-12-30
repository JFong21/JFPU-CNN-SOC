"""Load a rule file into the hardware network threat detector over UDP, or read its counters.

    python3 ids_load.py rules/demo.rules [--board 192.168.7.10] [--collector IP:PORT]
    python3 ids_load.py --stats [--board ...]

Compiles the rules (ids/model/ids_rules.py), writes the whole image into the board's shadow
bank (1 KB per datagram, each acknowledged, resent on a timeout) and commits it: the board
swaps banks at the next frame boundary, so matching never stops, and forgets every TCP stream.
Alerts go to --collector (default: this PC, port 9301, where ids_alerts.py listens).
"""
import argparse
import os
import socket
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import ids_rules as R    # noqa: E402
import ids_model as M    # noqa: E402


class Board:
    def __init__(self, board, port=M.PORT, timeout=0.5, tries=8, bind=("0.0.0.0", 0)):
        self.addr = (board, port)
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(bind)
        self.timeout, self.tries = timeout, tries

    def cmd(self, pl, want):
        """send, wait for a reply starting with `want` (resending on a timeout)"""
        for _ in range(self.tries):
            self.s.sendto(pl, self.addr)
            end = time.monotonic() + self.timeout
            while time.monotonic() < end:
                self.s.settimeout(max(0.01, end - time.monotonic()))
                try:
                    r, a = self.s.recvfrom(2048)
                except socket.timeout:
                    break
                if a[0] == self.addr[0] and r[:1] == want:
                    return r
                if a[0] == self.addr[0] and r[:1] == b"e":
                    raise RuntimeError("board refused %r: %r" % (pl[:1], r))
        raise TimeoutError("no answer from %s:%d" % self.addr)

    def stats(self):
        r = self.cmd(b"S", b"s")
        return dict(zip(M.STAT_NAMES, struct.unpack(">%dI" % M.NSTAT, r[1:1 + 4 * M.NSTAT])))

    def load(self, img, collector=None):
        for addr, data in img.writes():
            r = self.cmd(b"W" + struct.pack(">I", addr) + data, b"w")
            assert struct.unpack(">IH", r[1:7]) == (addr, len(data)), r
        gen = self.stats()["gen"]
        c = b"C" + struct.pack(">I", (gen + 1) & 0xFFFFFFFF)
        if collector:
            ip, port = collector
            c += struct.pack(">IH", struct.unpack(">I", socket.inet_aton(ip))[0], port)
        r = self.cmd(c, b"c")
        return struct.unpack(">I", r[1:5])[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rules", nargs="?")
    ap.add_argument("--board", default="192.168.7.10")
    ap.add_argument("--collector", default=None, help="IP:PORT for the alerts (default: this PC, 9301)")
    ap.add_argument("--stats", action="store_true")
    ap.add_argument("--npos", type=int, default=R.NPOS)
    a = ap.parse_args()
    b = Board(a.board)
    if a.stats or not a.rules:
        for k, v in b.stats().items():
            print("  %-10s %d" % (k, v))
        return
    img = R.compile_file(a.rules, a.npos)
    print("%d rules, %d sub-patterns, %d of %d positions" % (len(img.rules), len(img.where), img.used, img.npos))
    if a.collector:
        ip, port = a.collector.rsplit(":", 1)
        coll = (ip, int(port))
    else:
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.connect((a.board, M.PORT))                 # the address this PC reaches the board from
        coll = (probe.getsockname()[0], 9301)
    gen = b.load(img, coll)
    print("loaded: generation %d, alerts to %s:%d" % (gen, coll[0], coll[1]))


if __name__ == "__main__":
    main()

"""The PC side of the robot mapper: drives the simulated robot (model/sl_world.py) through the
building and sends its scans to the board (or runs the model instead), reads the poses back, reads
the map back, configures, resets.

    python3 sl_host.py demo --board 192.168.7.10        the tour on the board (10 scans a second,
                                                         as the robot would; --fast: as fast as
                                                         the board answers)
    python3 sl_host.py demo --model                      the same through the bit-exact model
    python3 sl_host.py map --board IP out.png            read the board's map back into a picture
    python3 sl_host.py stats --board IP                  the board's counters
    python3 sl_host.py config --board IP k=12 match=0    change settings (names: sl_model.CFG_DEF)
    python3 sl_host.py reset --board IP

Client works over any link with send(payload) and recv(timeout) -> payload or None (UdpLink for
the board; the board test uses the simulated cable).
"""
import argparse
import math
import os
import socket
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import sl_model as M   # noqa: E402
import sl_world as Wd  # noqa: E402


class UdpLink:
    def __init__(self, ip, port=M.PORT):
        self.addr = (ip, port)
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("", 0))

    def send(self, payload):
        self.s.sendto(payload, self.addr)

    def recv(self, timeout):
        self.s.settimeout(timeout)
        try:
            return self.s.recv(2048)
        except socket.timeout:
            return None


class Client:
    def __init__(self, link):
        self.link = link
        self.replies = []
        self.stats = []
        self.rows = {}

    def _handle(self, pl):
        if pl[:3] == b"SLP":
            self.replies.append(M.parse_reply(pl))
        elif pl[:3] == b"SLQ":
            self.stats.append(M.parse_stats(pl))
        elif pl[:3] == b"SLM":
            row, cells = M.parse_map(pl)
            self.rows[row] = cells

    def pump(self, until, timeout=30.0):
        t = time.monotonic()
        while not until():
            pl = self.link.recv(1.0)
            if pl is not None:
                self._handle(pl)
            elif time.monotonic() - t > timeout:
                raise TimeoutError("no answer from the board")

    def _ask(self, payload, timeout=30.0):
        n = len(self.stats)
        self.link.send(payload)
        self.pump(lambda: len(self.stats) > n, timeout)
        return self.stats[-1]

    def query(self):
        return self._ask(b"SLQ")

    def config(self, cfg):
        return self._ask(M.cfg_bytes(cfg))

    def reset(self, timeout=30.0):
        r0 = self.query()["resets"]
        self._ask(b"SLR")
        t = time.monotonic()
        while self.query()["resets"] == r0:
            assert time.monotonic() - t < timeout, "reset never finished"

    def send_scan(self, rec):
        self.link.send(M.scan_bytes(rec))

    def scan(self, rec, timeout=30.0):
        n = len(self.replies)
        self.send_scan(rec)
        self.pump(lambda: len(self.replies) > n, timeout)
        return self.replies[-1]

    def run(self, recs, window=2, pace=0.0, timeout=30.0, progress=None):
        """send the scans with at most window waiting for an answer (2: the board's two buffers, so
        none is dropped); pace > 0: no faster than one every pace seconds"""
        n0 = len(self.replies)
        t_next = time.monotonic()
        for i, rec in enumerate(recs):
            self.pump(lambda: len(self.replies) - n0 > i - window, timeout)
            if pace:
                while time.monotonic() < t_next:
                    time.sleep(0.001)
                t_next += pace
            self.send_scan(rec)
            if progress:
                progress(i)
        self.pump(lambda: len(self.replies) - n0 >= len(recs), timeout)
        return self.replies[n0:]

    def read_map(self, timeout=30.0):
        self.rows = {}
        for r in range(0, M.MAP, 2):
            self.link.send(b"SLM" + r.to_bytes(2, "big"))
            self.pump(lambda: r in self.rows, timeout)
        L = np.zeros((M.MAP, M.MAP), dtype=np.int64)
        for r in range(0, M.MAP, 2):
            L[r:r + 2] = self.rows[r]
        return L


def map_picture(L, path, truth=None, paths=()):
    """the map as a PNG, north up (grey like the screen); paths: [(poses (Q8), rgb)]"""
    from PIL import Image
    g = ((7 - (L >> 4)) * 17).astype(np.uint8)
    img = np.stack([g, g, g], -1)
    for poses, rgb in paths:
        for p in poses:
            x, y = p[0] >> 8, p[1] >> 8
            if 0 <= x < M.MAP and 0 <= y < M.MAP:
                img[y, x] = rgb
    Image.fromarray(img[::-1]).save(path)


def errors(replies, run):
    """position error (m) and heading error (degrees) of each reply against the truth, and the
    odometry-alone position error"""
    e, h, o = [], [], []
    for r in replies:
        tx, ty, tth = run.truth[r["seq"]]
        x, y, th = M.pose_m(r["pose"])
        e.append(math.hypot(x - tx, y - ty))
        h.append(math.degrees(abs((th - tth + math.pi) % (2 * math.pi) - math.pi)))
        dx, dy, _ = M.pose_m(r["dr"])
        o.append(math.hypot(dx - tx, dy - ty))
    return np.array(e), np.array(h), np.array(o)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["demo", "map", "stats", "config", "reset"])
    ap.add_argument("args", nargs="*")
    ap.add_argument("--board")
    ap.add_argument("--model", action="store_true")
    ap.add_argument("--fast", action="store_true")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--scans", type=int, default=0)
    a = ap.parse_args()
    if a.cmd == "demo":
        run = Wd.Run(seed=a.seed, max_scans=a.scans or None)
        recs = [run.scan_record(i) for i in range(len(run))]
        print("%d scans (%.0f s of driving)" % (len(recs), len(recs) * Wd.SCAN_DT))
        if a.model:
            s = M.Slam()
            replies = [dict(s.scan(r)) for r in recs]
            L = s.L
        else:
            c = Client(UdpLink(a.board))
            c.reset()
            replies = c.run(recs, pace=0 if a.fast else Wd.SCAN_DT,
                            progress=lambda i: print("\r%d" % i, end="", flush=True) if i % 50 == 0 else None)
            print()
            L = c.read_map()
            st = c.query()
            print("board: %d scans, %d dropped, last scan %d clocks (%.2f ms)" %
                  (st["scans"], st["dropped"], st["last_clk"], st["last_clk"] / 50e3))
            s = M.Slam()                                 # the same drive through the model
            want = [dict(s.scan(r)) for r in recs]
            keys = ("seq", "pose", "dr", "score", "dx", "dy", "k", "used")
            nd = sum(any(g[k] != w[k] for k in keys) for g, w in zip(replies, want))
            print("board vs model: %d of %d replies differ, %d map cells differ" % (nd, len(want), (L != s.L).sum()))
        e, h, o = errors(replies, run)
        print("position error: rms %.3f m, max %.3f m; heading max %.2f deg; odometry alone rms %.2f m, max %.2f m" %
              (np.sqrt((e ** 2).mean()), e.max(), h.max(), np.sqrt((o ** 2).mean()), o.max()))
        map_picture(L, "slam_map.png", paths=[([r["dr"] for r in replies], (255, 128, 0)),
                                              ([r["pose"] for r in replies], (0, 200, 0))])
        print("map: slam_map.png")
    else:
        c = Client(UdpLink(a.board))
        if a.cmd == "map":
            map_picture(c.read_map(), a.args[0] if a.args else "board_map.png")
        elif a.cmd == "stats":
            for k, v in c.query().items():
                print("%-12s %d" % (k, v))
        elif a.cmd == "config":
            cfg = dict(M.CFG_DEF)
            for kv in a.args:
                k, v = kv.split("=")
                cfg[k] = int(v)
            print(c.config(cfg))
        else:
            c.reset()


if __name__ == "__main__":
    main()

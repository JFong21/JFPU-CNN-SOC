"""The PC side of the CT scanner: simulates the scanner (ct/model/ct_scene.py) and sends its views to
the board over UDP; reads the image back; or runs the bit-exact model instead of a board.

    python3 ct/host/ct_host.py scan --board 192.168.7.10 --phantom head --views 360 --secs 2
    python3 ct/host/ct_host.py demo --board 192.168.7.10            (phantoms in turn, forever)
    python3 ct/host/ct_host.py image --board 192.168.7.10 --out head.png
    python3 ct/host/ct_host.py stats --board 192.168.7.10
    python3 ct/host/ct_host.py scan --model --phantom chest --out chest.png   (no board: the model)

Options: --dose (air photons a detector, default 60000), --filter (ramlak shepp cosine hann),
--window W L (HU, default 400 40), --arc (180 or 360 degrees), --secs (one rotation's time; the
views go out on that schedule, 0 = as fast as the link goes), --no-air (skip the calibration: the
detectors' gains show as rings), --seed.
The board answers a scan's last view with 'CTD' (scan, views, clocks); 'I' reads the accumulator
back (ct_model.parse_row) and the PNG is the image in the window (or the raw HU with --raw).
"""
import argparse
import os
import socket
import struct
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import ct_model as M   # noqa: E402
import ct_scene as S   # noqa: E402

FILT = {"ramlak": 0, "shepp": 1, "cosine": 2, "hann": 3}


def cfg_datagram(cfg):
    return b"C" + M.cfg_bytes(cfg)


def image_request(r0=0, n=0):
    return b"I" + bytes([r0 & 255, n & 255])


def make_cfg(a):
    G, O = M.window(a.window[0], a.window[1])
    return dict(filt=FILT[a.filter], g=G, o=O, ssh=7, vsh=1 if a.views > 256 else 0, w=a.window[0], l=a.window[1])


def scan_datagrams(a, scanno=1, phantom=None):
    sc = S.Scanner(a.seed, i0=a.dose, gain_sd=S.GAIN_SD)
    th, c = sc.scan(S.PHANTOMS[phantom or a.phantom](), a.views, arc=a.arc)
    return S.datagrams(th, c, scan=scanno, air=None if a.no_air else sc.air())


def png(path, img8):
    """8-bit grey (h, w) -> PNG (no dependencies: zlib)"""
    import zlib
    h, w = img8.shape
    raw = b"".join(b"\0" + bytes(img8[y].astype(np.uint8)) for y in range(h))

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    data = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0)) + \
        chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b"")
    open(path, "wb").write(data)


def windowed(mu, w, l):
    hu = S.hu(mu)
    return np.clip((hu - (l - w / 2)) * 255 / w, 0, 255)


class Link:
    def __init__(self, board, sport=0):
        self.board = board
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("", sport))
        self.c = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.c.bind(("", 0))

    def send_scan(self, dgs, secs):
        t0 = time.monotonic()
        n = len(dgs)
        for i, dg in enumerate(dgs):
            if secs > 0:                         # on a schedule (a sleep a view is too coarse on Windows)
                wait = t0 + secs * i / n - time.monotonic()
                if wait > 0.002:
                    time.sleep(wait)
            self.s.sendto(dg, (self.board, M.PORT))

    def wait_done(self, timeout=5.0):
        self.s.settimeout(timeout)
        while True:
            pl, _ = self.s.recvfrom(2048)
            if pl[:3] == b"CTD":
                return M.parse_done(pl)

    def control(self, payload, timeout=2.0):
        self.c.settimeout(timeout)
        self.c.sendto(payload, (self.board, M.CPORT))
        while True:
            pl, _ = self.c.recvfrom(2048)
            if pl[:3] == b"CTS":
                return M.parse_stats(pl)

    def image(self, timeout=3.0):
        self.c.settimeout(timeout)
        self.c.sendto(image_request(0, 0), (self.board, M.CPORT))
        acc = np.zeros((M.NI, M.NI), np.int64)
        got = set()
        while len(got) < M.NI:
            pl, _ = self.c.recvfrom(2048)
            if pl[:3] == b"CTI":
                r, v = M.parse_row(pl)
                acc[r] = v
                got.add(r)
        return acc


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["scan", "demo", "image", "stats"])
    ap.add_argument("--board", default="192.168.7.10")
    ap.add_argument("--model", action="store_true", help="run the bit-exact model, no board")
    ap.add_argument("--phantom", default="head", choices=sorted(S.PHANTOMS))
    ap.add_argument("--views", type=int, default=360)
    ap.add_argument("--arc", type=float, default=180.0)
    ap.add_argument("--dose", type=int, default=S.I0)
    ap.add_argument("--filter", default="ramlak", choices=sorted(FILT))
    ap.add_argument("--window", type=int, nargs=2, default=[400, 40])
    ap.add_argument("--secs", type=float, default=1.0)
    ap.add_argument("--no-air", action="store_true")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--raw", action="store_true", help="PNG of the full HU range -1000..2000")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    cfg = make_cfg(a)
    if a.model:
        b = M.Board()
        b.set_cfg(cfg)
        for dg in scan_datagrams(a):
            b.feed(dg)
        mu = b.mu()
        print("model: %d views, k %d, done %s" % (b.views, b.k, b.done))
        if a.out:
            png(a.out, windowed(mu, 3000, 500) if a.raw else windowed(mu, *a.window))
        return
    ln = Link(a.board)
    if a.cmd == "stats":
        for k, v in ln.control(b"Q").items():
            print("%-9s %d" % (k, v))
        return
    if a.cmd == "image":
        acc = ln.image()                         # (--views: how many the last scan had)
        mu = acc * np.pi * np.log(2) / (4096 * (1 << M.QS) * a.views)
        if a.out:
            png(a.out, windowed(mu, 3000, 500) if a.raw else windowed(mu, *a.window))
        print("image: acc %d .. %d" % (acc.min(), acc.max()))
        return
    print(ln.control(cfg_datagram(cfg)))
    scanno = 1
    phs = sorted(S.PHANTOMS) if a.cmd == "demo" else [a.phantom]
    while True:
        for ph in phs:
            dgs = scan_datagrams(a, scanno, ph)
            ln.send_scan(dgs, a.secs)
            try:
                d = ln.wait_done()
                print("scan %d (%s): %d views, %.2f ms on the board" % (d["scan"], ph, d["views"], d["cycles"] / 50e3))
            except socket.timeout:
                print("scan %d: no done reply" % scanno)
            scanno += 1
            if a.cmd == "demo":
                time.sleep(1.0)
        if a.cmd != "demo":
            break
    if a.out:
        acc = ln.image()
        mu = acc * np.pi * np.log(2) / (4096 * (1 << M.QS) * a.views)
        png(a.out, windowed(mu, 3000, 500) if a.raw else windowed(mu, *a.window))


if __name__ == "__main__":
    main()

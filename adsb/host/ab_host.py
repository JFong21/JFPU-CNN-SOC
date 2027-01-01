#!/usr/bin/env python3
"""The PC side of the ADS-B receiver board (adsb/): send 1090 MHz baseband samples, show what the
board decodes.

The board has no radio. The PC sends 8-bit I/Q samples at 2.4 Msps (the rtl_sdr format, as
`rtl_sdr -f 1090000000 -s 2400000 file.bin` records them) over Ethernet, 512 samples a datagram,
at real-time pace. The board finds and decodes the Mode S replies, keeps the aircraft table and
draws the map on VGA; every accepted message comes back and is printed here.

  python ab_host.py demo --seconds 30              made-up airspace round Seattle (ab_traffic.py)
  python ab_host.py send rec.bin                   a recording (uc8 I/Q at 2.4 Msps)
  python ab_host.py send rec.bin --raw out.txt     also write the messages in AVR raw format
                                                   ("*8D4840D6202CC371C32CE0576098;")
  python ab_host.py stats                          the board's counters
  python ab_host.py table                          the aircraft the board tracks
  python ab_host.py config --lat 47.45 --lon -122.31 --range 200 [--ratio 14 --hmin 240 ...]
  python ab_host.py demo --model                   no board: the bit-exact model decodes instead
Options: --board 192.168.7.10 --speed 1.0 (x real time) --seed 7
Only receives: nothing here or on the board transmits on 1090 MHz.
"""
import argparse
import os
import socket
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import ab_model as M      # noqa: E402

PORT, CPORT = 29100, 29101
DG = M.SAMPLES_PER_DGRAM


def sample_datagrams(iq, seq0=0):
    """8-bit I/Q bytes -> datagrams (the last one padded with mid-scale samples)"""
    iq = np.asarray(iq, np.uint8)
    n = -(-len(iq) // (2 * DG)) * 2 * DG
    if n > len(iq):
        iq = np.concatenate([iq, np.full(n - len(iq), 128, np.uint8)])
    return [M.sample_datagram((seq0 + k) & 0xFFFFFFFF, iq[2 * DG * k:2 * DG * (k + 1)]) for k in range(n // (2 * DG))]


def cfg_datagram(cfg):
    return b"C" + M.cfg_bytes(cfg)


def avr(bits):
    return "*" + M.bits_to_bytes(bits).hex().upper() + ";"


def describe(r):
    bits = r["bits"]
    df = M.field(bits, 0, 5)
    s = "%10.6f s  DF%-2d %s" % (r["tick"] / (5 * M.FS), df, M.bits_to_bytes(bits).hex())
    if r["corrected"]:
        s += "  (%d bit%s fixed)" % (r["corrected"], "s" if r["corrected"] > 1 else "")
    return s


class Link:
    def __init__(self, board, model=False, cfg=None):
        self.board = board
        self.cfg = dict(M.CFG_DEF, **(cfg or {}))
        self.rx = M.Receiver(self.cfg) if model else None
        if not model:
            self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.s.bind(("", 0))
            self.s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
            self.c = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.c.bind(("", 0))
        self.seq = 0

    def reports(self, timeout=0.0):
        """the report datagrams waiting -> [messages]"""
        out = []
        self.s.settimeout(timeout)
        while True:
            try:
                pl, _ = self.s.recvfrom(2048)
            except (socket.timeout, BlockingIOError):
                return out
            if pl[:3] == b"ABR":
                out += M.parse_reports(pl)
            self.s.settimeout(0.0)

    def stream(self, chunks, speed=1.0, show=print):
        """send pieces of I/Q at speed x real time, show each message as it comes back"""
        if self.rx is not None:
            n0 = len(self.rx.msgs)
            prev = None
            for c in chunks:
                if prev is not None:
                    self.rx.feed(M.magnitude(prev))
                prev = c
                for r in self.rx.msgs[n0:]:
                    show(r)
                n0 = len(self.rx.msgs)
            self.rx.feed(M.magnitude(prev) if prev is not None else [], final=True)
            for r in self.rx.msgs[n0:]:
                show(r)
            return
        t0 = time.monotonic()
        sent = 0
        for c in chunks:
            for dg in sample_datagrams(c, self.seq):
                self.seq += 1
                # at most ~4 datagrams ahead of the real-time pace (the board holds 2)
                ahead = sent / (M.FS * speed) - (time.monotonic() - t0)
                if ahead > 4 * DG / M.FS:
                    time.sleep(ahead - 2 * DG / M.FS)
                self.s.sendto(dg, (self.board, PORT))
                sent += DG
                for r in self.reports():
                    show(r)
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            for r in self.reports(0.1):
                show(r)

    def control(self, payload):
        self.c.sendto(payload, (self.board, CPORT))
        self.c.settimeout(1.0)
        pl, _ = self.c.recvfrom(2048)
        return pl

    def stats(self):
        if self.rx is not None:
            e, t = self.rx.eng.n, self.rx.trk.n
            return dict(samples=self.rx.total, **e, **t, rate=self.rx.rate)
        return M.parse_stats(self.control(b"Q"))

    def config(self, cfg):
        self.cfg.update(cfg)
        if self.rx is not None:
            self.rx.cfg.update(cfg)
            self.rx.trk.set_cfg(dict(self.rx.cfg), self.rx.total >> M.TSH)
            return None
        return M.parse_stats(self.control(cfg_datagram(self.cfg)))

    def table(self):
        """-> [(slot, entry dict)] of the live aircraft"""
        if self.rx is not None:
            now = self.rx.total >> M.TSH
            ents = [e for k in (0, 1) for e in M.table_dump(self.rx.trk, now, k)]
        else:
            ents = []
            for k in (0, 1):
                kk, e = M.parse_table(self.control(b"T" + bytes([k])))
                ents += e
        return [(e[0] & 0x7F, parse_entry(e)) for e in ents if e[0] & 0x80]


def parse_entry(e):
    g = lambda a, n: int.from_bytes(e[a:a + n], "big")   # noqa: E731
    fl = e[4]
    return dict(icao=g(1, 3), flags=fl, cat=e[5], call=g(6, 6), alt=g(12, 2), gs=g(14, 2), trk=g(16, 2),
                vr=M.s32(g(18, 2) | (0xFFFF0000 if e[18] & 0x80 else 0)), sq=g(20, 2), lat=g(22, 4), lon=g(26, 4),
                msgs=g(30, 2), sx=g(32, 2), sy=g(34, 2), has_call=fl & 1, has_alt=fl >> 1 & 1, has_vel=fl >> 2 & 1,
                has_vr=fl >> 3 & 1, has_sq=fl >> 4 & 1, has_pos=fl >> 5 & 1, onmap=fl >> 6 & 1)


def table_line(slot, a):
    s = "%2d %06X %-8s" % (slot, a["icao"], M.call_str(a["call"]) if a["has_call"] else "")
    s += " %6s" % ("%d ft" % (25 * a["alt"] - 1000) if a["has_alt"] else "")
    s += " %4s" % (("%d" % a["gs"]) if a["has_vel"] else "")
    s += " %4s" % (("%d" % a["trk"]) if a["has_vel"] else "")
    s += " %6s" % (("%+d" % a["vr"]) if a["has_vr"] else "")
    s += " %4s" % (("%04o" % a["sq"]) if a["has_sq"] else "")
    if a["has_pos"]:
        s += " %9.4f %10.4f" % (M.ang2deg(M.s32(a["lat"])), M.ang2deg(M.s32(a["lon"])))
    return s + "  %d msgs" % a["msgs"]


def file_chunks(path, chunk=1 << 20):
    with open(path, "rb") as f:
        while True:
            b = f.read(2 * chunk)
            if not b:
                return
            yield np.frombuffer(b[:len(b) & ~1], np.uint8)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["demo", "send", "stats", "table", "config"])
    ap.add_argument("file", nargs="?")
    ap.add_argument("--board", default="192.168.7.10")
    ap.add_argument("--model", action="store_true")
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--aircraft", type=int, default=60)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--raw")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--lat", type=float)
    ap.add_argument("--lon", type=float)
    ap.add_argument("--range", type=int)
    for k in ("ratio", "hmin", "skip_sh", "chase", "chase_known", "fix_weak"):
        ap.add_argument("--" + k, type=int)
    a = ap.parse_args()
    cfg = {k: getattr(a, k) for k in ("ratio", "hmin", "skip_sh", "chase", "chase_known", "fix_weak")
           if getattr(a, k) is not None}
    lat, lon, rng = a.lat, a.lon, a.range
    if a.cmd == "demo":
        lat = 47.45 if lat is None else lat
        lon = -122.31 if lon is None else lon
    if lat is not None or lon is not None or rng is not None:
        rng = rng or 200
        kx, ky = M.map_scale(lat or 0.0, rng)
        cfg.update(lat0=M.deg2ang(lat or 0.0) & 0xFFFFFFFF, lon0=M.deg2ang(lon or 0.0) & 0xFFFFFFFF, kx=kx, ky=ky,
                   range_nm=rng)
    link = Link(a.board, a.model, cfg)
    if cfg and not a.model:
        link.config(cfg)
    if a.cmd == "stats":
        for k, v in link.stats().items():
            print("%-10s %d" % (k, v))
    elif a.cmd == "table":
        for slot, e in link.table():
            print(table_line(slot, e))
    elif a.cmd == "config":
        print("configured" if not a.model else "(model)", cfg)
    else:
        if a.cmd == "demo":
            import ab_traffic as G
            air, _ = G.airspace(a.seconds, n_ac=a.aircraft, seed=a.seed)
            chunks = air.chunks()
        else:
            if not a.file:
                ap.error("send needs a file")
            chunks = file_chunks(a.file)
        raw = open(a.raw, "w") if a.raw else None
        n = [0]

        def show(r):
            n[0] += 1
            if not a.quiet:
                print(describe(r))
            if raw:
                raw.write(avr(r["bits"]) + "\n")
        try:
            link.stream(chunks, a.speed, show)
        except KeyboardInterrupt:
            pass
        print("%d messages" % n[0])
        for slot, e in link.table():
            print(table_line(slot, e))
        if raw:
            raw.close()


if __name__ == "__main__":
    main()

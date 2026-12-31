#!/usr/bin/env python3
"""The PC side of the radar processor board (radar/): simulate the radar, send its samples, show
the targets the board finds.

The PC plays a 77 GHz FMCW radar looking down a street (rd_scene.py: cars, a cyclist, people,
standing clutter, the transmitter's leakage, receiver noise, a 12-bit ADC). Each frame is 128
chirps; each chirp's 512 samples are one UDP datagram to the board. The board does the range and
Doppler FFTs and the detector with no CPU, draws the range-Doppler map on VGA and sends back the
targets, which this prints next to where the targets really are. The targets move between frames.

  python rd_host.py demo                 the street, frame after frame (Ctrl-C stops)
  python rd_host.py demo --frames 20 --notch 1
  python rd_host.py stats                the board's counters
  python rd_host.py config --thr 1216 --notch 1 --go 0 --floor 1536 --shift 4
  python rd_host.py demo --model         no board: the bit-exact model answers instead
Options: --board 192.168.7.10 --seed 1 --wait 0.5 (seconds to wait for a frame's targets)
"""
import argparse
import os
import socket
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import rd_model as M   # noqa: E402
import rd_scene as S   # noqa: E402

PORT, CPORT = M.PORT, M.CPORT
FRAME_S = 0.05                     # simulated time between frames (the targets move this much)


def chirp_datagrams(x, frame_no):
    """one frame of int16 samples (128, 512) -> the 128 datagrams"""
    return [M.chirp_dgram(frame_no & 0xFFFF, c, x[c]) for c in range(M.NC)]


def cfg_datagram(cfg):
    return b"C" + M.cfg_bytes(cfg)


class Street:
    """the demo scene moving in time: targets keep their speeds, wrap round the range"""

    TARGETS = [(18.0, -6.0, 32.0), (42.5, 12.5, 30.0), (77.0, -22.0, 26.0), (120.0, 27.5, 24.0),
               (160.0, -14.0, 24.0), (25.0, 1.5, 26.0), (9.0, -1.0, 28.0), (60.0, 4.0, 24.0), (200.0, 18.0, 22.0)]

    def __init__(self, seed):
        self.rng = np.random.default_rng(seed)
        self.t = 0.0
        self.clutter = [(self.rng.uniform(5, 250), self.rng.normal(0, 0.05), 6.0 * np.sqrt(self.rng.exponential()))
                        for _ in range(40)]

    def targets(self):
        out = []
        for R, v, snr in self.TARGETS:
            r = (R + v * self.t - 5) % 240 + 5
            out.append((r, v, snr))
        return out

    def frame(self):
        x = S.scene(self.rng, self.targets(), sigma=2.0, leak=1500.0, adc=False)
        for R, v, a in self.clutter:
            x += S.beat(R, v, a, self.rng.uniform(0, 2 * np.pi))
        self.t += FRAME_S
        return np.clip(np.rint(x), -S.ADC_MAX, S.ADC_MAX).astype(np.int16)


class Link:
    def __init__(self, board, model=False):
        self.board = board
        self.model = M if model else None
        self.cfg = dict(M.CFG_DEF)
        if not model:
            self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.s.bind(("", 0))
            self.c = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.c.bind(("", 0))

    def send_frame(self, x, frame_no, wait):
        if self.model:
            f = M.frame(x, self.cfg)
            return dict(frame=frame_no, total=len(f["dets"]), cycles=0, dets=f["dets"][:M.MAXDET])
        for dg in chirp_datagrams(x, frame_no):
            self.s.sendto(dg, (self.board, PORT))
        self.s.settimeout(wait)
        while True:
            try:
                pl, _ = self.s.recvfrom(2048)
            except socket.timeout:
                return None
            if pl[:3] == b"RDT":
                t = M.parse_targets(pl)
                if t["frame"] == frame_no & 0xFFFF:
                    return t

    def control(self, payload):
        self.c.sendto(payload, (self.board, CPORT))
        self.c.settimeout(1.0)
        pl, _ = self.c.recvfrom(2048)
        return M.parse_stats(pl)

    def config(self, cfg):
        self.cfg = dict(M.CFG_DEF, **cfg)
        if not self.model:
            return self.control(cfg_datagram(self.cfg))


def describe(t):
    r, d, _, snr = t
    return "%3d m %+5.1f m/s %2d dB" % (r, (d - 64) * 0.5, min(99, (snr * 771) >> 16))


def demo(link, args):
    st = Street(args.seed)
    n = 0
    t0 = time.time()
    while args.frames == 0 or n < args.frames:
        truth = st.targets()
        x = st.frame()
        rep = link.send_frame(x, n, args.wait)
        n += 1
        if rep is None:
            print("frame %d: no answer" % (n - 1))
            continue
        found = S.hits(_det_map(rep["dets"]), truth)
        print("frame %d: %d targets (%d listed), %.2f ms on the board, %.1f frames/s" % (
            rep["frame"], rep["total"], len(rep["dets"]), rep["cycles"] / 50e3, n / (time.time() - t0)))
        for (R, v, snr), f in zip(truth, found):
            print("   truth %5.1f m %+5.1f m/s %2d dB  %s" % (R, v, snr, "found" if f else "-"))
        strongest = sorted(rep["dets"], key=lambda t: -t[3])[:8]
        print("   strongest: " + "; ".join(describe(t) for t in strongest))


def _det_map(dets):
    m = np.zeros((M.ND, M.NR), bool)
    for r, d, _, _ in dets:
        m[d, r] = True
    return m


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["demo", "stats", "config"])
    ap.add_argument("--board", default="192.168.7.10")
    ap.add_argument("--model", action="store_true")
    ap.add_argument("--frames", type=int, default=0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--wait", type=float, default=0.5)
    ap.add_argument("--thr", type=int)
    ap.add_argument("--thr-d", type=int)
    ap.add_argument("--thr-r", type=int)
    ap.add_argument("--rmin", type=int)
    ap.add_argument("--notch", type=int)
    ap.add_argument("--go", type=int)
    ap.add_argument("--floor", type=int)
    ap.add_argument("--shift", type=int)
    a = ap.parse_args()
    link = Link(a.board, a.model)
    cfg = {}
    if a.thr is not None:
        cfg.update(thr_d=a.thr, thr_r=a.thr)
    for k, v in (("thr_d", a.thr_d), ("thr_r", a.thr_r), ("rmin", a.rmin), ("notch", a.notch), ("go", a.go),
                 ("dfloor", a.floor), ("dshift", a.shift)):
        if v is not None:
            cfg[k] = v
    if a.cmd == "stats":
        for k, v in link.control(b"Q").items():
            print("%-10s %d" % (k, v))
        return
    if cfg or a.cmd == "config":
        st = link.config(cfg)
        if st and a.cmd == "config":
            print("configured:", {k: st[k] for k in ("thr", "cfg", "dfloor")})
    if a.cmd == "demo":
        try:
            demo(link, a)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()

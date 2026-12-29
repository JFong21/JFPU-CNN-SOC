#!/usr/bin/env python3
"""The PC side of the hardware Wi-Fi receiver (wifi/board): plays the radio.

The board has no antenna, so this program makes 802.11a/g packets (wifi/model/wf_tx.py, written
from the standard, not from the receiver), passes them through a simulated channel (noise,
multipath, frequency offset), turns them into 8-bit I/Q samples and sends them to the board over
UDP. The board sends back every frame it decodes; this program prints them and checks them
against what it sent.

    python3 wf_send.py --board 192.168.7.10 --count 20 --rate 24 --snr 25
    python3 wf_send.py --stats                     (the board's counters)
    python3 wf_send.py --file iq.bin               (send a recording of int8 I,Q pairs instead)

Only generated packets or published test vectors belong here: don't feed it captures of other
people's traffic.

The board takes samples at most at line rate (~6 Msample/s on 100 Mbit/s Ethernet, a third of the
real 20 Msample/s), so this sends at --msps (default 4) and the board decodes slower than real
time. Protocol (wifi/README.md):
  samples  -> board UDP 28100: 'W' 'I' flags(16) seq(32), then int8 I, Q pairs
  frames  <-  board, from 28100 to the sender: 'W' 'R' status mbps len(16) off(16) start(32)
              cfo(32) frame#(32) signal(24) flags(8), then up to 1024 PSDU bytes
  stats    -> board UDP 28101: 'Q';  <- 'W' 'S' + 12 big-endian u32
"""
import argparse
import os
import socket
import struct
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "model"))

PORT, CPORT = 28100, 28101
MAX_SAMPLES = 732                         # (1472 - 8) / 2: one datagram in a 1500-byte frame
STATUS = {0: "ok", 1: "bad FCS", 2: "bad SIGNAL", 3: "bad SIGNAL"}
STATS = ("samples", "preambles", "false_alarms", "bad_signal", "frames_ok", "bad_fcs", "datagrams",
         "datagrams_lost", "datagrams_dropped", "bad_datagrams", "frames_sent", "datagrams_late")
FS = 20e6


def datagrams(iq, seq=0, new_stream=True, per=MAX_SAMPLES):
    """int8 complex-pair array (n, 2) -> list of datagram payloads"""
    iq = np.asarray(iq, dtype=np.int8).reshape(-1, 2)
    out = []
    for k in range(0, len(iq), per):
        flags = 1 if (new_stream and k == 0) else 0
        out.append(b"WI" + struct.pack(">HI", flags, (seq + len(out)) & 0xFFFFFFFF) + iq[k:k + per].tobytes())
    return out


class Report:
    __slots__ = ("status", "mbps", "length", "start", "cfo", "frame", "signal", "psdu")

    def cfo_hz(self):
        return self.cfo / 2 ** 24 * FS        # 2^-24 turns per sample

    def __repr__(self):
        return "frame %d at sample %d: %s, %d Mbit/s, %d bytes, CFO %+.1f kHz" % (
            self.frame, self.start, STATUS[self.status], self.mbps, self.length, self.cfo_hz() / 1e3)


class Collector:
    """puts the board's report datagrams back together into whole frames"""

    def __init__(self):
        self.parts = {}

    def add(self, pl):
        """one datagram from port 28100 -> a Report when its frame is complete, else None"""
        if len(pl) < 24 or pl[:2] != b"WR":
            raise ValueError("not a report: %r" % pl[:24])
        status, mbps, length, off, start, cfo, frame = struct.unpack(">BBHHIiI", pl[2:20])
        signal = int.from_bytes(pl[20:23], "big")
        last = pl[23] & 1
        p = self.parts.setdefault(frame, bytearray())
        assert off == len(p), "frame %d: datagram at offset %d, expected %d" % (frame, off, len(p))
        p += pl[24:]
        if not last:
            return None
        r = Report()
        r.status, r.mbps, r.length, r.start, r.cfo, r.frame, r.signal = status, mbps, length, start, cfo, frame, signal
        r.psdu = bytes(self.parts.pop(frame))
        assert status != 0 or len(r.psdu) == length
        return r


def parse_stats(pl):
    assert pl[:2] == b"WS" and len(pl) >= 50, pl[:8]
    return dict(zip(STATS, struct.unpack(">12I", pl[2:50])))


def make_stream(rng, count, rate, snr, length, cfo_khz, delay_ns, gap):
    import wf_tx as T
    parts, psdus = [], []
    for _ in range(count):
        r = rate or int(rng.choice([6, 9, 12, 18, 24, 36, 48, 54]))
        n = length or int(rng.integers(40, 1500))
        psdu = T.make_psdu(bytes(rng.integers(0, 256, n - 4, dtype=np.uint8)))
        ch = T.Channel(snr_db=snr, cfo_hz=float(rng.uniform(-cfo_khz, cfo_khz)) * 1e3,
                       taps=T.exp_taps(delay_ns * 1e-9, rng), rng=rng)
        parts.append(ch.apply(T.transmit(psdu, r), lead=gap, trail=0))
        psdus.append((r, psdu))
    p = np.mean([np.mean(np.abs(x) ** 2) for x in parts]) / 10 ** (snr / 10)
    parts.append(np.sqrt(p / 2) * (rng.standard_normal(2000) + 1j * rng.standard_normal(2000)))
    return T.to_int8(np.concatenate(parts), rms=24), psdus      # (n, 2) int8 I, Q


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", default="192.168.7.10")
    ap.add_argument("--stats", action="store_true", help="only print the board's counters")
    ap.add_argument("--file", help="send int8 I,Q pairs from this file instead of generating packets")
    ap.add_argument("--count", type=int, default=10)
    ap.add_argument("--rate", type=int, default=0, help="Mbit/s (6..54); 0 = a random one per packet")
    ap.add_argument("--length", type=int, default=0, help="PSDU bytes incl. FCS; 0 = random 40..1500")
    ap.add_argument("--snr", type=float, default=30.0)
    ap.add_argument("--cfo", type=float, default=100.0, help="max carrier offset, kHz (+-)")
    ap.add_argument("--delay", type=float, default=50.0, help="rms delay spread, ns")
    ap.add_argument("--gap", type=int, default=600, help="samples of silence before each packet")
    ap.add_argument("--msps", type=float, default=4.0, help="sending rate, Msample/s")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("", 0))
    c = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    c.bind(("", 0))
    if a.stats:
        c.sendto(b"Q", (a.board, CPORT))
        c.settimeout(2.0)
        for k, v in parse_stats(c.recv(2048)).items():
            print("%-18s %d" % (k, v))
        return

    if a.file:
        iq, sent = np.fromfile(a.file, dtype=np.int8).reshape(-1, 2), None
    else:
        y, sent = make_stream(np.random.default_rng(a.seed), a.count, a.rate, a.snr, a.length, a.cfo, a.delay, a.gap)
        iq = y
    dg = datagrams(iq)
    print("sending %d samples (%.1f ms of air time) in %d datagrams" % (len(iq), len(iq) / FS * 1e3, len(dg)))
    col, got = Collector(), []
    s.setblocking(False)
    t0, per = time.monotonic(), MAX_SAMPLES / (a.msps * 1e6)
    for k, d in enumerate(dg):
        while time.monotonic() < t0 + k * per:
            pass
        s.sendto(d, (a.board, PORT))
        try:
            while True:
                r = col.add(s.recv(2048))
                if r:
                    got.append(r)
                    print(r)
        except BlockingIOError:
            pass
    s.settimeout(1.0)
    try:
        while True:
            r = col.add(s.recv(2048))
            if r:
                got.append(r)
                print(r)
    except socket.timeout:
        pass
    if sent is not None:
        ok = [r.psdu for r in got if r.status == 0]
        right = sum(1 for _, p in sent if p in ok)
        print("%d of %d packets decoded right; %d reports in all" % (right, len(sent), len(got)))


if __name__ == "__main__":
    main()

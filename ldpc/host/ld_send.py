#!/usr/bin/env python3
"""The PC side of the LDPC decoder board (ldpc/): encode, add channel noise, send soft values.

Each codeword goes through a simulated radio link: BPSK (each bit becomes +1 or -1), white
Gaussian noise at the Eb/N0 you choose, then the receiver's soft value LLR = 2 y / sigma^2,
rounded to 4 bits (ld_model.quantize). One codeword (1944 values) is one UDP datagram to the
board, which decodes it with no CPU and shows the damaged and repaired pictures on VGA.

  python ld_send.py --picture photo.jpg --ebn0 1.5 --rate 1/2 --loop
        a picture (scaled to 320 x 240, 12-bit colour), again and again, a fresh noise each time
  python ld_send.py --ber 0.5:3.0:0.25 --rate 1/2 --count 20000
        the error-rate curve: at each Eb/N0, codewords of the test pattern, then the board's own
        error counters (it knows the pattern): bit and codeword error rates before and after
  python ld_send.py --stats           the board's counters
Options: --board 192.168.7.10 --maxit 20 --mbps 60 (sending rate; the board takes about 80)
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
import ld_codes as C   # noqa: E402
import ld_model as M   # noqa: E402

PORT, CPORT = M.PORT, M.CPORT
STATS = ("datagrams", "bad_datagrams", "codewords", "not_converged", "iterations", "bits_corrected",
         "test_codewords", "test_bits_lo", "test_bits_hi", "errors_before", "errors_after",
         "codewords_with_errors", "last_cycles", "wait_clocks", "codewords_per_s", "switches",
         "stack_drop_bad", "spare")


def parse_stats(pl):
    """the 'L' 'D' 'R' reply -> dict"""
    assert pl[:3] == b"LDR" and len(pl) == 3 + 4 * 18, pl[:8]
    v = struct.unpack(">18I", pl[3:])
    d = dict(zip(STATS, v))
    d["test_bits"] = d["test_bits_lo"] | (d["test_bits_hi"] << 32)
    return d


def codeword_datagrams(info, rate, ebn0, rng, first_cw=0, seq=0, maxit=20, test=False):
    """information words (n, k) -> datagrams through the channel"""
    cw = C.encode(info, rate)
    _, llr = M.channel_llr(rng, cw, ebn0, rate)
    q = M.quantize(llr)
    return [M.datagram(q[i], rate, first_cw + i, seq, maxit, test) for i in range(len(q))]


def test_datagrams(rate, ebn0, rng, n, seq, maxit=20):
    """n codewords of the test pattern (PRBS-31 per codeword, ld_model.prbs_bits)"""
    info = np.stack([M.prbs_bits(M.prbs_seed(seq, i), C.k(rate)) for i in range(n)])
    return codeword_datagrams(info, rate, ebn0, rng, 0, seq, maxit, True)


def load_picture(path):
    from PIL import Image
    im = Image.open(path).convert("RGB").resize((M.PW, M.PH))
    return M.rgb_to_12(np.asarray(im))


class Link:
    def __init__(self, board, mbps):
        self.board = board
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.c = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.c.settimeout(1.0)
        self.gap = (M.DLEN + 66) * 8 / (mbps * 1e6)
        self.t = time.perf_counter()

    def send(self, dg):
        # paced on a schedule (a sleep per datagram is far too coarse on Windows)
        self.t = max(self.t + self.gap, time.perf_counter() - 0.05)
        while time.perf_counter() < self.t:
            pass
        self.s.sendto(dg, (self.board, PORT))

    def stats(self):
        for _ in range(5):
            self.c.sendto(b"Q", (self.board, CPORT))
            try:
                pl, _ = self.c.recvfrom(2048)
                return parse_stats(pl)
            except socket.timeout:
                pass
        raise RuntimeError("no answer from the board on port %d" % CPORT)


def wait_idle(link, n_before, n_sent, secs=10):
    """until the board's codeword counter stops (everything sent is decoded or was dropped)"""
    last, t = None, time.time()
    while time.time() - t < secs:
        st = link.stats()
        if st["codewords"] - n_before >= n_sent or (last and st["codewords"] == last["codewords"]):
            return st
        last = st
        time.sleep(0.3)
    return link.stats()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", default="192.168.7.10")
    ap.add_argument("--rate", default="1/2", choices=C.RATES)
    ap.add_argument("--ebn0", type=float, default=1.5, help="dB")
    ap.add_argument("--maxit", type=int, default=20)
    ap.add_argument("--mbps", type=float, default=60.0)
    ap.add_argument("--picture")
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--ber", help="from:to:step in dB")
    ap.add_argument("--count", type=int, default=10000, help="codewords at each point")
    ap.add_argument("--stats", action="store_true")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    link = Link(a.board, a.mbps)
    rng = np.random.default_rng(a.seed)
    if a.stats:
        for k, v in link.stats().items():
            print("%-22s %d" % (k, v))
        return
    if a.picture:
        pic = load_picture(a.picture)
        infos = M.picture_info(pic, a.rate)
        n = 0
        while True:
            t = time.time()
            for dg in codeword_datagrams(infos, a.rate, a.ebn0, rng, 0, n & 0xFFFF, a.maxit):
                link.send(dg)
            n += 1
            print("picture %d: %d codewords in %.2f s" % (n, len(infos), time.time() - t))
            if not a.loop:
                break
        return
    if a.ber:
        lo, hi, step = (float(v) for v in a.ber.split(":"))
        print("rate %s, %d codewords a point, max %d iterations; BER/FER from the board's own counters"
              % (a.rate, a.count, a.maxit))
        print("Eb/N0  decoded   BER before   BER after    FER after   avg iter  lost")
        seq = int(rng.integers(0, 32768))
        for eb in np.arange(lo, hi + 1e-9, step):
            st0 = link.stats()
            sent = 0
            while sent < a.count:
                m = min(2000, a.count - sent)
                for dg in test_datagrams(a.rate, eb, rng, m, seq, a.maxit):
                    link.send(dg)
                sent += m
                seq = (seq + 1) & 0x7FFF
            st1 = wait_idle(link, st0["codewords"], sent)
            d = {k: st1[k] - st0[k] for k in ("test_codewords", "test_bits", "errors_before", "errors_after",
                                                "codewords_with_errors", "iterations", "codewords")}
            n = max(d["test_codewords"], 1)
            print("%5.2f  %7d   %.3e    %.3e    %.3e    %5.2f   %d" % (
                eb, d["test_codewords"], d["errors_before"] / max(d["test_bits"], 1),
                d["errors_after"] / max(d["test_bits"], 1), d["codewords_with_errors"] / n,
                d["iterations"] / max(d["codewords"], 1), sent - d["test_codewords"]))
        return
    ap.print_help()


if __name__ == "__main__":
    main()

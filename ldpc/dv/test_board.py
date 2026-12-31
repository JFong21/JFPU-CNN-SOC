"""The whole board in simulation (ldpc/board/nexys_a7_ld_top.sv: netstack + ld_udp + ld_core) with a
PC on its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to tb/ld_board_tb.sv).

    python3 -m pytest -q ldpc/dv/test_board.py            (make -C ldpc board)

The PC sends exactly what the host tool sends (host/ld_send.py), at the Ethernet's own pace (the
RMII pins: a byte every 4 clocks). Checks:
  * a picture through the noisy channel: every codeword decoded as the model does, both pictures
    in the frame buffers, the status reply's counters
  * test-pattern codewords of every rate: the board's error counters == the model's
  * bad datagrams (magic, length), another port, a query in the middle: counted, nothing else
  * codewords faster than the decoder can go (64 iterations, hopeless noise): the stack holds
    and drops datagrams, but every codeword the decoder takes is decoded right, in order
"""
import os
import subprocess
import sys
import time

import numpy as np

import lddv as V
from lddv import BUILD, HERE, NET, REPO, ROOT, VCOV, C, M, build, core_srcs

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
sys.path.insert(0, os.path.join(ROOT, "host"))
import wfnet             # noqa: E402
import ld_send as H      # noqa: E402

SRCS = NET + core_srcs() + [os.path.join(ROOT, "rtl", "ld_udp.sv"),
                            os.path.join(ROOT, "board", "nexys_a7_ld_top.sv"),
                            os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                            os.path.join(HERE, "tb", "ld_board_tb.sv"),
                            os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]


class Board:
    """the simulated board and the PC on its cable"""

    def __init__(self, name, sw=0x0000, extra=()):
        exe = build("ld_board_tb", SRCS, tag="board")
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        self.dir = d
        cable = os.path.join(d, "cable")
        self.log = open(os.path.join(d, "sim.log"), "w")
        args = ["stdbuf", "-oL", exe, "+net=unix:" + cable, "+out=out", "+sw=%x" % sw, "+verilator+rand+reset+2"]
        args += list(extra)
        if VCOV:
            os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
            args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
        self.p = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT, cwd=d)
        self.net = wfnet.WfNet(cable)
        self.net.arp_request()
        t = time.monotonic()
        while self.net.n_arp_reply == 0:
            assert self.net.poll(1.0) is None and time.monotonic() - t < 60, "no ARP answer"
        self.stats = []

    def __del__(self):
        if self.p.poll() is None:
            self.p.kill()

    def handle(self, d):
        src, dst, sport, dport, pl = d
        assert src == wfnet.BOARD_IP and dst == wfnet.PC_IP
        assert sport == H.CPORT and dport == 40001 and pl[:3] == b"LDR", (sport, dport, pl[:8])
        self.stats.append(H.parse_stats(pl))

    def query(self):
        n = len(self.stats)
        t = time.monotonic()
        while len(self.stats) == n:
            self.net.udp(b"Q", H.CPORT, sport=40001)
            t_ask = time.monotonic()
            while len(self.stats) == n and time.monotonic() - t_ask < 10:
                d = self.net.poll(1.0)
                if d:
                    self.handle(d)
            assert time.monotonic() - t < 120, "no statistics answer"
        return self.stats[-1]

    def send(self, payload, port=H.PORT):
        self.net.udp(payload, port, sport=40000)

    def wait_decoded(self, n, secs=900):
        t = time.monotonic()
        while True:
            st = self.query()
            if st["codewords"] >= n:
                return st
            assert time.monotonic() - t < secs, st
            time.sleep(0.5)

    def wait_quiet(self, secs=900):
        """until the codeword counter stops moving"""
        t = time.monotonic()
        last = None
        while True:
            st = self.query()
            if last is not None and st["codewords"] == last["codewords"]:
                return st
            assert time.monotonic() - t < secs, st
            last = st
            time.sleep(3.0)

    def finish(self):
        self.net.close()
        self.p.wait(timeout=300)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()

    def decoded(self):
        out = V.parse_core(os.path.join(self.dir, "out.dec"))
        return [(cw, it, cv) for cw, it, cv, _ in out["D"]], out["P"]


def counters_of(b):
    c = b.cnt
    return dict(codewords=c["cw"], not_converged=c["unconv"], iterations=c["iters"], bits_corrected=c["fixed"],
                test_codewords=c["tcw"], test_bits=c["tbits"], errors_before=c["raw_err"],
                errors_after=c["dec_err"], codewords_with_errors=c["cw_err"])


def check_stats(st, b):
    want = counters_of(b)
    bad = ["%s %d, model %d" % (k, st[k], v) for k, v in want.items() if st[k] != v]
    assert not bad, bad


def test_board_picture():
    """a whole picture at rate 1/2, 1.25 dB (the waterfall: most codewords repaired, a few not),
    sent at the Ethernet's rate: every codeword decoded, the pictures and counters as the model's"""
    rng = np.random.default_rng(3)
    pic = V.test_picture(2)
    rate = "1/2"
    infos = M.picture_info(pic, rate)
    dgs = H.codeword_datagrams(infos, rate, 1.25, rng, 0, 5, maxit=20)
    b = Board("board_pic", extra=["+pics"])
    for dg in dgs:
        b.send(dg)
    st = b.wait_decoded(len(dgs))
    b.finish()
    dec, pics = b.decoded()
    model = M.Board()
    res = []
    for dg in dgs:
        q = np.array([(v ^ 8) - 8 for byte in dg[M.HDR:] for v in (byte >> 4, byte & 15)])
        res.append(model.apply(q, rate, int.from_bytes(dg[4:6], "big"), 5, 20))
    assert [d[0] for d in dec] == list(range(len(dgs)))
    bad = ["codeword %d: %s vs %d %d" % (i, d, r["iters"][0], r["conv"][0]) for i, (d, r) in enumerate(zip(dec, res))
           if d[1] != r["iters"][0] or d[2] != int(r["conv"][0])]
    assert not bad, bad[:5]
    check_stats(st, model)
    raw, decp = model.pictures()
    assert pics is not None and (pics[0] == raw).all() and (pics[1] == decp).all()
    assert (raw != pic).sum() > 1000 and st["not_converged"] < len(dgs) // 4
    assert st["datagrams"] == len(dgs) and st["bad_datagrams"] == 0


def test_board_test_pattern_bad():
    """test-pattern codewords of every rate with bad datagrams, another port and queries mixed in:
    the error counters == the model's; the bad ones counted and nothing else changed"""
    rng = np.random.default_rng(4)
    b = Board("board_test")
    model = M.Board()
    n = 0
    for i, rate in enumerate(C.RATES * 3):
        eb = {"1/2": 1.0, "2/3": 2.0, "3/4": 2.5, "5/6": 3.0}[rate] + 0.25 * (i // 4)
        dgs = H.test_datagrams(rate, eb, rng, 4, seq=100 + i, maxit=[20, 8, 64][i % 3])
        for j, dg in enumerate(dgs):
            if i == 5 and j == 1:
                b.send(b"XY" + dg[2:])                 # wrong magic
                b.send(dg[:-2])                        # short
                b.send(dg + b"\x00")                   # long
                b.send(dg, 40002)                      # another port: no app there
                b.query()
            b.send(dg)
            q = np.array([(v ^ 8) - 8 for byte in dg[M.HDR:] for v in (byte >> 4, byte & 15)])
            model.apply(q, rate, j, 100 + i, M.maxit_of(dg[3]), True)
            n += 1
        b.wait_decoded(n)          # a group at a time: 64 hopeless iterations outlast the stack's buffers
    st = b.wait_decoded(n)
    b.finish()
    check_stats(st, model)
    # every datagram to the decoder's port arrived; the stack dropped only the one to port 40002
    assert st["bad_datagrams"] == 3 and st["datagrams"] == n and st["stack_drop_bad"] == 1 << 16
    assert model.cnt["raw_err"] > 0 and model.cnt["unconv"] > 0


def test_board_overrun():
    """hopeless noise with 64 iterations (~15,600 clocks a codeword) against the cable's ~4,100:
    the decoder falls behind, the stack holds datagrams (ld_udp waits) and then drops some. Every
    codeword the decoder does take is decoded exactly, in the order sent."""
    rng = np.random.default_rng(6)
    rate = "1/2"
    info = np.stack([M.prbs_bits(M.prbs_seed(9, i), C.k(rate)) for i in range(40)])
    dgs = H.codeword_datagrams(info, rate, -1.0, rng, 0, 9, maxit=64, test=True)
    b = Board("board_overrun")
    for dg in dgs:
        b.send(dg)
    st = b.wait_quiet()
    log = b.finish()
    dec, _ = b.decoded()
    got = [d[0] for d in dec]
    assert got == sorted(got) and len(got) < len(dgs) and len(got) >= 10, got
    for cw, it, cv in dec:
        dg = dgs[cw]
        q = np.array([(v ^ 8) - 8 for byte in dg[M.HDR:] for v in (byte >> 4, byte & 15)])
        r = M.decode(q[None, :], rate, 64)
        assert it == r["iters"][0] and cv == int(r["conv"][0]), (cw, it, cv)
    assert st["wait_clocks"] > 0 and st["codewords"] == len(got) and st["datagrams"] == len(got)
    assert "rx_drop 0" not in log

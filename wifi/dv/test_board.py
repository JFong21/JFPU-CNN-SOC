"""The whole board in simulation (wifi/board/nexys_a7_wifi_top.sv: netstack + wf_udp + wf_rx) with
a PC on its RMII pins (dv/wfnet.py, frames over a Unix socket to tb/wf_board_tb.sv).

    python3 -m pytest -q wifi/dv/test_board.py            (make -C wifi board)

The PC packs a generated sample stream into datagrams exactly as the host tool does
(host/wf_send.py datagrams(); its Collector puts the board's report datagrams back together) and
sends them at line rate. Checks:
  * every frame report (start, CFO, status, rate, length, SIGNAL bits, PSDU) equals the model's
    (wifi/model/wf_model.py) for the samples that were sent; frames longer than 1024 bytes come in
    several datagrams; the IP and UDP checksums of everything the board sends are right
  * the statistics answer (port 28101) counts the samples, datagrams, preambles and frames
  * a missing datagram (sequence number jump) is counted as lost (the packet it cut, and here the
    one after it, are lost too, exactly as in the model), a datagram without the 'W' 'I'
    magic as bad, a duplicated or reordered (older) one as late and dropped, one to another
    port is ignored, and decoding goes on
"""
import os
import subprocess
import sys
import threading
import time

import numpy as np

from wfdv import BUILD, HERE, M, REPO, ROOT, VCOV, build, rtl, stream
import wfnet

sys.path.insert(0, os.path.join(ROOT, "host"))
import wf_send as H       # noqa: E402

NET = [os.path.join(REPO, "netstack", "rtl", f) for f in
       ("net_pkg.sv", "rmii_rx.sv", "rmii_tx.sv", "net_rx.sv", "net_engine.sv", "net_ram.sv", "net_stack.sv")]
SRCS = NET + rtl("wf_pkg.sv", "wf_cordic.sv", "wf_fft.sv", "wf_front.sv", "wf_engine.sv", "wf_dec.sv", "wf_rx.sv",
                 "wf_udp.sv") + [os.path.join(ROOT, "board", "nexys_a7_wifi_top.sv"),
                                 os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                                 os.path.join(HERE, "tb", "wf_board_tb.sv"),
                                 os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]


class Board:
    """the simulated board and the PC on its cable"""

    def __init__(self, name):
        exe = build("wf_board_tb", SRCS, tag="board")
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        self.dir = d
        cable = os.path.join(d, "cable")
        self.log = open(os.path.join(d, "sim.log"), "w")
        args = ["stdbuf", "-oL", exe, "+net=unix:" + cable, "+verilator+rand+reset+2"]
        if VCOV:
            os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
            args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
        self.p = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT, cwd=d)
        self.net = wfnet.WfNet(cable)
        self.net.arp_request()
        t = time.monotonic()
        while self.net.n_arp_reply == 0:
            assert self.net.poll(1.0) is None and time.monotonic() - t < 60, "no ARP answer"
        self.col = H.Collector()
        self.reports, self.stats = [], []

    def __del__(self):
        if self.p.poll() is None:
            self.p.kill()

    def handle(self, d):
        src, dst, sport, dport, pl = d
        assert src == wfnet.BOARD_IP and dst == wfnet.PC_IP
        if pl[:2] == b"WR":
            assert sport == H.PORT and dport == 40000
            r = self.col.add(pl)
            if r:
                self.reports.append(r)
        elif pl[:2] == b"WS":
            assert sport == H.PORT and dport == 40001
            self.stats.append(H.parse_stats(pl))
        else:
            raise AssertionError("unexpected datagram %r" % pl[:8])

    def send_all(self, payloads):
        """send (port, payload) pairs from a thread (the board's answers are read meanwhile)"""
        def go():
            for port, pl in payloads:
                self.net.udp(pl, port, sport=40000)
        t = threading.Thread(target=go)
        t.start()
        while t.is_alive():
            d = self.net.poll(0.2)
            if d:
                self.handle(d)
        t.join()

    def quiet(self, secs):
        t = time.monotonic()
        while True:
            d = self.net.poll(secs)
            if d is None:
                return
            self.handle(d)
            assert time.monotonic() - t < 600

    def query(self):
        n = len(self.stats)
        self.net.udp(b"Q", H.CPORT, sport=40001)
        t = time.monotonic()
        while len(self.stats) == n:
            d = self.net.poll(1.0)
            if d:
                self.handle(d)
            assert time.monotonic() - t < 120, "no statistics answer"
        return self.stats[-1]

    def finish(self):
        self.net.close()
        self.p.wait(timeout=120)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()


def pairs(y):
    return np.asarray(y, dtype=np.int8).reshape(-1, 2)


def check(reports, iq_sent):
    R = M.Receiver(iq_sent)
    want = R.run()
    assert len(reports) == len(want), (reports, want)
    for k, (g, w) in enumerate(zip(reports, want)):
        assert g.frame == k
        got = (g.status, g.mbps, g.length, g.start, g.cfo, g.signal, g.psdu)
        exp = (w.status, w.rate, w.length, w.start, M.wrap(w.cfo, 24), w.signal, w.psdu)
        assert got == exp, (k, got, exp)
    return want, R.stats


def test_board_frames():
    """a mixed stream at line rate: every report as the model's, long frames in pieces, counters"""
    rng = np.random.default_rng(7)
    specs = [dict(rate=6, length=60, snr=25, cfo=80e3, delay=50e-9),
             dict(rate=54, length=1500, snr=30, cfo=-150e3, delay=50e-9),
             dict(rate=24, length=300, snr=25, cfo=20e3, delay=50e-9),
             dict(rate=36, length=2300, snr=30, cfo=200e3, delay=0.0),
             dict(rate=12, length=100, snr=25, cfo=-60e3, delay=100e-9)]
    y, psdus = stream(rng, specs, gap=(400, 700))
    iq = pairs(y)
    b = Board("board_frames")
    dg = H.datagrams(iq)
    b.send_all([(H.PORT, d) for d in dg])
    b.quiet(5.0)
    st = b.query()
    log = b.finish()
    want, mst = check(b.reports, iq)
    assert [r.psdu for r in b.reports if r.status == 0] == psdus
    assert st["samples"] == len(iq) and st["datagrams"] == len(dg)
    assert st["datagrams_lost"] == 0 and st["datagrams_dropped"] == 0 and st["bad_datagrams"] == 0
    assert st["preambles"] == mst["det"] and st["false_alarms"] == mst["false"]
    assert st["frames_ok"] == len(psdus) and st["frames_sent"] == len(want)
    assert "rx_drop 0" in log, log[-600:]
    assert b.net.n_arp == 0                       # it learned the PC's address from the PC's ARP


def test_board_lost_and_bad():
    """a datagram lost on the way, one with a wrong magic, one to another port: counted, and the
    receiver decodes what it was given (the model run on exactly the samples that arrived)"""
    rng = np.random.default_rng(8)
    specs = [dict(rate=r, length=int(rng.integers(80, 400)), snr=28, cfo=float(rng.uniform(-1e5, 1e5)),
                  delay=50e-9) for r in (18, 48, 9, 24)]
    y, psdus = stream(rng, specs, gap=(400, 700))
    iq = pairs(y)
    dg = H.datagrams(iq)
    lose = 7                                      # in the middle of the second packet
    sent = [(H.PORT, d) for k, d in enumerate(dg) if k != lose]
    sent.insert(3, (H.PORT, b"XX" + dg[3][2:]))  # not ours: dropped whole
    sent.insert(5, (40002, dg[4]))               # another port: the stack has no app there
    k10 = sent.index((H.PORT, dg[10]))
    sent.insert(k10 + 1, (H.PORT, dg[10]))       # duplicated on the way: late, dropped whole
    sent.insert(k10 + 3, (H.PORT, dg[9]))        # an old one arriving late (reordered): dropped
    arrived = np.concatenate([iq[k * H.MAX_SAMPLES:(k + 1) * H.MAX_SAMPLES] for k in range(len(dg)) if k != lose])
    b = Board("board_lost")
    b.send_all(sent)
    b.quiet(5.0)
    st = b.query()
    b.finish()
    want, mst = check(b.reports, arrived)
    ok = [r.psdu for r in b.reports if r.status == 0]
    print("decoded:", [p in ok for p in psdus])
    assert psdus[0] in ok and psdus[-1] in ok and psdus[1] not in ok
    assert st["samples"] == len(arrived)
    assert st["datagrams"] == len(dg) - 1 and st["datagrams_lost"] == 1 and st["bad_datagrams"] == 1
    assert st["datagrams_late"] == 2


def test_board_many_short():
    """many short frames close together: a report after each one while the samples keep coming
    at line rate, and the board must never make the stack drop a sample datagram"""
    rng = np.random.default_rng(9)
    specs = [dict(rate=int(rng.choice([24, 36, 48, 54])), length=int(rng.integers(30, 120)), snr=30,
                  cfo=float(rng.uniform(-1e5, 1e5)), delay=50e-9) for _ in range(16)]
    y, psdus = stream(rng, specs, gap=(200, 300))
    iq = pairs(y)
    b = Board("board_short")
    b.send_all([(H.PORT, d) for d in H.datagrams(iq)])
    b.quiet(5.0)
    st = b.query()
    log = b.finish()
    check(b.reports, iq)
    assert [r.psdu for r in b.reports if r.status == 0] == psdus
    assert st["samples"] == len(iq) and st["datagrams_dropped"] == 0
    assert "rx_drop 0" in log, log[-600:]

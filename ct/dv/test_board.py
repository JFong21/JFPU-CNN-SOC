"""The whole board in simulation (ct/board/nexys_a7_ct_top.sv: netstack + ct_udp + ct_core) with a PC
on its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to tb/ct_board_tb.sv).

    python3 -m pytest -q ct/dv/test_board.py            (make -C ct board)

The PC sends what the host tool sends (host/ct_host.py), at the Ethernet's own pace (the RMII pins:
a byte every 4 clocks). Checks:
  * an air scan and a scan, the PC waiting for the done reply as ct_host does; then the whole
    accumulator read back over UDP ('I', 256 row datagrams) == the model's, bit for bit; the
    counters ('Q'); a configuration ('C') and a few rows read back again
  * bad datagrams (magic, length), another port: counted or ignored, nothing else changes
  * two scans sent back to back with no wait, a query between them: whatever the board holds back
    (n_wait) or the stack drops (scan 2's first view), every view the core took is modelled, and the
    done replies and the image == the model's
"""
import os
import subprocess
import sys
import time

import numpy as np

import ctdv as V
from ctdv import BUILD, HERE, NET, REPO, ROOT, VCOV, M, S, build, core_srcs

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
sys.path.insert(0, os.path.join(ROOT, "host"))
import wfnet             # noqa: E402
import ct_host as H      # noqa: E402

SRCS = NET + core_srcs() + [os.path.join(ROOT, "rtl", "ct_udp.sv"),
                            os.path.join(ROOT, "board", "nexys_a7_ct_top.sv"),
                            os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                            os.path.join(HERE, "tb", "ct_board_tb.sv"),
                            os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]
SPORT = 40000
CSPORT = 40001


class Board:
    """the simulated board and the PC on its cable"""

    def __init__(self, name, sw=0x0000):
        exe = build("ct_board_tb", SRCS, tag="board")
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        self.dir = d
        cable = os.path.join(d, "cable")
        self.log = open(os.path.join(d, "sim.log"), "w")
        args = ["stdbuf", "-oL", exe, "+net=unix:" + cable, "+out=out", "+sw=%x" % sw, "+verilator+rand+reset+2"]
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
        self.done = []
        self.rows = {}

    def __del__(self):
        if self.p.poll() is None:
            self.p.kill()

    def handle(self, d):
        src, dst, sport, dport, pl = d
        assert src == wfnet.BOARD_IP and dst == wfnet.PC_IP
        if pl[:3] == b"CTS":
            assert sport == M.CPORT and dport == CSPORT
            self.stats.append(M.parse_stats(pl))
        elif pl[:3] == b"CTI":
            assert sport == M.CPORT and dport == CSPORT
            r, v = M.parse_row(pl)
            self.rows[r] = v
        else:
            assert sport == M.PORT and dport == SPORT and pl[:3] == b"CTD", (sport, dport, pl[:8])
            self.done.append(M.parse_done(pl))

    def pump(self, until, secs=900):
        t = time.monotonic()
        while not until():
            d = self.net.poll(1.0)
            if d:
                self.handle(d)
            assert time.monotonic() - t < secs, "timed out"

    def control(self, payload):
        n = len(self.stats)
        self.net.udp(payload, M.CPORT, sport=CSPORT)
        self.pump(lambda: len(self.stats) > n, 120)
        return self.stats[-1]

    def query(self):
        return self.control(b"Q")

    def send(self, payload, port=M.PORT):
        self.net.udp(payload, port, sport=SPORT)

    def scan(self, dgs, wait=True):
        n = len(self.done)
        for dg in dgs:
            self.send(dg)
        if wait:
            self.pump(lambda: len(self.done) > n)
            return self.done[-1]

    def image(self, r0=0, n=0):
        self.rows = {}
        cnt = n or 256
        self.net.udp(H.image_request(r0, n), M.CPORT, sport=CSPORT)
        self.pump(lambda: len(self.rows) >= cnt, 900)
        return self.rows

    def finish(self):
        self.net.close()
        self.p.wait(timeout=300)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()

    def taken(self):
        return [tuple(int(v) for v in l.split()[1:]) for l in open(os.path.join(self.dir, "out.views"))]


def test_board_scan():
    """air scan + 40 views of the chest, waited for; the whole image read back == the model; a new
    configuration (its answer), bad datagrams and another port; a second scan; four rows again"""
    sc = S.Scanner(21)
    th, c = sc.scan(S.chest(), 40)
    dgs = S.datagrams(th, c, scan=77, air=sc.air())
    b = Board("board_scan")
    d = b.scan(dgs)
    m = V.model_of(V.scan_items(dgs))
    assert d["scan"] == 77 and d["views"] == 40 and d["cycles"] > 20 * 4096, d
    rows = b.image()
    acc = np.array([rows[r] for r in range(256)])
    assert np.array_equal(acc, m.acc), np.abs(acc - m.acc).max()
    s = b.control(H.cfg_datagram(dict(M.CFG_DEF, filt=3, g=1000, o=-100)))
    assert s["cfg"] >> 16 == 1000 and (s["cfg"] >> 8) & 3 == 3
    dg = dgs[3]
    b.send(b"XY" + dg[2:])                             # wrong magic
    b.send(dg[:-2])                                    # short
    b.send(dg, 40002)                                  # another port: no app there
    th2, c2 = sc.scan(S.head(), 9, start=5.0)
    dgs2 = S.datagrams(th2, c2, scan=78)
    d2 = b.scan(dgs2)
    assert d2["scan"] == 78 and d2["views"] == 9
    m.set_cfg(dict(M.CFG_DEF, filt=3, g=1000, o=-100))
    for dg in dgs2:
        m.feed(dg)
    rows = b.image(100, 4)
    assert sorted(rows) == [100, 101, 102, 103]
    for r in rows:
        assert np.array_equal(rows[r], m.acc[r]), r
    s = b.query()
    b.finish()
    assert s["dgrams"] == 1 + 40 + 9 and s["bad"] == 2 and s["views"] == 49 and s["air"] == 1
    assert s["pairs"] == 20 + 5 and s["scans"] == 2 and s["replies"] == 2 and s["skipped"] == 0
    assert s["rows"] == 256 + 4 and s["lost"] == 0 and s["stack"] == 0


def test_board_back_to_back():
    """two scans sent without waiting, at the wire's pace: the board holds the stack when its banks
    are full (n_wait); every view the core took, modelled in order, gives the done replies and the
    image read back"""
    sc = S.Scanner(22)
    th, c = sc.scan(S.head(), 30)
    th2, c2 = sc.scan(S.hip(), 31, start=3.0)
    dgs = S.datagrams(th, c, scan=1, air=sc.air()) + S.datagrams(th2, c2, scan=2)
    b = Board("board_b2b")
    b.scan(dgs[:31], wait=False)
    # a counters query just before scan 2: at the wire's pace the stack (two slots) has no room for
    # the view after it (still reading the last view out, the query waiting), so scan 2's first view
    # is lost, and its next view must start the scan by its scan number
    b.net.udp(b"Q", M.CPORT, sport=CSPORT)
    b.scan(dgs[31:], wait=False)
    b.pump(lambda: len(b.done) >= 2)
    rows = b.image()
    s = b.query()
    log = b.finish()
    by = {(M.parse_view(dg)["scan"], M.parse_view(dg)["view"], M.parse_view(dg)["flags"]): dg for dg in dgs}
    m = V.CoreModel()
    for fl, vw, sn in b.taken():
        m.feed(by[(sn, vw, fl)])
    assert [(x["scan"], x["views"]) for x in b.done] == m.done
    acc = np.array([rows[r] for r in range(256)])
    assert np.array_equal(acc, m.acc)
    assert s["views"] == m.views and s["lost"] == m.lost
    assert "STACK" in log
    assert (1, 0, 2) not in b.taken() and [(x["scan"], x["views"]) for x in b.done] == [(1, 30), (2, 30)], b.done

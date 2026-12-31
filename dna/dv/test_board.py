"""The whole board in simulation (dna/board/nexys_a7_dn_top.sv: netstack + dn_udp + dn_core, two
clocks) with a PC on its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to
tb/dn_board_tb.sv). The reference memory is 2^16 bases here (REF_AW = 16).

    python3 -m pytest -q dna/dv/test_board.py            (make -C dna board)

The PC is the host tool's own client (host/dn_host.py Client: acks, retries, two queries in
flight), talking through the simulated cable. Checks:
  * a reference loaded, reads (both strands, N, indels) mapped: every answer == the model's
    (score, second, both ends, strand, every run), the counters, the 7-segment display
  * bad datagrams, another port, a burst of queries faster than the engine: bad ones counted and
    unanswered, the stack holds or drops the burst, the client's retries get every answer right
"""
import os
import subprocess
import sys
import time

import numpy as np

import dndv as V
from dndv import BUILD, HERE, NET, REPO, ROOT, VCOV, M, build, core_srcs

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
sys.path.insert(0, os.path.join(ROOT, "host"))
import wfnet             # noqa: E402
import dn_host as H      # noqa: E402

SRCS = NET + [os.path.join(REPO, "rtl", "ddr", "async_fifo.sv")] + core_srcs() + \
    [os.path.join(ROOT, "rtl", "dn_udp.sv"), os.path.join(ROOT, "board", "nexys_a7_dn_top.sv"),
     os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"), os.path.join(HERE, "tb", "dn_board_tb.sv"),
     os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]


class Link:
    """dn_host's transport over the simulated cable"""

    def __init__(self, net):
        self.net = net

    def send(self, pl):
        self.net.udp(pl, M.PORT, sport=H.LOCAL_PORT)

    def recv(self, timeout):
        d = self.net.poll(timeout)
        if d is None:
            return None
        src, dst, sport, dport, pl = d
        assert src == wfnet.BOARD_IP and dst == wfnet.PC_IP and sport == M.PORT and dport == H.LOCAL_PORT, d[:4]
        return pl


class Board:
    def __init__(self, name, extra=()):
        exe = build("dn_board_tb", SRCS, tag="board")
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        self.dir = d
        cable = os.path.join(d, "cable")
        self.log = open(os.path.join(d, "sim.log"), "w")
        args = ["stdbuf", "-oL", exe, "+net=unix:" + cable, "+verilator+rand+reset+2"] + list(extra)
        if VCOV:
            os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
            args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
        self.p = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT, cwd=d)
        self.net = wfnet.WfNet(cable)
        self.net.arp_request()
        t = time.monotonic()
        while self.net.n_arp_reply == 0:
            assert self.net.poll(1.0) is None and time.monotonic() - t < 60, "no ARP answer"
        # simulated time runs ~1000x slower than real time: long timeouts
        self.cl = H.Client(Link(self.net), timeout=20.0, tries=10)

    def __del__(self):
        if self.p.poll() is None:
            self.p.kill()

    def finish(self):
        self.net.close()
        self.p.wait(timeout=300)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()


def reads(rng, ref, n, ids=0):
    out = []
    for k in range(n):
        m = int(rng.integers(12, M.NPE + 1))
        s, _ = V.read_from(rng, ref, m, sub=0.04, indel=0.02, rev=bool(k % 2), n_rate=0.01)
        p = dict(M.DEF) if k % 3 else dict(ma=int(rng.integers(1, 16)), mi=int(rng.integers(0, 32)),
                                            go=int(rng.integers(0, 32)), ge=int(rng.integers(1, 32)),
                                            mn=int(rng.integers(0, 32)))
        out.append(dict(qs=s, p=p, id=ids + k, fwd=k % 5 != 4, rev=k % 4 != 0, align=k % 7 != 6))
    return out


def check(qs, res, model):
    bad = []
    for qy, r in zip(qs, res):
        e = model.apply(M.dg_query(qy))
        d = M.same(r, e)
        if d:
            bad.append((qy["id"], d))
    assert not bad, bad[:4]


def test_board_map():
    """a reference, reads of every kind: the answers, the counters and the display == the model's"""
    rng = np.random.default_rng(11)
    ref = V.random_ref(rng, 9000)
    b = Board("board_map", ["+btnc_at=1", "+btnc_len=1"])
    b.cl.load(ref)
    model = M.Board(16)
    for dg in V.ref_datagrams(ref):
        model.apply(dg)
    model.apply(M.dg_length(len(ref)))
    qs = reads(rng, ref, 14)
    res = b.cl.map(qs)
    check(qs, res, model)
    st = b.cl.stats()
    log = b.finish()
    c = model.cnt
    for k in ("queries", "results", "good_hits", "clipped", "ref_bytes"):
        assert st[k] == c[k], (k, st[k], c[k])
    assert st["cells"] == c["cells"] and st["ref_length"] == len(ref) and st["bad_datagrams"] == 0
    assert st["config"] == (M.NPE << 16 | M.WIN) and st["ref_capacity"] == 1 << 16
    assert b.cl.lost == 0 and st["datagrams"] == len(V.ref_datagrams(ref)) + 1 + len(qs) + 1
    assert "CNT queries %d good %d" % (c["queries"], c["good_hits"]) in log, log[-400:]


def test_board_bad_and_burst():
    """bad datagrams (magic, type, lengths, ranges, a write past the memory), another port, then a
    burst of queries sent back to back: the bad ones are counted and unanswered; the burst overruns
    the engine's one waiting slot and the stack's buffers, and the client's retries still get every
    answer right"""
    rng = np.random.default_rng(12)
    ref = V.random_ref(rng, 6000)
    b = Board("board_bad")
    b.cl.load(ref)
    model = M.Board(16)
    for dg in V.ref_datagrams(ref):
        model.apply(dg)
    model.apply(M.dg_length(len(ref)))
    good = dict(qs="ACGTACGTTTGACCA", p=dict(M.DEF), id=1)
    q = M.dg_query(good)
    bads = [b"XNQ" + q[3:], b"DNZ" + q[3:], q[:-1], q + b"A", q[:11] + b"\x00" + q[12:],
            q[:6] + b"\x10" + q[7:], q[:8] + b"\x20" + q[9:], b"DNL\x00" + M.be((1 << 16) + 1, 4),
            b"DNL\x00\x00\x00", b"DNW\x00" + M.be(2, 4) + b"\x00\x11", M.dg_write((1 << 16) - 4, b"\x00\x11"),
            M.dg_write(1 << 16, b"\x00"), b"DN", b"DNW\x00\x00"]
    for pl in bads:
        b.cl.link.send(pl)
        assert model.apply(pl) is None, pl
    b.net.udp(q, 40002)                          # no one there
    qs = reads(rng, ref, 10, ids=100)
    for qy in qs:                                # all at once
        b.cl.link.send(M.dg_query(qy))
    got = {}
    t = time.monotonic()
    while time.monotonic() - t < 120:
        a = b.cl.link.recv(5.0)
        if a is None:
            break
        if a[:3] == b"DNr":
            r = M.parse_result(a)
            got.setdefault(r["id"], r)
    # the rest through the client (it resends what was dropped)
    rest = [qy for qy in qs if qy["id"] not in got]
    res = b.cl.map(rest)
    for qy, r in zip(rest, res):
        got[qy["id"]] = r
    check(qs, [got[qy["id"]] for qy in qs], model)
    st = b.cl.stats()
    log = b.finish()
    assert st["bad_datagrams"] == len(bads), st
    assert st["stack_drop_bad"] >> 16 >= 1, st          # the datagram to port 40002 (and the burst)
    assert len(rest) > 0 and st["rx_wait"] > 0, (len(rest), st)

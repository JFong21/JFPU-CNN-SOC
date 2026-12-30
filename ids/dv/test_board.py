"""The whole board in simulation (ids/board/nexys_a7_ids_top.sv: netstack + the detector) with a PC
on its RMII pins (dv/simnet.py, mde/dv/tb/net_dpi.c).

    python3 -m pytest -q ids/dv/test_board.py            (make -C ids board)

Checks: the board answers ping; the demo rules load over UDP the way ids_load.py does it (write
datagrams, each acknowledged, then a commit); synthetic traffic sent past the board (frames for
other MACs, as from a mirror port) raises exactly the model's alerts, delivered to the PC; a
line-rate burst of maximum and minimum size frames is inspected without a frame lost; the
counters read back over UDP match.
"""
import os
import random
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import simnet             # noqa: E402
import test_ids as TI     # noqa: E402
from test_ids import M, R, T, BUILD, RTL, REPO, ROOT     # noqa: E402

NET = [os.path.join(REPO, "netstack", "rtl", f) for f in
       ("rmii_rx.sv", "rmii_tx.sv", "net_rx.sv", "net_engine.sv", "net_ram.sv", "net_stack.sv")]
SRCS = RTL[:1] + NET + RTL[1:] + [os.path.join(ROOT, "board", "nexys_a7_ids_top.sv"),
                                  os.path.join(REPO, "dv", "tb", "xilinx_stubs.sv"),
                                  os.path.join(HERE, "tb", "ids_board_tb.sv"),
                                  os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]
PC = (0xC0A80701, 40000)


class Board:
    def __init__(self, name, plus=()):
        exe = TI.build("ids_board_tb", SRCS, {"NPOS": 1024, "FB": 8}, "board")
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        self.dir = d
        cov = []
        if TI.VCOV:
            os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
            cov = ["+cov=" + os.path.join(BUILD, "cov", "board_" + name + ".dat")]
        self.log = open(os.path.join(d, "sim.log"), "w")
        self.p = subprocess.Popen(["stdbuf", "-oL", exe, "+net=unix:" + os.path.join(d, "cable"),
                                   "+verilator+rand+reset+2"] + list(plus) + cov, stdout=self.log,
                                  stderr=subprocess.STDOUT, cwd=d)
        self.net = simnet.SimNet(os.path.join(d, "cable"))
        self.model = M.IDS()
        self.alerts = []
        self.lost = 0

    def __del__(self):
        if self.p.poll() is None:
            self.p.kill()

    def wait_ready(self):
        self.net.ping(1)
        while True:
            d = self.net.poll(120)
            assert d is not None, "no ping answer"
            if d[0] == "icmp":
                return

    def cmd(self, pl, timeout=60):
        """a control datagram; -> its reply (alert datagrams that come meanwhile are kept)"""
        want = self.model.control(*PC, pl)
        self.net.udp(pl, sport=PC[1])
        while True:
            d = self.net.poll(timeout)
            assert d is not None, "no reply to %r" % pl[:8]
            if d[0] != "udp":
                continue
            _, dport, sport, got = d
            assert sport == M.PORT and dport == PC[1]
            if got[:1] == b"I":
                self.take_alerts(got)
                continue
            return got, want

    def take_alerts(self, pl):
        seq, lost, recs = M.IDS.parse_alerts(pl)
        self.alerts += recs
        self.lost = lost

    def load(self, img):
        for addr, data in img.writes():
            got, want = self.cmd(b"W" + struct.pack(">I", addr) + data)
            assert got == want
        got, want = self.cmd(b"C" + struct.pack(">I", (self.model.st[M.S_GEN] + 1) & 0xFFFFFFFF))
        assert got == want

    def traffic(self, frames):
        for f in frames:
            self.model.frame(f)
            self.net.put(f)

    def drain(self, timeout=20):
        while True:
            d = self.net.poll(timeout)
            if d is None:
                return
            if d[0] == "udp" and d[3][:1] == b"I":
                self.take_alerts(d[3])

    def finish(self):
        self.net.close()
        self.p.wait(timeout=120)
        self.log.close()
        for line in open(os.path.join(self.dir, "sim.log")):
            if line.startswith("IDS "):
                return [int(x) for x in line.split()[1:]]


def test_board_demo():
    rules = TI.demo_rules()
    b = Board("board_demo")
    b.wait_ready()
    b.load(R.Image(rules))
    g = T.Gen(rules, 3, vlan=0.1)
    b.traffic(g.mix(n_flows=8, n_udp=10, faults=0.1, noise=0.05))
    b.drain()
    got, want = b.cmd(b"S")
    gs, ws = struct.unpack(">16I", got[1:]), struct.unpack(">16I", want[1:])
    for k in range(M.NSTAT):
        if k not in TI.MASK:
            assert gs[k] == ws[k], "counter %s: board %d model %d" % (M.STAT_NAMES[k], gs[k], ws[k])
    b.drain(5)
    assert b.alerts == b.model.alerts, "board alerts differ: %d vs %d" % (len(b.alerts), len(b.model.alerts))
    st = b.finish()
    print("board: %d frames sniffed, %d alerts" % (st[M.S_FRAMES], len(b.alerts)))
    assert len(b.alerts) > 3


def test_board_line_rate():
    """200 back-to-back copies of a 1514-byte UDP datagram and of a 60-byte one, each with a
    match: every byte of every copy is scanned (UDP has no stream, so nothing is trimmed as a
    retransmit), no frame lost, one alert per copy"""
    rules = R.parse_rules("1 udp any /needle\\d+/ big\n2 udp any /tiny/ small\n")
    b = Board("board_rate", plus=["+rep=200"])
    b.wait_ready()
    b.load(R.Image(rules))
    from scapy.all import IP, UDP, Ether, raw
    big = raw(Ether(src=simnet.BURST_MAC, dst="02:00:00:00:00:99") / IP(src="10.0.0.1", dst="10.0.0.2") /
              UDP(sport=1000, dport=80) / (b"x" * 700 + b"needle42" + b"y" * 764))
    small = raw(Ether(src=simnet.BURST_MAC, dst="02:00:00:00:00:99") / IP(src="10.0.0.1", dst="10.0.0.2") /
                UDP(sport=1000, dport=53) / b"tinyxx")
    assert len(big) == 1514
    b.net.put(big)
    b.net.put(small)
    b.drain(30)
    got, _ = b.cmd(b"S")
    st = struct.unpack(">16I", got[1:])
    assert st[M.S_RING_DROP] == 0 and st[M.S_FRAMES] == 400, st
    assert st[M.S_INSPECTED] == 400 and st[M.S_BYTES] == 200 * (1472 + 6), st
    assert sum(1 for a in b.alerts if a[2] == 1) == 200 and sum(1 for a in b.alerts if a[2] == 2) == 200
    b.finish()

"""The whole board in simulation (mde/board/nexys_a7_mde_top.sv: netstack + the market data engine)
with a simulated exchange and a PC on its RMII pins (dv/simnet.py).

    python3 -m pytest -q mde/dv/test_board.py            (make -C mde board)

The exchange (mde/model/md_model.py Exchange: synthetic orders only) sends its feed to the
multicast group at line rate and answers the board's MoldUDP64 re-requests; the PC configures the
engine and reads its counters. Checks:
  * every top-of-book update is right: each one carries the feed sequence number it reflects, and
    the slots it lists must hold exactly the model book's best levels after that many messages,
    while every slot it leaves out must not have changed since its last update
  * pub_seq counts up by one, nothing is lost or repeated, and after the last packet the tops are
    the model's final ones
  * with lost packets the board asks again and catches up
  * latency: the testbench stamps each frame's first byte with the board's own clock counter; the
    update's arrival stamp (rx_ts) must be the stamp of the feed frame it answers, and the
    hardware's own min/max wire-to-wire figures must agree with the testbench's
"""
import os
import random
import struct
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(ROOT, "model"))
sys.path.insert(0, HERE)
import md_model as M       # noqa: E402
import simnet              # noqa: E402
from test_mde import BUILD, RTL, VCOV, build, check_updates      # noqa: E402

NET = [os.path.join(REPO, "netstack", "rtl", f) for f in
       ("rmii_rx.sv", "rmii_tx.sv", "net_rx.sv", "net_engine.sv", "net_ram.sv", "net_stack.sv")]
SRCS = RTL[:1] + NET + RTL[1:] + [os.path.join(ROOT, "board", "nexys_a7_mde_top.sv"),
                                  os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                                  os.path.join(HERE, "tb", "mde_board_tb.sv"),
                                  os.path.join(HERE, "tb", "net_dpi.c")]
REQ_PORT = 26500


class Board:
    """the simulated board, running until closed"""

    def __init__(self, name, net):
        exe = build("mde_board_tb", SRCS, {}, "board")
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        self.log = open(os.path.join(d, "sim.log"), "w")
        args = ["stdbuf", "-oL", exe, "+net=" + net, "+verilator+rand+reset+2"] + (["+trace"] if os.environ.get("MDE_TRACE") else [])
        if VCOV:
            os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
            args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
        self.p = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT, cwd=d)
        self.dir = d

    def __del__(self):
        if self.p.poll() is None:           # a failed test: don't leave the simulator running
            self.p.kill()

    def finish(self):
        """after the end: (frames to, frames from, bad FCS), RX stamps, TX stamps"""
        self.p.wait(timeout=120)
        self.log.close()
        rx, tx, n = [], [], None
        for line in open(os.path.join(self.dir, "sim.log")):
            if line.startswith("RX "):
                rx.append(int(line.split()[1]))
            elif line.startswith("TX "):
                tx.append(int(line.split()[1]))
            elif line.startswith("N "):
                n = [int(v) for v in line.split()[1:]]
        assert n, open(os.path.join(self.dir, "sim.log")).read()[-2000:]
        return n, rx, tx


class Session:
    """one run: the exchange, the PC and the board"""

    def __init__(self, name, seed, nsym=4, drop=0.0, max_msgs=6):
        self.rnd = random.Random(seed)
        self.board = Board(name, "unix:" + os.path.join(BUILD, name, "cable"))
        self.net = simnet.SimNet(os.path.join(BUILD, name, "cable"))
        self.syms = [(200 + i, b"SIM%c" % (65 + i), self.rnd.randrange(20, 400) * 10000) for i in range(nsym)]
        self.ex = M.Exchange(self.rnd, self.syms, max_msgs=max_msgs, edge=0.01)
        self.drop = drop
        self.pubs, self.replies, self.requests = [], [], 0
        self.feed_frames = {}            # feed sequence number of a packet -> index of its frame to the board

    def handle(self, d):
        if d is None:
            return False
        dst, dport, sport, pl, idx = d
        if dport == M.PUB_PORT:
            assert dst == "239.7.7.2" and sport == M.PUB_PORT
            self.pubs.append((pl, idx))
        elif dport == REQ_PORT:
            assert dst == simnet.EXCH_IP and sport == M.FEED_PORT
            self.requests += 1
            for q in self.ex.answer(pl, max_msgs=self.rnd.choice((3, 8, 40))):
                self.net.feed(q, multicast=False)
        elif dport == 40000:
            self.replies.append(pl)
        return True

    def drain(self, quiet):
        while self.handle(self.net.poll(quiet)):
            pass

    def ctrl(self, p):
        n = len(self.replies)
        self.net.ctrl(p)
        t = time.monotonic()
        while len(self.replies) == n:
            self.handle(self.net.poll(1.0))
            assert time.monotonic() - t < 120, "no reply"
        return self.replies[-1]

    def run(self, n_packets, pace=0):
        cfg = M.config([(l, b) for l, _, b in self.syms], req_ip=simnet.ip32(simnet.EXCH_IP), req_port=REQ_PORT)
        assert self.ctrl(cfg) == b"c"
        for i in range(n_packets):
            p = self.ex.packet()
            if self.rnd.random() >= self.drop:
                self.net.feed(p)
            if pace:
                self.drain(pace)
            else:
                while self.handle(self.net.poll(0.0005)):
                    pass
        self.drain(3.0)
        self.net.feed(self.ex.heartbeat())       # anything lost at the end shows up now
        self.drain(3.0)
        self.stats = M.parse_stats(self.ctrl(b"Q"))
        self.net.close()
        self.n, self.rx, self.tx = self.board.finish()
        with open(os.path.join(self.board.dir, "sent.txt"), "w") as f:      # for a failing run
            for fr in self.net.sent:
                f.write(fr.hex() + "\n")
        return self

    def check(self):
        st, ex = self.stats, self.ex
        assert self.n[2] == 0, "bad FCS from the board"
        assert st["applied"] == ex.seq - 1, (st["applied"], ex.seq - 1, st, self.requests)
        assert st["pubs"] == len(self.pubs)
        check_updates(self.syms, ex.msgs, [p for p, _ in self.pubs])
        return self

    def latency(self):
        """wire-to-wire per update from the testbench's stamps: (list of clocks, rx stamp offset)"""
        rx_set = set(self.rx)
        lat = []
        off = None
        for pl, idx in self.pubs:
            _, _, rx_ts, _ = M.parse_pub(pl)
            if off is None:              # the board's arrival stamp vs the testbench's
                off = min((rx_ts - r for r in self.rx if abs(rx_ts - r) < 8), key=abs)
            assert rx_ts - off in rx_set, "update's arrival stamp %d is no frame's" % rx_ts
            lat.append(self.tx[idx] - rx_ts)
        return lat, off


def test_board_feed():
    """a clean cable: 4 symbols, packets back to back at line rate"""
    s = Session("board_feed", seed=1).run(300).check()
    lat, off = s.latency()
    st = s.stats
    print("\n", st)
    assert st["gaps"] == 0 and st["requests"] == 0, (st, s.n)
    print("\n%d updates, wire-to-wire %d..%d clocks (hardware %d..%d over %d timed), rx stamp offset %d" %
          (len(lat), min(lat), max(lat), st["lat_min"], st["lat_max"], st["lat_n"], off))
    print("react histogram (32-clock bins):", [st["hist%d" % i] for i in range(16)])
    assert st["lat_n"] > 0.5 * len(lat)
    assert abs(st["lat_min"] - min(lat)) <= 2 and abs(st["lat_max"] - max(lat)) <= 2


def test_board_paced():
    """one packet at a time (the board idle between them): the latency with nothing queued"""
    s = Session("board_paced", seed=2, max_msgs=1).run(60, pace=0.05).check()
    lat, _ = s.latency()
    st = s.stats
    print("\nidle wire-to-wire %d..%d clocks (hardware %d..%d)" % (min(lat), max(lat), st["lat_min"], st["lat_max"]))
    assert st["lat_n"] == len(lat)       # every update timed
    assert abs(st["lat_min"] - min(lat)) <= 2 and abs(st["lat_max"] - max(lat)) <= 2


def test_board_loss():
    """10% of the feed lost on the way: the board asks the exchange again (rate-limited by
    REQ_WAIT) and every update is still right"""
    s = Session("board_loss", seed=3, drop=0.1).run(300).check()
    st = s.stats
    assert st["gaps"] > 10 and st["requests"] > 5 and s.requests == st["requests"]

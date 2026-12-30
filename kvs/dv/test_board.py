"""The whole board in simulation (kvs/board/nexys_a7_kv_top.sv: netstack + the memcached engine +
ddr_bridge + the MIG model) with a PC on its RMII pins (dv/simnet.py).

    python3 -m pytest -q kvs/dv/test_board.py            (make -C kvs board)

Checks: the board answers ping and ARP; random memcached traffic, sent from several client ports
and pipelined (the next request goes out before the last answer is back), gets exactly the
model's answers; long answers arrive as several datagrams; a restarted client is answered. The
latency test measures, with the testbench's clock stamps at the pins, the time from a request's
first byte to its answer's first byte, and the throughput test the requests per second the board
keeps up with when they come in back to back on the wire.
The board's memcached clock (now_s) is held at 2 here (CLK_HZ huge), so the model needs no
timing: expiry is checked by the block tests.
"""
import os
import random
import statistics
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(ROOT, "model"))
sys.path.insert(0, HERE)
import kv_model as M       # noqa: E402
import mcgen               # noqa: E402
import simnet              # noqa: E402
from test_kvs import BUILD, RTL, build      # noqa: E402

NET = [os.path.join(REPO, "netstack", "rtl", f) for f in
       ("rmii_rx.sv", "rmii_tx.sv", "net_rx.sv", "net_engine.sv", "net_ram.sv", "net_stack.sv")]
SRCS = RTL[:1] + NET + RTL[1:] + [os.path.join(ROOT, "board", "nexys_a7_kv_top.sv"),
                                  os.path.join(REPO, "dv", "tb", "xilinx_stubs.sv"),
                                  os.path.join(HERE, "tb", "kv_board_tb.sv"),
                                  os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]
CFG = dict(hb=10, pw=10, npages=16, sweep=16)
PARAMS = {"HB": CFG["hb"], "PW": CFG["pw"], "NPAGES": CFG["npages"], "CLK_HZ": 2_000_000_000}


def board_exe():
    return build("kv_board_tb", SRCS, PARAMS, "board", extra=["-DMIG_AW=15"])


class Board:
    """the simulated board, running until closed"""

    def __init__(self, name, plus=()):
        exe = board_exe()
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        self.dir = d
        self.log = open(os.path.join(d, "sim.log"), "w")
        self.p = subprocess.Popen(["stdbuf", "-oL", exe, "+net=unix:" + os.path.join(d, "cable"),
                                   "+verilator+rand+reset+2"] + list(plus), stdout=self.log, stderr=subprocess.STDOUT, cwd=d)
        self.net = simnet.SimNet(os.path.join(d, "cable"))
        self.model = M.KVS(**CFG)
        self.waiting = []                # answers still to come, in order: (expected payload, sent frame index)
        self.got = []                    # (request frame index, answer frame index, payload)

    def __del__(self):
        if self.p.poll() is None:        # a failed test: don't leave the simulator running
            self.p.kill()

    def wait_ready(self):
        """the index clear takes 2^HB DDR2 writes after calibration; ARP + ping show the stack is up"""
        self.net.ping(1)
        t = time.monotonic()
        while True:
            d = self.net.poll(5.0)
            assert d is not None and time.monotonic() - t < 120, "no ping answer"
            if d[0] == "icmp":
                break
        t = time.monotonic()
        while "READY" not in open(os.path.join(self.dir, "sim.log")).read():
            assert time.monotonic() - t < 300, "engine never ready"
            time.sleep(0.2)

    def send(self, text, sport=40000, rid=None):
        """one request datagram; the model's answers are what must come back. -> how many"""
        rid = random.randrange(65536) if rid is None else rid
        pl = M.request(text, rid)
        idx = self.net.udp(pl, sport=sport)
        ans = self.model.datagram(pl, 2)
        for a in ans:
            self.waiting.append((a, sport, idx))
        return len(ans)

    def collect(self, max_waiting=0, timeout=60):
        while len(self.waiting) > max_waiting:
            d = self.net.poll(timeout)
            assert d is not None, "no answer, %d still to come (next %r)" % (len(self.waiting), self.waiting[0][0][:80])
            if d[0] != "udp":
                continue
            _, dport, sport, pl, idx = d
            want, wport, ridx = self.waiting.pop(0)
            assert sport == M.PORT and dport == wport, (sport, dport, wport)
            assert pl == want, "answer differs\n got  %r\n want %r" % (pl[:300], want[:300])
            self.got.append((ridx, idx, pl))

    def finish(self):
        self.net.close()
        self.p.wait(timeout=120)
        self.log.close()
        rx, tx, n, kv, stack = [], [], None, None, None
        for line in open(os.path.join(self.dir, "sim.log")):
            f = line.split()
            if not f:
                continue
            if f[0] == "RX":
                rx.append(int(f[1]))
            elif f[0] == "TX":
                tx.append(int(f[1]))
            elif f[0] == "N":
                n = [int(v) for v in f[1:]]
            elif f[0] == "KV":
                kv = dict(zip(f[1::2], map(int, f[2::2])))
            elif f[0] == "STACK":
                stack = dict(zip(f[1::2], map(int, f[2::2])))
        assert n and n[2] == 0, open(os.path.join(self.dir, "sim.log")).read()[-2000:]
        return n, rx, tx, kv, stack


def test_board_traffic():
    b = Board("board_traffic")
    b.wait_ready()
    g = mcgen.Gen(21, quirky=True, flush=0.05, max_vlen=600, exptimes=(b"0", b"0", b"1000", b"-1"))
    r = random.Random(21)
    for i in range(150):
        # at most two requests on their way at once: the stack has two receive slots, and a long
        # request being handed to the engine (1 byte a clock) while two short ones arrive behind
        # it at line rate loses the third (see guide 76). A request with no answer (noreply) is
        # followed by a "version", whose answer shows it was done.
        if b.send(g.datagram(), sport=40000 + r.randrange(4)) == 0:
            b.send(b"version\r\n")
            b.collect()
        else:
            b.collect(max_waiting=r.choice((0, 0, 1)))
    # long answers: several datagrams each
    for i in range(4):
        b.send(b"set big%d 0 0 1400\r\n%s\r\n" % (i, bytes([97 + i]) * 1400))   # (one frame: <= 1472 bytes)
    b.send(b"get big0 big1 big2 big3\r\n")
    b.collect()
    # a restarted client: new port, request IDs from 0 again
    b.send(b"get big0\r\n", sport=40010, rid=0)
    b.send(b"get big0\r\n", sport=40011, rid=0)
    b.collect()
    n, rx, tx, kv, stack = b.finish()
    assert kv["dropped"] == 0 and stack["rx_drop"] == 0, (kv, stack)
    print("board traffic:", n, kv, stack)


def test_latency_throughput():
    b = Board("board_perf")
    b.wait_ready()
    b.send(b"set k 0 0 10\r\n0123456789\r\n")
    b.send(b"set v 0 0 1000\r\n%s\r\n" % (b"v" * 1000))
    b.collect()
    lat = {"get_hit": [], "get_miss": [], "set": [], "get_1000": []}
    for i in range(30):                  # one at a time: the unloaded latency
        for kind, text in (("get_hit", b"get k\r\n"), ("get_miss", b"get nokey\r\n"),
                           ("set", b"set s%d 0 0 10\r\n0123456789\r\n" % i), ("get_1000", b"get v\r\n")):
            b.got = []
            b.send(text)
            b.collect()
            lat[kind].append(b.got[0][:2])
    # back to back on the wire: what the board keeps up with (a request that finds every
    # request slot full is dropped and counted, as a busy memcached drops what its socket can't
    # hold). The testbench repeats a datagram from port 41000 200 times at line rate; the answers
    # are counted from its TX stamps (the cable's socket can't take them all as fast as that).
    n_tx0 = b.net.n_frames
    b.net.udp(M.request(b"get k\r\n", 7), sport=41000)
    while b.net.poll(10.0) is not None:
        pass
    n, rx, tx, kv, stack = b.finish()
    out = {}
    for kind, pairs in lat.items():
        clk = [tx[a] - rx[q] for q, a in pairs]
        # the request frame's own time on the wire: 4 clocks a byte from the first byte after
        # the SFD to the end of the FCS (frames shorter than 60 bytes are padded)
        own = [4 * (max(b.net.sent_len[q], 60) + 4) for q, a in pairs]
        out[kind] = (min(clk), statistics.median(clk), max(clk), statistics.median([c - o for c, o in zip(clk, own)]))
    # throughput: first request's first byte on the wire to the last answer's first byte
    first = rx[-200]
    answers = [t for t in tx if t > first]
    rate = len(answers) / ((answers[-1] - first) / 50e6)
    wire = 199 / ((rx[-1] - first) / 50e6)
    with open(os.path.join(BUILD, "perf.txt"), "w") as f:
        f.write("wire to wire (request's first byte -> answer's first byte), clocks of 20 ns, simulated:\n")
        for kind, (lo, med, hi, react) in out.items():
            f.write("  %-9s min %5d  median %7.1f  max %5d   (after the request's last byte: median %.0f)\n" % (
                kind, lo, med, hi, react))
        f.write("burst of 200 'get k' back to back (%.0f/s on the wire): %d answered at %.0f requests/s, "
                "%d dropped by the engine, %d by the stack (simulated, 50 MHz)\n" % (
                    wire, len(answers), rate, kv["dropped"], stack["rx_drop"]))
    print(open(os.path.join(BUILD, "perf.txt")).read())
    assert len(answers) + kv["dropped"] + stack["rx_drop"] == 200

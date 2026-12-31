"""The whole board in simulation (board/nexys_a7_mk_top.sv: netstack + mk_udp + mk_core) with a PC on
its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to tb/mk_board_tb.sv). The PC
is host/mk_host.py's client, so this runs exactly what a PC runs against the real board.

    python3 -m pytest -q mlkem/dv/test_board.py          (make -C mlkem board)
"""
import os
import subprocess
import sys
import time

import numpy as np

import mkdv as V
from mkdv import BUILD, REPO, VCOV, build

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
import wfnet           # noqa: E402
import mk_host as H    # noqa: E402
import mk_screen as SC  # noqa: E402
import mlkem_ref as R  # noqa: E402
import acvp            # noqa: E402

SPORT = 40000


class SimLink:
    """mk_host's transport over the simulated cable"""

    def __init__(self, net):
        self.net = net
        self.other = []

    def send(self, payload):
        self.net.udp(payload, H.PORT, sport=SPORT)

    def recv(self, timeout):
        d = self.net.poll(timeout)
        if d is None:
            return None
        src, dst, sport, dport, pl = d
        assert src == wfnet.BOARD_IP and dst == wfnet.PC_IP and sport == H.PORT and dport == SPORT
        return pl


class Sim:
    def __init__(self, name, sw=0x0000, args=()):
        exe = build("mk_board_tb", V.BOARD, tag="board")
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        self.dir = d
        cable = os.path.join(d, "cable")
        self.log = open(os.path.join(d, "sim.log"), "w")
        a = ["stdbuf", "-oL", exe, "+net=unix:" + cable, "+sw=%x" % sw, "+verilator+rand+reset+2"] + list(args)
        if VCOV:
            os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
            a.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
        self.p = subprocess.Popen(a, stdout=self.log, stderr=subprocess.STDOUT, cwd=d)
        self.net = wfnet.WfNet(cable)
        self.net.arp_request()
        t = time.monotonic()
        while self.net.n_arp_reply == 0:
            assert self.net.poll(1.0) is None and time.monotonic() - t < 60, "no ARP answer"
        self.b = H.Board(SimLink(self.net), timeout=60.0, tries=1)

    def __del__(self):
        if self.p.poll() is None:
            self.p.kill()

    def finish(self):
        self.net.close()
        self.p.wait(timeout=600)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()


def vals_from_stats(st, test_mode, bench=0, rates=None, ip=10):
    """the screen's values (mk_screen.VALS) from a stats reply"""
    w10, w11 = st["trng"], st["key"]
    ok, fail, why = (w10 >> 31) & 1, (w10 >> 30) & 1, (w10 >> 28) & 3
    v = dict(mode=test_mode, trng=(2 if why == 1 else 3 if why == 2 else 4) if fail else ok, bench=bench,
             jobs=st["jobs"], errs=st["errs"], ekbad=st["ekbad"], dkbad=st["dkbad"],
             key=((w11 >> 16) & 3) + 1 if w11 >> 31 else 0, pass_=st["pass"], fail=st["fail"],
             bits=st["trng_bits"], ones=w10 & 0xFFF, lcyc=st["lcyc"], req=st["req"], drop=st["drop"], ip=ip)
    idle = st["jobs"] == 0 and st["pass"] == 0 and st["fail"] == 0
    v["ljob"] = 6 if idle else (w11 >> 4) & 7
    v["lset"] = 3 if idle else w11 & 3
    v["lst"] = 9 if idle else (w11 >> 8) & 15
    v["pass"] = v.pop("pass_")
    for s_ in range(3):
        for k in range(3):
            v["us_%d_%d" % (s_, k)] = st["last_%d_%d" % (s_, k)]
            v["cnt_%d_%d" % (s_, k)] = st["cnt_%d_%d" % (s_, k)]
            v["rate_%d_%d" % (s_, k)] = rates[s_][k] if rates else 0
    return [v[n] for n in SC.VALS]


def read_frame(path):
    rows = [ln.strip() for ln in open(path) if ln.strip()]
    assert len(rows) == 480, len(rows)
    return np.array([[int(r[3 * i:3 * i + 3], 16) for i in range(640)] for r in rows])


def check_frame(path, st, test_mode, mask=("bits", "ones", "req"), **kw):
    """a VGA frame from the pins == mk_screen's picture of the stats, except the cells of fields that
    move while the frame is drawn (TRNG counters; the request counter counts the stats request)"""
    got = read_frame(path)
    want = SC.screen(vals_from_stats(st, test_mode, **kw))
    for row, col, w, kind, vi, cl, extra in SC.FIELDS:
        if SC.VALS[vi] in mask:
            got[16 * row:16 * row + 16, 8 * col:8 * col + 8 * w] = 0
            want[16 * row:16 * row + 16, 8 * col:8 * col + 8 * w] = 0
    bad = np.argwhere(got != want)
    assert len(bad) == 0, "frame differs at %d pixels, first (y, x) %s" % (len(bad), bad[:5].tolist())


def test_board_acvp_subset():
    """test mode (SW15): NIST vectors through the network - keygen and encaps with the vectors'
    seeds, load dk + decaps (a valid and a modified ciphertext), a bad ek and a bad dk rejected; the
    counters; a VGA frame from the pins == mk_screen's picture of the same counters"""
    v = acvp.load()
    s = Sim("board_acvp", sw=0x8000, args=["+frame=frame.txt"])
    b = s.b
    kg = [t for t in v["keyGen"]]
    for t in (kg[0], kg[30], kg[60]):                      # one of each set
        ek, cyc = b.keygen(t["ps"], t["d"], t["z"])
        assert ek == t["ek"], t["tc"]
    enc = [t for t in v["encapDecap"] if t["fn"] == "encapsulation"]
    for t in (enc[1], enc[26], enc[51]):
        K, c, cyc = b.encaps(t["ps"], t["ek"], t["m"])
        assert K == t["k"] and c == t["c"], t["tc"]
    dec = [t for t in v["encapDecap"] if t["fn"] == "decapsulation" and t["ps"] == 768]
    good = [t for t in dec if t["testPassed"]][0]
    bad = [t for t in dec if not t["testPassed"]][0]
    for t in (good, bad):
        b.load(768, t["dk"])
        K, _ = b.decaps(768, t["c"])
        assert K == t["k"], t["reason"]
    ekc = [t for t in v["encapDecap"] if t["fn"] == "encapsulationKeyCheck" and not t["testPassed"]][0]
    try:
        b.encaps(ekc["ps"], ekc["ek"], bytes(32))
        assert False, "bad ek taken"
    except H.BoardError as e:
        assert e.status == 1
    dkc = [t for t in v["encapDecap"] if t["fn"] == "decapsulationKeyCheck" and not t["testPassed"]][0]
    try:
        b.load(dkc["ps"], dkc["dk"])
        assert False, "bad dk taken"
    except H.BoardError as e:
        assert e.status == 2
    st = b.stats()
    log = s.finish()
    assert st["jobs"] == 3 + 3 + 4 + 2 and st["errs"] == 2 and st["ekbad"] == 1 and st["dkbad"] == 1, st
    assert st["bad"] == 0 and st["drop"] == 0, st
    assert st["cnt_0_0"] == 1 and st["cnt_1_0"] == 1 and st["cnt_2_0"] == 1 and st["cnt_1_2"] == 2, st
    check_frame(os.path.join(s.dir, "frame.txt"), st, test_mode=1)
    print(log[-600:])

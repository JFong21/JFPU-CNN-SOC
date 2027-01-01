"""The whole board in simulation (slam/board/nexys_a7_sl_top.sv: netstack + sl_udp + sl_core) with a
PC on its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to tb/sl_board_tb.sv),
speaking what the host tool speaks (host/sl_host.py's Client), at the Ethernet's own pace.

    python3 -m pytest -q slam/dv/test_board.py            (make -C slam board)

Checks:
  * the tour's first scans, two in flight as sl_host sends them: every pose reply == the model's;
    the whole map read back over UDP == the model's; the counters; the VGA picture off the pins ==
    sl_model.screen()
  * a configuration and a reset between scans; bad datagrams (magic, lengths, beam counts, an
    unknown command, another port) are counted and change nothing; scans sent back to back with no
    waiting: the ones with no free buffer are dropped and counted, and the replies == the model fed
    exactly the scans that got through
"""
import os
import subprocess
import sys
import time

import numpy as np

import sldv as V
from sldv import BUILD, HERE, NET, REPO, ROOT, VCOV, M

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
sys.path.insert(0, os.path.join(ROOT, "host"))
import wfnet             # noqa: E402
import sl_host as H      # noqa: E402

SRCS = NET + V.core_srcs() + [os.path.join(ROOT, "board", "nexys_a7_sl_top.sv"),
                              os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                              os.path.join(HERE, "tb", "sl_board_tb.sv"),
                              os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]
SPORT = 40000


class SimLink:
    """the Client's link over the simulated cable"""

    def __init__(self, net):
        self.net = net

    def send(self, payload, port=M.PORT):
        self.net.udp(payload, port, sport=SPORT)

    def recv(self, timeout):
        d = self.net.poll(timeout)
        if d is None:
            return None
        src, dst, sport, dport, pl = d
        assert src == wfnet.BOARD_IP and dst == wfnet.PC_IP and sport == M.PORT and dport == SPORT, d[:4]
        return pl


class Board:
    def __init__(self, name, extra=()):
        exe = V.build("sl_board_tb", SRCS, tag="board")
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
        self.link = SimLink(self.net)
        self.c = H.Client(self.link)

    def __del__(self):
        if self.p.poll() is None:
            self.p.kill()

    def finish(self):
        self.net.close()
        self.p.wait(timeout=600)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()

    def vga(self):
        rows = [l.split()[1] for l in open(os.path.join(self.dir, "out.vga"))]
        return np.array([[int(s[3 * i:3 * i + 3], 16) for i in range(640)] for s in rows], dtype=np.int64)


def check_replies(got, want):
    assert len(got) == len(want), (len(got), len(want))
    for g, w in zip(got, want):
        for k in ("seq", "pose", "dr", "score", "dx", "dy", "k", "used"):
            assert g[k] == w[k], (w["seq"], k, g[k], w[k])


def test_board_tour():
    """25 scans of the tour, two in flight; the map over UDP; the counters; the screen"""
    items, run = V.world_items(25)
    recs = [it[1] for it in items]
    b = Board("board_tour", extra=["+vga"])
    got = b.c.run(recs, window=2, timeout=300)
    L = b.c.read_map(timeout=300)
    st = b.c.query()
    b.finish()
    s = M.Slam()
    want = [dict(s.scan(r)) for r in recs]
    check_replies(got, want)
    assert (L == s.L).all(), "map: %d cells differ" % (L != s.L).sum()
    assert st["scans"] == 25 and st["dropped"] == 0 and st["bad"] == 0 and st["replies"] == 25
    assert st["map_reads"] == 256 and st["rx_dgram"] == 25 + 256 + 1 and st["rep_dropped"] == 0
    assert st["used"] == want[-1]["used"] and st["score"] == want[-1]["score"]
    assert st["last_clk"] == got[-1]["clocks"] and st["match_clk"] + st["update_clk"] == st["last_clk"]
    img = b.vga()
    ref = M.screen(s, M.dynamic_text(M.text_values(s, clocks=got[-1]["clocks"])))
    d = np.argwhere(img != ref)
    assert not len(d), "VGA: %d pixels differ, first %s" % (len(d), d[0])


def test_board_protocol():
    """configuration, reset, bad datagrams, and an overrun that drops scans"""
    items, run = V.world_items(14, start=300)
    recs = [it[1] for it in items]
    b = Board("board_protocol")
    c = b.c
    cfg = dict(M.CFG_DEF, k=20, step=48, lxy=3, lth=1, locc=200, sx=250 * 256 + 3, sy=260 * 256 + 9, sth=3000)
    st = c.config(cfg)
    assert st["cfgs"] == 1
    c.reset(timeout=300)
    g1 = c.run(recs[:4], timeout=300)
    # bad datagrams: none may change anything
    good = M.scan_bytes(recs[4])
    for bad in [b"XL" + good[2:], good[:-2], good + b"\x00\x00", good[:18] + b"\x00\x00" + good[20:],
                good[:18] + b"\x02\xd1" + good[20:], b"SLZ", b"SLM\x00", b"SLC" + bytes(5)]:
        b.link.send(bad)
        c.query()                                    # (one at a time: the stack drops what comes while it sends)
    b.link.send(good, port=M.PORT + 1)               # another port: no app there
    st = c.query()
    assert st["bad"] == 8 and st["scans"] == 4 and st["dropped"] == 0
    # four scans back to back, no waiting: two buffers, so some are dropped
    for r in recs[4:10]:
        c.send_scan(r)
    t = time.monotonic()
    while True:                                      # until every scan is done or dropped
        st = c.query()
        if st["scans"] + st["dropped"] == 10:
            break
        assert time.monotonic() - t < 300
    c.pump(lambda: len(c.replies) == st["scans"], 60)
    n_through = len(c.replies) - 4
    assert st["dropped"] == 6 - n_through and st["dropped"] > 0, (st["dropped"], n_through)
    g2 = c.replies[4:]
    # the rest, waited for
    g3 = c.run(recs[10:], timeout=300)
    b.finish()
    s = M.Slam(**M.cfg_as_board(cfg))
    seqs = {g["seq"] for g in g2}
    want = [dict(s.scan(r)) for r in recs[:4]]
    want2 = [dict(s.scan(r)) for r in recs[4:10] if r["seq"] in seqs]
    want3 = [dict(s.scan(r)) for r in recs[10:]]
    check_replies(g1, want)
    check_replies(g2, want2)
    check_replies(g3, want3)


def _counted_bad(pl):
    """what sl_udp counts as bad (slam/README.md "Protocol"): 3 bytes or more, and wrong"""
    if len(pl) < 3:
        return False
    if pl[:2] != b"SL":
        return True
    cmd = pl[2:3]
    if cmd == b"S":
        if len(pl) < 26:
            return True
        n = int.from_bytes(pl[18:20], "big")
        return n == 0 or n > M.NBMAX or len(pl) != 24 + 2 * n
    if cmd == b"C":
        return len(pl) != 28
    if cmd == b"M":
        return len(pl) != 5
    return cmd not in (b"R", b"Q")


def test_board_fuzz():
    """300 random broken datagrams (random bytes, cut or grown scans, wrong beam counts, wrong
    lengths of every command) between scans: the bad counter counts exactly the ones the README
    calls bad, and the scans around them stay bit-exact with the model"""
    rng = np.random.default_rng(11)
    items, _ = V.world_items(8, start=200)
    recs = [it[1] for it in items]
    b = Board("board_fuzz")
    c = b.c
    got = c.run(recs[:4], timeout=300)
    nbad = 0
    for i in range(300):
        good = bytearray(M.scan_bytes(recs[4 + i % 4]))
        kind = i % 6
        if kind == 0:
            pl = bytes(rng.integers(0, 256, int(rng.integers(1, 80)), dtype=np.uint8))
        elif kind == 1:                              # a scan cut or grown
            n = int(rng.integers(1, len(good) - 1))
            pl = bytes(good[:n]) if rng.random() < 0.5 else bytes(good) + bytes(int(rng.integers(1, 30)))
        elif kind == 2:                              # a scan with a wrong beam count
            v = int(rng.choice([0, 721, 1000, 65535, len(recs[4 + i % 4]["ranges"]) + int(rng.choice([-1, 1]))]))
            good[18:20] = v.to_bytes(2, "big")
            pl = bytes(good)
        elif kind == 3:                              # config, map read of the wrong length
            cmd = [b"SLC", b"SLM"][int(rng.integers(0, 2))]
            n = int(rng.integers(0, 40))
            if (cmd == b"SLC" and n == 23) or (cmd == b"SLM" and n == 2):
                n += 1
            pl = cmd + bytes(rng.integers(0, 256, n, dtype=np.uint8))
        elif kind == 4:                              # an unknown command
            pl = b"SL" + bytes([int(rng.choice([ord("A"), ord("s"), 0, 255, ord("P")]))]) + bytes(int(rng.integers(0, 30)))
        else:                                        # a bad magic on a real command
            pl = bytes([ord("S"), int(rng.integers(0, 256)) | 0x80]) + bytes(good[2:])
        assert not (len(pl) >= 3 and pl[:2] == b"SL" and pl[2:3] in (b"R", b"Q")), pl[:4]
        nbad += _counted_bad(pl)
        b.link.send(pl)
        c.query()                                    # one at a time: the stack drops what comes while it answers
    st = c.query()
    assert st["bad"] == nbad and st["scans"] == 4 and st["dropped"] == 0, (st, nbad)
    got += c.run(recs[4:], timeout=300)
    b.finish()
    s = M.Slam()
    check_replies(got, [dict(s.scan(r)) for r in recs])

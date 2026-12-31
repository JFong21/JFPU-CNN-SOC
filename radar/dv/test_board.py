"""The whole board in simulation (radar/board/nexys_a7_rd_top.sv: netstack + rd_udp + rd_core) with a
PC on its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to tb/rd_board_tb.sv).

    python3 -m pytest -q radar/dv/test_board.py            (make -C radar board)

The PC sends exactly what the host tool sends (host/rd_host.py), at the Ethernet's own pace (the
RMII pins: a byte every 4 clocks). Checks:
  * street frames, the PC waiting for each frame's targets as rd_host does: every reply == the
    model's (frame number, count, every target), the counters
  * a configuration datagram ('C') and queries ('Q') between frames; bad datagrams (magic, length,
    chirp number), another port: counted, nothing else changes
  * frames sent back to back without waiting: the stack holds and drops chirps while the Doppler pass
    runs; the chirps lost are counted, and every frame the board finishes == the model fed exactly
    the chirps the core took
"""
import os
import sys
import time

import numpy as np

import rddv as V
from rddv import BUILD, HERE, NET, REPO, ROOT, VCOV, M, S, build, core_srcs

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
sys.path.insert(0, os.path.join(ROOT, "host"))
import wfnet             # noqa: E402
import rd_host as H      # noqa: E402
import subprocess        # noqa: E402

SRCS = NET + core_srcs() + [os.path.join(ROOT, "rtl", "rd_udp.sv"),
                            os.path.join(ROOT, "board", "nexys_a7_rd_top.sv"),
                            os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                            os.path.join(HERE, "tb", "rd_board_tb.sv"),
                            os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]
SPORT = 40000


class Board:
    """the simulated board and the PC on its cable"""

    def __init__(self, name, sw=0x0000, extra=()):
        exe = build("rd_board_tb", SRCS, tag="board")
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
        self.targets = []

    def __del__(self):
        if self.p.poll() is None:
            self.p.kill()

    def handle(self, d):
        src, dst, sport, dport, pl = d
        assert src == wfnet.BOARD_IP and dst == wfnet.PC_IP
        if pl[:3] == b"RDS":
            assert sport == M.CPORT and dport == 40001
            self.stats.append(M.parse_stats(pl))
        else:
            assert sport == M.PORT and dport == SPORT and pl[:3] == b"RDT", (sport, dport, pl[:8])
            self.targets.append(M.parse_targets(pl))

    def pump(self, until, secs=600):
        t = time.monotonic()
        while not until():
            d = self.net.poll(1.0)
            if d:
                self.handle(d)
            assert time.monotonic() - t < secs, "timed out"

    def control(self, payload):
        n = len(self.stats)
        self.net.udp(payload, M.CPORT, sport=40001)
        self.pump(lambda: len(self.stats) > n, 120)
        return self.stats[-1]

    def query(self):
        return self.control(b"Q")

    def send(self, payload, port=M.PORT):
        self.net.udp(payload, port, sport=SPORT)

    def frame(self, x, frame_no, wait=True):
        n = len(self.targets)
        for dg in H.chirp_datagrams(x, frame_no):
            self.send(dg)
        if wait:
            self.pump(lambda: len(self.targets) > n)
            return self.targets[-1]

    def finish(self):
        self.net.close()
        self.p.wait(timeout=300)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()

    def chirps(self):
        return [tuple(int(v) for v in l.split()[1:]) for l in open(os.path.join(self.dir, "out.chirps"))]


def model_of(frames, cfgs=None):
    """frames: [(x, frame_no)] fully received -> CoreModel"""
    m = V.CoreModel()
    for i, (x, no) in enumerate(frames):
        if cfgs and i in cfgs:
            m.apply(dict(kind="G", cfg=cfgs[i]))
        for it in V.frame_items(x, no):
            m.apply(it)
    return m


def check_replies(got, m):
    assert len(got) == len(m.replies), (len(got), len(m.replies))
    for i, (g, r) in enumerate(zip(got, m.replies)):
        assert g["frame"] == r["frame"] and g["total"] == r["total"] and g["dets"] == r["dets"], (
            i, g["frame"], g["total"], r["total"], g["dets"][:3], r["dets"][:3])


def test_board_street():
    """three street frames, each waited for; a new configuration and bad datagrams between them"""
    st = H.Street(5)
    b = Board("board_street")
    frames = []
    for i in range(3):
        if i == 1:
            stc = b.control(H.cfg_datagram(dict(M.CFG_DEF, notch=1, go=1)))
            assert stc["cfg"] >> 16 & 0xFF == 1 and stc["cfg"] & 0x100
            dg = H.chirp_datagrams(np.zeros((128, 512), np.int16), 9)[3]
            b.send(b"XY" + dg[2:])                             # wrong magic
            b.send(dg[:-2])                                    # short
            b.send(dg[:3] + bytes([200]) + dg[4:])             # chirp number over 127
            b.send(dg, 40002)                                  # another port: no app there
        x = st.frame()
        frames.append((x, 100 + i))
        b.frame(x, 100 + i)
    s = b.query()
    b.finish()
    m = model_of(frames, {1: dict(notch=1, go=1)})
    check_replies(b.targets, m)
    assert s["frames"] == 3 and s["dgrams"] == 3 * 128 and s["bad"] == 3 and s["lost"] == 0
    assert s["targets"] == m.targets and s["replies"] == 3 and s["skipped"] == 0
    assert s["stack"] == 0                                     # (rd_udp takes and ignores other ports)
    assert all(t["cycles"] > 100_000 for t in b.targets)


def test_board_overrun():
    """three frames sent back to back: while a frame's Doppler pass runs (~33,000 clocks, ~8
    datagrams' wire time) the board takes no chirp; the stack holds two and drops the rest. Lost
    chirps are counted, and every finished frame == the model fed exactly the chirps taken."""
    rng = np.random.default_rng(8)
    tg = [(50.0, 10.0, 26.0), (150.0, -20.0, 26.0)]
    xs = [S.scene(rng, tg, sigma=2.0) for _ in range(3)]
    b = Board("board_overrun")
    for i, x in enumerate(xs):
        b.frame(x, 200 + i, wait=False)
    b.pump(lambda: len(b.targets) >= 2, 900)
    time.sleep(2.0)
    s = b.query()
    log = b.finish()
    taken = b.chirps()
    m = V.CoreModel()
    for c, fr in taken:
        m.apply(dict(kind="C", chirp=c, frame=fr, data=np.asarray(xs[fr - 200][c], np.int64).astype(">i2").tobytes()))
    check_replies(b.targets, m)
    assert s["lost"] == m.lost and m.lost > 0 and s["wait"] > 0
    assert len(taken) + m.lost >= 2 * 128 and "rx_drop 0" not in log

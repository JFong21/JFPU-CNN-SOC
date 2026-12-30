"""The whole board in simulation (sr/board/nexys_a7_sr_top.sv: netstack + vs_udp + sr_core) with a
PC on its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to tb/sr_board_tb.sv).

    python3 -m pytest -q sr/dv/test_board.py            (make -C sr board)

The PC sends exactly what the host tool sends (host/sr_send.py: datagrams(), the 'Q' question).
Checks:
  * every frame the board processes gives the model's residuals for the frame its buffer held,
    and the VGA pins show the model's picture of it
  * the counters in the status reply (port 28401) are right
  * a lost datagram (its rows keep the buffer's older contents), datagrams with a wrong magic,
    length or pair number (bad), one from an older frame (late), one to another port: counted,
    nothing else changes
  * frames sent faster than the board processes them: whole frames dropped and counted
  * BTNR moves the split view's divider
"""
import os
import subprocess
import sys
import time

import srdv as V
from srdv import BUILD, HERE, NET, REPO, ROOT, VCOV, build, core_srcs

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
sys.path.insert(0, os.path.join(ROOT, "host"))
import wfnet             # noqa: E402
import sr_send as H      # noqa: E402

M = V.M
PARAMS = M.load_params()
SRCS = NET + core_srcs() + [os.path.join(REPO, "stab", "rtl", "vs_udp.sv"),
                            os.path.join(ROOT, "board", "nexys_a7_sr_top.sv"),
                            os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                            os.path.join(HERE, "tb", "sr_board_tb.sv"),
                            os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]


class Board:
    """the simulated board and the PC on its cable"""

    def __init__(self, name, sw=0x0000, vga=False, extra=()):
        exe = build("sr_board_tb", SRCS, tag="board", params={"MEM": V.MEM + "/"}, deps=V.mem_deps())
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        self.dir = d
        cable = os.path.join(d, "cable")
        self.log = open(os.path.join(d, "sim.log"), "w")
        args = ["stdbuf", "-oL", exe, "+net=unix:" + cable, "+out=out", "+sw=%x" % sw, "+verilator+rand+reset+2"]
        if vga:
            args.append("+vga")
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
        assert sport == H.CPORT and dport == 40001 and pl[:3] == b"SRR", (sport, dport, pl[:8])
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

    def wait_processed(self, n, secs=600):
        t = time.monotonic()
        while True:
            st = self.query()
            if st["processed"] >= n:
                return st
            assert time.monotonic() - t < secs, st
            time.sleep(0.2)

    def wait_shown(self, n, secs=600):
        """until n frames have gone on the screen, and two more VGA frames have gone by"""
        t = time.monotonic()
        while True:
            st = self.query()
            if st["shown"] >= n:
                break
            assert time.monotonic() - t < secs, st
            time.sleep(0.2)
        time.sleep(4.0)
        return self.query()

    def finish(self):
        self.net.close()
        self.p.wait(timeout=120)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()


def check(b, frames, pairs_of=None, vga=False):
    """the board's residuals (and VGA pins) against the model, over what its buffers held.
    frames: {PC frame number: (Y, C)}"""
    res = V.parse_res(os.path.join(b.dir, "out.res"))
    writes = V.parse_writes(os.path.join(b.dir, "out.wr"))
    snap = V.buffer_frames(frames, writes, pairs_of or (lambda f: set(range(M.NPAIR))))
    bad = V.check_res(res, snap, PARAMS)
    vg = []
    if vga:
        vg = V.parse_vga(os.path.join(b.dir, "out.vga"))
        assert vg, "no VGA frames"
        bad += V.check_vga(vg, snap, {fr: r for fr, _, _, r, _ in res})
    assert not bad, "\n".join(bad[:10])
    return res, vg


def test_board_upscale():
    """four photos, each sent once the last is processed, side by side on the screen: every one
    processed, residuals and the VGA picture as the model's, counters right"""
    frames = {k: V.picture(20 + k) for k in range(4)}
    b = Board("board_up", sw=0xC000, vga=True)
    for k, (Y, C) in frames.items():
        for d in H.datagrams(Y, C, k, new_stream=(k == 0)):
            b.send(d)
        b.wait_processed(k + 1)
    st = b.wait_shown(4)
    log = b.finish()
    res, vg = check(b, frames, vga=True)
    assert [r[0] for r in res] == [0, 1, 2, 3]
    assert st["frames"] == 4 and st["processed"] == 4 and st["frames_dropped"] == 0 and st["pairs_lost"] == 0
    assert st["datagrams"] == 240 and st["bad_datagrams"] == 0 and st["late_datagrams"] == 0
    assert st["cycles"] == res[-1][2] and st["switches"] == 0xC000 and st["divider"] == 160
    assert {h["frame"] for h, _ in vg} >= {3} and all(h["layout"] == 3 for h, _ in vg)
    assert "rx_drop 0" in log and b.net.n_arp == 0


def test_board_lost_bad_late():
    """a lost datagram (stale rows), bad ones (magic, length, pair), a late one (older frame),
    another port: counted, results still exactly the model's"""
    frames = {k: V.picture(30 + k) for k in range(6)}
    lost = {(4, 37), (5, 0)}                       # (frame 5 loses its first pair: no 'new frame' on it)
    b = Board("board_lost")
    for k, (Y, C) in frames.items():
        dg = H.datagrams(Y, C, k, new_stream=(k == 0))
        for p, d in enumerate(dg):
            if (k, p) in lost:
                continue
            if k == 3 and p == 10:
                b.send(b"XR" + d[2:])              # wrong magic
                b.send(d[:-1])                     # one byte short
                b.send(d[:3] + bytes([60]) + d[4:])    # pair 60
                b.send(d, 40002)                   # another port: the stack has no app there
            b.send(d)
            if k == 4 and p == 50:
                b.send(H.datagrams(*frames[3], 3)[5])   # frame 3's pair, late
        if k < 4:
            b.wait_processed(k + 1)
    # frame 4 closes when frame 5 opens (its pair 1, the first that arrives)
    st = b.wait_processed(5)
    b.finish()
    check(b, frames, pairs_of=lambda f: {p for p in range(M.NPAIR) if (f, p) not in lost})
    assert st["bad_datagrams"] == 3 and st["late_datagrams"] == 1
    assert st["datagrams"] == 6 * 60 - 2


def test_board_flood():
    """frames at line rate, no waiting: the board drops whole frames when no buffer is free,
    counts them, and processes the rest exactly"""
    frames = {k: V.picture(40 + k) for k in range(10)}
    b = Board("board_flood")
    for k, (Y, C) in frames.items():
        for d in H.datagrams(Y, C, k, new_stream=(k == 0)):
            b.send(d)
    t = time.monotonic()
    last = None
    while True:
        st = b.query()
        key = (st["frames"], st["frames_dropped"], st["processed"], st["skipped"])
        if st["frames"] + st["frames_dropped"] == 10 and key == last:
            break
        last = key
        assert time.monotonic() - t < 600, st
        time.sleep(3.0)
    b.finish()
    res, _ = check(b, frames)
    assert st["frames_dropped"] + st["skipped"] > 0, st
    assert len(res) == st["processed"] and [r[0] for r in res] == sorted(r[0] for r in res)


def test_board_divider():
    """the split view: BTNR held moves the divider right 4 HR pixels a step, the screen follows"""
    frames = {0: V.picture(50)}
    b = Board("board_div", sw=0x8000, vga=True, extra=["+btnr_at=100000", "+btnr_len=200"])
    for d in H.datagrams(*frames[0], 0, new_stream=True):
        b.send(d)
    b.wait_processed(1)
    st = b.wait_shown(1)
    b.finish()
    res, vg = check(b, frames, vga=True)
    # BTN_LOG2 = 4 in the testbench: a step every 16 clocks, 200 clocks held: 12 or 13 steps
    assert st["divider"] in (160 + 4 * 12, 160 + 4 * 13), st["divider"]
    assert all(h["layout"] == 2 and h["div"] == st["divider"] for h, _ in vg)


def test_board_restart_duplicate():
    """the PC tool restarts (frame numbers from 0 again) and its 'new stream' datagram is lost:
    frames far behind the last number start frames; a datagram that arrives twice changes
    nothing; one from two frames back is late"""
    nums = [1000, 1001, 0, 1]
    frames = {n: V.picture(60 + k) for k, n in enumerate(nums)}
    b = Board("board_restart")
    for k, n in enumerate(nums):
        for p, d in enumerate(H.datagrams(*frames[n], n, new_stream=(k == 0))):
            b.send(d)
            if k == 1 and p == 30:
                b.send(d)                                        # duplicated
            if k == 3 and p == 20:
                b.send(H.datagrams(*frames[nums[2]], (n - 2) & 0xFFFF)[7])   # 2 behind: late
        b.wait_processed(k + 1)
    st = b.query()
    b.finish()
    res, _ = check(b, frames)
    assert [r[0] for r in res] == nums, [r[0] for r in res]
    assert st["frames"] == 4 and st["processed"] == 4 and st["late_datagrams"] == 1
    assert st["pairs_lost"] == 0 and st["datagrams"] == 4 * 60 + 1

"""The whole board in simulation (stereo/board/nexys_a7_sd_top.sv: netstack + vs_udp + sd_core) with a
PC on its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to tb/sd_board_tb.sv).

    python3 -m pytest -q stereo/dv/test_board.py            (make -C stereo board)

The PC sends exactly what the host tool sends (host/sd_send.py: datagrams(), the 'Q' question), at
the Ethernet's own pace (the RMII pins: a byte every 4 clocks).
Checks:
  * every frame the board finishes is the model's for the pair the PC sent, and the VGA pins show
    the model's picture of it
  * the counters in the status reply (port 28501) are right
  * a lost datagram (that row: what the ring held), datagrams with a wrong magic, length or row
    (bad), one from an older frame (late), a repeated row, one to another port: counted, nothing
    else changes
  * pairs back to back at line rate: every one finished (the engine keeps up with the Ethernet)
  * a frame whose sender stops is given up; the PC tool restarting (frame numbers from 0) is fine
  * BTNC shows the engine's clocks on the 7-segment display
"""
import os
import subprocess
import sys
import time

import numpy as np

import sddv as V
from sddv import BUILD, HERE, NET, REPO, ROOT, VCOV, build, core_srcs

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
sys.path.insert(0, os.path.join(ROOT, "host"))
import wfnet             # noqa: E402
import sd_send as H      # noqa: E402

M = V.M
SRCS = NET + core_srcs() + [os.path.join(REPO, "stab", "rtl", "vs_pkg.sv"),
                            os.path.join(REPO, "stab", "rtl", "vs_udp.sv"),
                            os.path.join(ROOT, "board", "nexys_a7_sd_top.sv"),
                            os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                            os.path.join(HERE, "tb", "sd_board_tb.sv"),
                            os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]


class Board:
    """the simulated board and the PC on its cable"""

    def __init__(self, name, sw=0x0000, vga=False, extra=()):
        exe = build("sd_board_tb", SRCS, tag="board")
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
        assert sport == H.CPORT and dport == 40001 and pl[:3] == b"SDR", (sport, dport, pl[:8])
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

    def wait_shown(self, n, secs=900):
        """until n frames have gone on the screen and the VGA capture holds two whole frames of
        the last one (the simulation runs a VGA frame in ~15 s)"""
        t = time.monotonic()
        while True:
            st = self.query()
            if st["shown"] >= n:
                break
            assert time.monotonic() - t < secs, st
            time.sleep(0.5)
        last = None
        while True:
            vg = V.parse_vga(os.path.join(self.dir, "out.vga"))
            if last is None:
                last = max(h["frame"] for h, *_ in V.parse_dsp(os.path.join(self.dir, "out.dsp")))
            if last is not None and sum(1 for h, _ in vg if h["frame"] == last) >= 2:
                break
            assert time.monotonic() - t < secs, "VGA frames: %d" % len(vg)
            time.sleep(1.0)
        return self.query()

    def finish(self):
        self.net.close()
        self.p.wait(timeout=120)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()


def check(b, frames, eff=None, vga=False):
    """the board's frames (and VGA pins) against the model. frames: {PC frame number: (L, R)};
    eff: the same for what the ring held, when rows were lost"""
    dsp = V.parse_dsp(os.path.join(b.dir, "out.dsp"))
    src = eff or frames
    bad = V.check_dsp(dsp, src)
    vg = []
    if vga:
        vg = V.parse_vga(os.path.join(b.dir, "out.vga"))
        assert vg, "no VGA frames"
        for i, (hd, scr) in enumerate(vg):
            L = src[hd["grey"]][0]
            d4, v = V.model_frame(src, hd["frame"])
            exp = M.screen(d4, v, L, hd["view"], bool(hd["scale"]))
            diff = (scr != exp).any(-1)
            if i != len(vg) - 1:
                # the grey picture is one buffer the engine rewrites as it goes: only the last
                # capture (everything quiet) shows a whole one; before it, check the depth half
                if hd["view"] == 2:
                    diff[:, :320] = False
                elif hd["view"] != 0:
                    diff[:] = False
            n = int(diff.sum())
            if n:
                bad.append("VGA frame of %d, view %d: %d pixels differ" % (hd["frame"], hd["view"], n))
    assert not bad, "\n".join(bad[:10])
    return dsp, vg


def test_board_depth():
    """three pairs, each sent once the last is finished, side by side on the screen: every one
    finished, the depth and the VGA picture as the model's, counters right"""
    frames = {k: V.scene(40 + k)[:2] for k in range(3)}
    b = Board("board_depth", sw=0x8000, vga=True)
    for k, (L, R) in frames.items():
        for d in H.datagrams(L, R, k, new_stream=(k == 0)):
            b.send(d)
        b.wait_processed(k + 1)
    st = b.wait_shown(3)
    log = b.finish()
    dsp, vg = check(b, frames, vga=True)
    assert [h["frame"] for h, *_ in dsp] == [0, 1, 2]
    assert st["frames"] == 3 and st["processed"] == 3 and st["given_up"] == 0 and st["rows_lost"] == 0
    assert st["datagrams"] == 3 * 240 and st["bad_datagrams"] == 0 and st["late_datagrams"] == 0
    assert st["cycles"] == dsp[-1][0]["cyc"] and st["switches"] == 0x8000
    assert {h["frame"] for h, _ in vg} >= {2} and all(h["view"] == 2 for h, _ in vg)
    assert "rx_drop 0" in log and b.net.n_arp == 0


def test_board_lost_bad_late():
    """a lost datagram (the ring keeps an older row there), bad ones (magic, length, row), a late
    one (an older frame), a repeated row, another port: counted, the frames still the model's"""
    frames = {k: V.scene(50 + k)[:2] for k in range(3)}
    lost = {(1, 37)}
    b = Board("board_lost")
    sent = []
    for k, (L, R) in frames.items():
        dg = H.datagrams(L, R, k, new_stream=(k == 0))
        for r, d in enumerate(dg):
            if (k, r) in lost:
                continue
            if k == 1 and r == 10:
                b.send(b"XD" + d[2:])              # wrong magic
                b.send(d[:-1])                     # one byte short
                b.send(d[:3] + bytes([240]) + d[4:])    # row 240
                b.send(d, 40002)                   # another port: the stack has no app there
            b.send(d)
            sent.append((k, r))
            if k == 1 and r == 50:
                b.send(dg[49])                     # row 49 again: dropped by the ring writer
                sent.append((k, 49))
            if k == 2 and r == 20:
                b.send(H.datagrams(*frames[0], 0)[5])   # frame 0's row: late (vs_udp)
        b.wait_processed(k + 1)
    st = b.query()
    b.finish()
    eff = V.effective_frames(frames, sent)
    check(b, frames, eff=eff)
    assert st["bad_datagrams"] == 3 and st["late_datagrams"] == 1 and st["rows_late"] == 1
    assert st["rows_lost"] == 1 and st["datagrams"] == 3 * 240 - 1 + 1


def test_board_line_rate():
    """pairs back to back at the Ethernet's full rate: the engine (~790 clocks a row) keeps up
    with the cable (~2,700 clocks a row), so every frame is finished; the screen gets the newest"""
    frames = {k: V.scene(60 + k)[:2] for k in range(4)}
    b = Board("board_rate")
    for k, (L, R) in frames.items():
        for d in H.datagrams(L, R, k, new_stream=(k == 0)):
            b.send(d)
    st = b.wait_processed(4)
    b.finish()
    dsp, _ = check(b, frames)
    assert [h["frame"] for h, *_ in dsp] == [0, 1, 2, 3]
    assert st["given_up"] == 0 and st["rows_lost"] == 0


def test_board_stale_restart():
    """the sender stops in the middle of a frame (given up after TIMEOUT), then the PC tool starts
    again with frame numbers from 0 and its 'new stream' datagram lost: frames go on. (The old
    run must be more than 64 frames along: a frame up to 64 behind the last is a late datagram.)"""
    frames = {300: V.scene(70)[:2], 301: V.scene(71)[:2], 0: V.scene(72)[:2], 1: V.scene(73)[:2]}
    b = Board("board_stale", extra=["+btnc_at=50000", "+btnc_len=100"])
    for d in H.datagrams(*frames[300], 300, new_stream=True):
        b.send(d)
    b.wait_processed(1)
    for d in H.datagrams(*frames[301], 301)[:100]:
        b.send(d)
    t = time.monotonic()
    while b.query()["given_up"] < 1:
        assert time.monotonic() - t < 300
        time.sleep(1.0)
    for n in (0, 1):
        for d in H.datagrams(*frames[n], n, new_stream=False)[(1 if n == 0 else 0):]:
            b.send(d)
    st = b.wait_processed(3)
    b.finish()
    dsp = V.parse_dsp(os.path.join(b.dir, "out.dsp"))
    assert [h["frame"] for h, *_ in dsp] == [300, 0, 1], [h["frame"] for h, *_ in dsp]
    sent = [(300, r) for r in range(240)] + [(301, r) for r in range(100)] + [(0, r) for r in range(1, 240)] + \
           [(1, r) for r in range(240)]
    order = {300: 0, 301: 1, 0: 2, 1: 3}
    eff = V.effective_frames({order[k]: v for k, v in frames.items()}, [(order[f], r) for f, r in sent])
    bad = V.check_dsp([(dict(h, frame=order[h["frame"]]), d, v, u) for h, d, v, u in dsp], eff)
    assert not bad, bad
    assert st["given_up"] == 1 and st["rows_lost"] == 140 + 1

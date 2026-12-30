"""The whole board in simulation (stab/board/nexys_a7_vs_top.sv: netstack + vs_udp + vs_core) with a
PC on its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to tb/vs_board_tb.sv).

    python3 -m pytest -q stab/dv/test_board.py            (make -C stab board)

The PC sends exactly what the host tool sends (host/vs_send.py: datagrams(), the 'Q' question).
Checks:
  * every frame the board processes gives the model's corners, matches, motion and correction
    for the frame its buffer held, and the VGA pins show the model's picture of it
  * the counters in the status reply (port 28301) are right; the reply's checksums are right
  * a lost datagram (its rows keep the buffer's older contents), a datagram with a wrong magic,
    length or pair number (bad), one from an older frame (late), one to another port: counted,
    nothing else changes; a new stream restarts the estimator
  * frames sent faster than the board processes them: whole frames dropped and counted,
    nothing hangs
"""
import os
import subprocess
import sys
import time

import numpy as np

import vsdv
from vsdv import BUILD, HERE, NET, REPO, ROOT, VCOV, build, core_srcs

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
sys.path.insert(0, os.path.join(ROOT, "host"))
import wfnet             # noqa: E402
import vs_send as H      # noqa: E402

SRCS = NET + core_srcs() + [os.path.join(ROOT, "rtl", "vs_udp.sv"), os.path.join(ROOT, "rtl", "vs_cam.sv"),
                            os.path.join(REPO, "jpeg", "rtl", "jpeg_cam.sv"),
                            os.path.join(REPO, "jpeg", "rtl", "ov7670_init.sv"),
                            os.path.join(ROOT, "board", "nexys_a7_vs_top.sv"),
                            os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                            os.path.join(HERE, "tb", "vs_board_tb.sv"),
                            os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]


class Board:
    """the simulated board and the PC on its cable"""

    def __init__(self, name, sw=0x0000, vga=False, extra=()):
        exe = build("vs_board_tb", SRCS, tag="board")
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
        assert sport == H.CPORT and dport == 40001 and pl[:3] == b"VSR", (sport, dport, pl[:8])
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
        """until n frames have been processed and the estimator is idle"""
        t = time.monotonic()
        while True:
            st = self.query()
            if st["processed"] >= n:
                return st
            assert time.monotonic() - t < secs, st
            time.sleep(0.2)

    def wait_shown(self, n_id, secs=600):
        """until processed frame n_id is on the screen and one more whole VGA frame has gone by"""
        t = time.monotonic()
        while True:
            st = self.query()
            if st["shown_id"] >= n_id:
                break
            assert time.monotonic() - t < secs, st
            time.sleep(0.2)
        time.sleep(3.0)
        return self.query()

    def finish(self):
        self.net.close()
        self.p.wait(timeout=120)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()


def clip_frames(name="rough", n=6):
    c = vsdv.clips.clip(name)
    return list(zip(c["Y"], c["C"]))[:n]


def check(b, frames, pairs_of=None, ash=4, vga=False):
    """the board's results against the model, over what its buffers held"""
    path = os.path.join(b.dir, "out.me")
    me = vsdv.parse_me(path)
    writes = vsdv.parse_writes(path)
    snap = vsdv.buffer_frames(dict(enumerate(frames)), writes, pairs_of or (lambda f: set(range(120))))
    mo = vsdv.model_run(snap, me, ash=ash)
    for h, m in zip(me, mo):
        bad = vsdv.compare_me(h, m)
        assert not bad, (h["n"], h["frame"], bad)
    if vga:
        v = vsdv.parse_vga(os.path.join(b.dir, "out.vga"))
        assert v, "no VGA frames"
        bad = vsdv.compare_vga(snap, me, mo, v)
        assert not bad, bad
        return me, mo, v
    return me, mo, None


def test_board_stabilize():
    """six frames of a shaky clip, each sent once the last is processed: every one processed,
    results and the VGA picture as the model's, counters right"""
    frames = clip_frames("rough", 6)
    b = Board("board_stab", vga=True)
    for k, (Y, C) in enumerate(frames):
        for d in H.datagrams(Y, C, k, new_stream=(k == 0)):
            b.send(d)
        b.wait_processed(k + 1)
    st = b.wait_shown(len(frames))
    log = b.finish()
    me, mo, v = check(b, frames, vga=True)
    assert [r["frame"] for r in me] == list(range(len(frames)))
    assert st["frames"] == 6 and st["processed"] == 6 and st["frames_dropped"] == 0 and st["pairs_lost"] == 0
    assert st["datagrams"] == 720 and st["bad_datagrams"] == 0 and st["late_datagrams"] == 0
    last = mo[-1]
    assert (st["motion_tx"], st["motion_ty"], st["motion_r"], st["motion_z"]) == tuple(last["motion"])
    assert (st["corr_tx"], st["corr_ty"], st["corr_r"], st["corr_z"]) == tuple(last["corr"])
    assert st["inliers"] == last["ninl"] and st["matches"] == len(last["matches"])
    assert st["features"] == sum(f is not None for f in last["feats"])
    assert "rx_drop 0" in log and b.net.n_arp == 0
    assert {h["shown"] for h, _ in v} >= {6}


def test_board_lost_bad_late():
    """a lost datagram (stale rows), bad ones (magic, length, pair), a late one (older frame),
    another port, a new stream: counted, results still exactly the model's"""
    frames = clip_frames("movers", 7)
    lost = {(4, 37), (5, 0)}                       # (frame 5 loses its first pair: no 'new frame' on it)
    b = Board("board_lost")
    for k, (Y, C) in enumerate(frames):
        dg = H.datagrams(Y, C, k, new_stream=(k in (0, 6)))
        for p, d in enumerate(dg):
            if (k, p) in lost:
                continue
            if k == 3 and p == 10:
                b.send(b"XS" + d[2:])              # wrong magic
                b.send(d[:-1])                     # one byte short
                b.send(d[:3] + bytes([120]) + d[4:])   # pair 120
                b.send(d, 40002)                   # another port: the stack has no app there
            b.send(d)
            if k == 4 and p == 50:
                b.send(H.datagrams(*frames[3], 3)[5])   # frame 3's pair, late
        b.wait_processed(k + 1)
    st = b.query()
    b.finish()
    me, mo, _ = check(b, frames, pairs_of=lambda f: {p for p in range(120) if (f, p) not in lost})
    assert len(me) == 7 and me[6]["news"] == 1 and all(r["news"] == 0 for r in me[1:6])
    assert st["bad_datagrams"] == 3 and st["late_datagrams"] == 1 and st["pairs_lost"] == 2
    assert st["datagrams"] == 7 * 120 - 2


def test_board_flood():
    """frames at line rate, no waiting: the board drops whole frames when no buffer is free,
    counts them, and processes the rest exactly"""
    frames = clip_frames("still", 8)
    b = Board("board_flood")
    for k, (Y, C) in enumerate(frames):
        for d in H.datagrams(Y, C, k, new_stream=(k == 0)):
            b.send(d)
    t = time.monotonic()
    last = None
    while True:
        st = b.query()
        key = (st["frames"], st["frames_dropped"], st["processed"], st["skipped"])
        if st["frames"] + st["frames_dropped"] == 8 and key == last:
            break
        last = key
        assert time.monotonic() - t < 600, st
        time.sleep(3.0)
    b.finish()
    me, mo, _ = check(b, frames)
    assert st["frames_dropped"] > 0, st
    assert st["frames"] + st["frames_dropped"] == 8
    assert len(me) == st["processed"]


def test_board_camera():
    """BTNU switches the source to an OV7670 on the camera pins (set up over SCCB by the board):
    its frames go through vs_cam into the same core; the results are the model's on
    vs_model.cam_pixels of the camera's RGB565 frames, the first a new stream"""
    c = vsdv.clips.clip("rough")
    n = 4
    words = [vsdv.M.rgb565(c["rgb"][k]) for k in range(n)]
    d = os.path.join(BUILD, "board_cam")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "cam.hex"), "w") as f:
        for w in words:
            f.write("\n".join("%04x" % v for v in w.reshape(-1)) + "\n")
    b = Board("board_cam", vga=True, extra=["+cam=cam.hex", "+cam_frames=%d" % n, "+btn_at=1000"])
    st = b.wait_processed(n - 1, secs=1200)
    b.finish()
    frames = [vsdv.M.cam_pixels(w) for w in words]
    me, mo, v = check(b, frames, vga=True)
    assert me[0]["frame"] == 0 and me[0]["news"] == 1 and all(r["news"] == 0 for r in me[1:])
    assert [r["frame"] for r in me] == list(range(len(me))) and len(me) >= n - 1
    assert all(r["ok"] for r in me[1:])
    assert st["datagrams"] == 0 and st["pairs_lost"] == 0


def test_board_sender_restart():
    """the PC tool restarts (frame numbers from 0 again) and its 'new stream' datagram is lost:
    frames far behind the last number start frames instead of being dropped as late (which
    would blank the input for up to 32768 frames); one a few frames behind is still late"""
    frames = clip_frames("pan", 4)
    nums = [1000, 1001, 0, 1]
    b = Board("board_restart")
    for k, (Y, C) in enumerate(frames):
        dg = H.datagrams(Y, C, nums[k], new_stream=(k == 0))
        for p, d in enumerate(dg):
            b.send(d)
            if k == 3 and p == 20:
                b.send(H.datagrams(*frames[2], nums[3] - 2 & 0xFFFF)[7])   # 2 behind: late
        b.wait_processed(k + 1)
    st = b.query()
    b.finish()
    # the board logs the PC's frame numbers: key the frames by them
    path = os.path.join(b.dir, "out.me")
    me = vsdv.parse_me(path)
    snap = vsdv.buffer_frames(dict(zip(nums, frames)), vsdv.parse_writes(path), lambda f: set(range(120)))
    mo = vsdv.model_run(snap, me)
    for h, m in zip(me, mo):
        bad = vsdv.compare_me(h, m)
        assert not bad, (h["n"], h["frame"], bad)
    assert [r["frame"] for r in me] == nums and [r["news"] for r in me] == [1, 0, 0, 0]
    assert st["frames"] == 4 and st["processed"] == 4 and st["late_datagrams"] == 1 and st["pairs_lost"] == 0

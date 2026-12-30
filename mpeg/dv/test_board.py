"""The whole board in simulation (mpeg/board/nexys_a7_mpeg_top.sv: netstack + mp_udp + mp_core)
with a PC on its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to
tb/mp_board_tb.sv).

    python3 -m pytest -q mpeg/dv/test_board.py            (make -C mpeg board)

The PC sends exactly as the host tool does (host/mp_send.py: datagrams(), Flow, 'Q', 'E'), at
line rate whenever the flow control allows. Checks:
  * every picture the board decodes equals the model's for the bytes that arrived (and so
    ffmpeg's: the model is bit-exact with it), in the model's display order, and the counters
    (status reply, port 28201) agree; the IP and UDP checksums of the replies are right
  * a datagram lost on the way, one with a wrong magic, a duplicated / reordered one and one to
    another port: counted, and the decoder carries on from the gap exactly as the model does
    with a gap mark where the bytes are missing
  * a new stream in the middle ends the last one (end-of-stream entry), and a stream that just
    stops is ended by the timeout: its last picture is still completed and shown
  * a pause (SW9) much longer than the end-of-stream timeout, with the PC waiting for room:
    not an end of stream, the video goes on where it stopped
  * a PC that ignores the flow control overflows the FIFO: datagrams are dropped whole and
    counted, nothing hangs, decoding carries on
"""
import os
import subprocess
import sys
import threading
import time

import numpy as np

import mpdv
from mpdv import BUILD, HERE, M, NET, REPO, ROOT, VCOV, build, core_srcs

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
sys.path.insert(0, os.path.join(ROOT, "host"))
import wfnet             # noqa: E402
import mp_send as H      # noqa: E402

SRCS = NET + core_srcs() + [os.path.join(ROOT, "rtl", "mp_udp.sv"),
                            os.path.join(ROOT, "board", "nexys_a7_mpeg_top.sv"),
                            os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                            os.path.join(HERE, "tb", "mp_board_tb.sv"),
                            os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]


class Board:
    """the simulated board and the PC on its cable"""

    def __init__(self, name, sw=0x100, sw2=None):
        exe = build("mp_board_tb", SRCS, tag="board")
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        self.dir = d
        cable = os.path.join(d, "cable")
        self.log = open(os.path.join(d, "sim.log"), "w")
        args = ["stdbuf", "-oL", exe, "+net=unix:" + cable, "+out=out", "+sw=%x" % sw, "+verilator+rand+reset+2"]
        if sw2 is not None:                       # (switches, clock): the switches change then
            args += ["+sw2=%x" % sw2[0], "+sw2_at=%d" % sw2[1]]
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
        self.flow = H.Flow()

    def __del__(self):
        if self.p.poll() is None:
            self.p.kill()

    def handle(self, d):
        src, dst, sport, dport, pl = d
        assert src == wfnet.BOARD_IP and dst == wfnet.PC_IP
        assert sport == H.CPORT and dport == 40001 and pl[:2] == b"MS", (sport, dport, pl[:8])
        self.stats.append(H.parse_stats(pl))

    def query(self):
        n = len(self.stats)
        t = time.monotonic()
        while len(self.stats) == n:
            # (asked again now and then: when the PC floods the board, the stack itself may have
            # had no room for the question)
            self.net.udp(b"Q", H.CPORT, sport=40001)
            t_ask = time.monotonic()
            while len(self.stats) == n and time.monotonic() - t_ask < 10:
                d = self.net.poll(1.0)
                if d:
                    self.handle(d)
            assert time.monotonic() - t < 120, "no statistics answer"
        self.flow.update(self.stats[-1])
        return self.stats[-1]

    def send(self, payload, port=H.PORT, flow=True):
        """one datagram; with flow, wait (asking for the counters) until the FIFO has room"""
        if flow and port == H.PORT and payload[:2] == b"MV":
            if self.flow.st is None:
                self.query()
            t = time.monotonic()
            while self.flow.room() < len(payload) - 8:
                self.query()
                assert time.monotonic() - t < 600, "the FIFO never drains"
            self.flow.sent_one(payload)
        self.net.udp(payload, port, sport=40000)

    def wait_idle(self, secs=900):
        """until the FIFO is empty, every picture decoded has been on the screen and the counters
        stop changing (the screen takes a new picture every vsync: SW8, 16.7 ms = 833k clocks)"""
        t = time.monotonic()
        last = None
        while True:
            st = self.query()
            key = (st["decoder_bytes"], st["pictures"], st["shown"], st["fifo_used"])
            if key == last and st["fifo_used"] == 0 and st["shown"] == st["pictures"]:
                return st
            last = key
            time.sleep(1.0)
            assert time.monotonic() - t < secs, st

    def finish(self):
        self.net.close()
        self.p.wait(timeout=120)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read(), mpdv.CoreRun(self.dir)


def stream(name="board", frames=8, size="176x120", opts=("-bf", "2", "-g", "6", "-q:v", "4")):
    return open(mpdv.encode(name, "testsrc2", list(opts), frames=frames, size=size), "rb").read()


def check(r, items, st, eos=True):
    dec = M.decode(items, eos=eos)
    bad = mpdv.compare_core_model(r, dec)
    assert not bad, bad
    assert st["pictures"] == len(dec.done) and st["errors"] == dec.errors
    assert st["concealed"] == dec.concealed and st["skipped"] == dec.skipped
    return dec


def test_board_play():
    """a stream at line rate under flow control, ended with 'E': every picture as the model's
    (and ffmpeg's), all shown in display order, counters"""
    data = stream()
    dg = H.datagrams(data, chunk=512)
    b = Board("board_play")
    for d in dg:
        b.send(d)
    b.send(b"E", H.CPORT)
    st = b.wait_idle()
    log, r = b.finish()
    dec = check(r, [M.GAP, data], st)
    assert st["datagrams"] == len(dg) and st["accepted_bytes"] == st["seen_bytes"] == len(data)
    assert st["datagrams_lost"] == st["datagrams_dropped"] == st["datagrams_late"] == st["bad_datagrams"] == 0
    assert st["stream_ends"] == 1 and st["size"] == (176, 120)
    assert st["decoder_bytes"] == len(data) + len(M.SEQ_END)
    assert r.show == r.push == dec.shown and st["shown"] == len(dec.done)
    # and ffmpeg's own decode of the file
    ff = mpdv.frames_of(mpdv.ffmpeg_decode(mpdv.encode("board", "", [])), 176, 120)
    for k, n in enumerate(dec.shown):
        got = tuple(p[:h, :w] for p, (w, h) in zip(r.pics[n], ((176, 120), (88, 60), (88, 60))))
        assert all(np.array_equal(a, c) for a, c in zip(got, ff[k])), k
    assert "rx_drop 0" in log and b.net.n_arp == 0


def test_board_lost_late_bad():
    """lost, wrong magic, another port, duplicated, reordered: counted; decoding goes on from a
    gap mark exactly as the model does"""
    data = stream("board_l", frames=10)
    dg = H.datagrams(data, chunk=400)
    lose = 6
    b = Board("board_lost")
    for k, d in enumerate(dg):
        if k == lose:
            continue
        if k == 3:
            b.send(b"XX" + d[2:])                 # not ours: dropped whole, counted as bad
            b.send(d, 40002)                      # another port: the stack has no app there
        b.send(d)
        if k == 9:
            b.send(d)                             # duplicated on the way: late
            b.send(dg[8])                         # an old one, reordered: late
    b.send(b"E", H.CPORT)
    st = b.wait_idle()
    _, r = b.finish()
    items = [M.GAP]
    for k, d in enumerate(dg):
        if k == lose:
            continue
        if k == lose + 1:
            items.append(M.GAP)                   # the jump in the sequence number
        items.append(d[8:])
    dec = check(r, items, st)
    assert st["datagrams"] == len(dg) - 1 and st["datagrams_lost"] == 1 and st["bad_datagrams"] == 1
    assert st["datagrams_late"] == 2 and st["datagrams_dropped"] == 0
    assert dec.errors >= 1 and dec.concealed > 0


def test_board_new_stream_and_timeout():
    """a second stream (flag 'new') cut into the first ends it with an end-of-stream entry; the
    second just stops and the timeout ends it: both last pictures are completed and shown"""
    a = stream("board_a", frames=6)
    c = stream("board_c", frames=5, opts=("-bf", "0", "-g", "3", "-q:v", "6"))
    da = H.datagrams(a, chunk=512)
    dc = H.datagrams(c, chunk=512, first_seq=1000)
    cut = len(da) - 2                             # the first stream loses its last 2 datagrams
    b = Board("board_newstream")
    for d in da[:cut] + dc:
        b.send(d)
    st = b.wait_idle()                            # (the timeout: 2M clocks in the testbench)
    _, r = b.finish()
    items = [M.GAP] + [d[8:] for d in da[:cut]] + list(M.EOS) + [d[8:] for d in dc]
    dec = check(r, items, st)
    assert st["stream_ends"] == 2 and st["datagrams_lost"] == 0
    assert r.show == r.push == dec.shown


def test_board_long_pause():
    """SW9 (pause) for 4x the end-of-stream timeout while the PC waits for FIFO room: the FIFO
    holds data the whole time, so that is not the end of the stream; after the pause the video
    goes on as if nothing happened (one stream end, from the 'E')"""
    data = stream("board_o", frames=12, size="320x240", opts=("-bf", "2", "-g", "6", "-q:v", "2"))
    assert len(data) > 3 * H.FIFO                 # (more than the FIFO: the PC has to wait)
    dg = H.datagrams(data, chunk=1024)
    b = Board("board_pause", sw=0x300, sw2=(0x100, 10_000_000))
    for d in dg:
        b.send(d)
    b.send(b"E", H.CPORT)
    st = b.wait_idle()
    _, r = b.finish()
    dec = check(r, [M.GAP, data], st)
    assert st["stream_ends"] == 1 and st["skipped"] == 0 and st["errors"] == 0
    assert r.show == r.push == dec.shown and len(dec.done) == 12
    assert r.cnt["clocks"] > 10_000_000           # (the pause really happened)


def test_board_overflow():
    """a PC that ignores the flow control: whole datagrams dropped and counted, gap marks where
    they were, nothing hangs, and the decoder is still decoding at the end"""
    data = stream("board_o", frames=12, size="320x240", opts=("-bf", "2", "-g", "6", "-q:v", "2"))
    dg = H.datagrams(data, chunk=1024)
    b = Board("board_overflow")
    for d in dg:
        b.send(d, flow=False)
    b.send(b"E", H.CPORT)
    st = b.wait_idle()
    log, r = b.finish()
    assert st["datagrams_dropped"] > 0
    assert st["datagrams"] + st["datagrams_dropped"] == len(dg)
    assert st["seen_bytes"] == len(data) and st["accepted_bytes"] < len(data)
    assert st["pictures"] > 0 and st["fifo_used"] == 0 and not r.timeout
    assert r.cnt["pics"] == st["pictures"]

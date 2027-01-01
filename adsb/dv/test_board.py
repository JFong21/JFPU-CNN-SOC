"""The whole board in simulation (adsb/board/nexys_a7_ab_top.sv: netstack + ab_udp + ab_core) with a
PC on its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to tb/ab_board_tb.sv).

    python3 -m pytest -q adsb/dv/test_board.py            (make -C adsb board)

The PC sends what the host tool sends (host/ab_host.py), at the Ethernet's own pace (the RMII pins:
a byte every 4 clocks). Checks:
  * a configuration ('C'), then traffic at about real-time pace with a gap in the datagram numbers and bad datagrams:
    every report == the model fed exactly the samples taken (the gap filled with silence), the
    counters ('Q'), both halves of the table ('T' 0 and 1) == ab_model.table_dump
  * datagrams sent back to back with no pacing: the board takes them at its pace; whatever the
    stack drops shows as lost datagrams and silence, and the reports still == the model fed the
    datagrams taken
"""
import os
import subprocess
import sys
import time

import numpy as np

import abdv as V
from abdv import BUILD, HERE, NET, REPO, ROOT, M, G, build, core_srcs

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
sys.path.insert(0, os.path.join(ROOT, "host"))
import wfnet             # noqa: E402
import ab_host as H      # noqa: E402

SRCS = NET + core_srcs() + [os.path.join(ROOT, "rtl", "ab_udp.sv"),
                            os.path.join(ROOT, "board", "nexys_a7_ab_top.sv"),
                            os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                            os.path.join(HERE, "tb", "ab_board_tb.sv"),
                            os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]
SPORT, CSPORT = 40000, 40001


class Board:
    """the simulated board and the PC on its cable"""

    def __init__(self, name, sw=0x0000, extra=()):
        exe = build("ab_board_tb", SRCS, tag="board")
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        self.dir = d
        cable = os.path.join(d, "cable")
        self.log = open(os.path.join(d, "sim.log"), "w")
        args = ["stdbuf", "-oL", exe, "+net=unix:" + cable, "+out=out", "+sw=%x" % sw, "+verilator+rand+reset+2"]
        self.p = subprocess.Popen(args + list(extra), stdout=self.log, stderr=subprocess.STDOUT, cwd=d)
        self.net = wfnet.WfNet(cable)
        self.net.arp_request()
        t = time.monotonic()
        while self.net.n_arp_reply == 0:
            assert self.net.poll(1.0) is None and time.monotonic() - t < 60, "no ARP answer"
        self.ctl = []
        self.reports = []
        self.rseq = []

    def __del__(self):
        if self.p.poll() is None:
            self.p.kill()

    def handle(self, d):
        src, dst, sport, dport, pl = d
        assert src == wfnet.BOARD_IP and dst == wfnet.PC_IP
        if sport == H.CPORT:
            assert dport == CSPORT
            self.ctl.append(pl)
        else:
            assert sport == H.PORT and dport == SPORT and pl[:3] == b"ABR", (sport, dport, pl[:8])
            self.rseq.append(int.from_bytes(pl[4:6], "big"))
            self.reports += M.parse_reports(pl)

    def pump(self, until, secs=600):
        t = time.monotonic()
        while not until():
            d = self.net.poll(1.0)
            if d:
                self.handle(d)
            assert time.monotonic() - t < secs, "timed out"

    def take(self):
        """whatever the board has sent meanwhile (the PC must keep reading while it sends: the
        simulation drops frames the PC's socket has no room for)"""
        while True:
            d = self.net.poll(0.0005)
            if not d:
                return
            self.handle(d)

    def drain(self, secs):
        t = time.monotonic()
        while time.monotonic() - t < secs:
            d = self.net.poll(0.2)
            if d:
                self.handle(d)

    def control(self, payload):
        n = len(self.ctl)
        self.net.udp(payload, H.CPORT, sport=CSPORT)
        self.pump(lambda: len(self.ctl) > n, 120)
        return self.ctl[-1]

    def query(self):
        return M.parse_stats(self.control(b"Q"))

    def send(self, payload, port=H.PORT):
        self.net.udp(payload, port, sport=SPORT)

    def finish(self):
        self.net.close()
        self.p.wait(timeout=300)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()

    def taken(self):
        return [int(l.split()[1]) for l in open(os.path.join(self.dir, "out.dgrams"))]


def model_of(dgrams, taken, cfg=None):
    """dgrams: {seq: 1024 I/Q bytes}; taken: the numbers ab_udp took, in order -> Receiver fed the
    samples they carry, a gap of 1..64 numbers filled with m = 0"""
    parts = []
    exp = None
    for s in taken:
        if exp is not None and s != exp:
            d = (s - exp) & 0xFFFFFFFF
            if d <= 64:
                parts.append(np.zeros(d * H.DG, np.int64))
        parts.append(M.magnitude(dgrams[s]))
        exp = (s + 1) & 0xFFFFFFFF
    rx = M.Receiver(cfg)
    rx.run(np.concatenate(parts))
    return rx


def check_reports(got, rx):
    want = [dict(tick=r["tick"], bits=list(r["bits"]), corrected=r["corrected"], h=r["h"]) for r in rx.msgs]
    got = [dict(g, bits=list(g["bits"])) for g in got]
    assert len(got) == len(want), (len(got), len(want))
    for i, (g, w) in enumerate(zip(got, want)):
        assert g == w, (i, g, w)


def traffic(seconds=0.12, seed=31):
    """a few strong aircraft (positions, identity, velocity) and fruit"""
    air = G.single(22.0, n=int(seconds / 400e-6) - 24, seed=seed, planes=8)
    G.add_fruit(air, np.random.default_rng(seed), seconds, 2000, (5, 30))
    iq = air.iq()
    return np.concatenate([iq, np.full(2 * 4 * H.DG, 128, np.uint8)])       # quiet at the end


def test_board_stream():
    """configuration, traffic with a gap and bad datagrams; reports, counters and table == model"""
    c = dict(M.CFG_DEF)
    kx, ky = M.map_scale(47.5, 150)
    c.update(lat0=M.deg2ang(47.5) & 0xFFFFFFFF, lon0=M.deg2ang(-122.0) & 0xFFFFFFFF, kx=kx, ky=ky, range_nm=150)
    iq = traffic()
    dgs = H.sample_datagrams(iq, 1000)
    dmap = {1000 + k: np.frombuffer(dg[8:], np.uint8) for k, dg in enumerate(dgs)}
    b = Board("board_stream", extra=["+ifg=6000"])     # about real time: 512 samples / 10,400 clocks
    st = M.parse_stats(b.control(H.cfg_datagram(c)))
    assert st["dgrams"] == 0
    skip = {300, 301, 302}                                     # never sent: a gap of three
    for k, dg in enumerate(dgs):
        if k in skip:
            continue
        if k == 100:
            b.send(b"XY" + dg[2:])                             # wrong magic
            b.send(dg[:-2])                                    # short
            b.send(dg, 29102)                                  # another port
        b.send(dg)
        b.take()
    b.pump(lambda: len(b.reports) > 0)
    b.drain(3.0)
    s = b.query()
    t0 = b.control(b"T\x00")
    t1 = b.control(b"T\x01")
    log = b.finish()
    taken = b.taken()
    assert taken == [1000 + k for k in range(len(dgs)) if k not in skip]
    rx = model_of(dmap, taken, c)
    check_reports(b.reports, rx)
    assert b.rseq == list(range(len(b.rseq)))
    e, t = rx.eng.n, rx.trk.n
    assert s["dgrams"] == len(taken) and s["bad"] == 2 and s["lost"] == 3 and s["resync"] == 0
    assert s["samples"] == rx.total and s["cand"] == e["cand"] and s["tries"] == e["tries"]
    assert (s["acc0"], s["acc1"], s["acc2"]) == (e["acc0"], e["acc1"], e["acc2"])
    assert (s["pos"], s["created"], s["full"]) == (t["pos"], t["created"], t["full"])
    assert s["reports"] == len(b.rseq) and s["repdrop"] == 0 and s["rate"] == rx.rate       # (datagrams)
    now = rx.total >> M.TSH
    for k, pl in ((0, t0), (1, t1)):
        kk, ents = M.parse_table(pl)
        assert kk == k
        assert ents == M.table_dump(rx.trk, now, k), k
    assert t["pos"] > 0 and "rx_drop 0" in log


def test_board_burst():
    """datagrams at the wire's full pace (the board keeps up: 6 clocks a sample against the wire's
    8.5), but with two gaps in the numbers of 40 datagrams: the 20,480 silent samples each take
    the board ~123,000 clocks, the stack holds what it can and drops the rest. The drops show as
    lost datagrams (filled with silence) or restarts, and the reports still == the model fed
    exactly the datagrams taken"""
    iq = traffic(0.08, seed=32)
    dgs = H.sample_datagrams(iq, 7)
    dmap = {7 + k: np.frombuffer(dg[8:], np.uint8) for k, dg in enumerate(dgs)}
    gaps = set(range(100, 140)) | set(range(250, 290))
    b = Board("board_burst")
    for k, dg in enumerate(dgs):
        if k in gaps:
            continue
        b.send(dg)
        b.take()
    b.pump(lambda: len(b.reports) > 0)
    b.drain(3.0)
    s = b.query()
    log = b.finish()
    taken = b.taken()
    rx = model_of(dmap, taken)
    check_reports(b.reports, rx)
    assert s["dgrams"] == len(taken) and s["samples"] == rx.total and s["wait"] > 0
    assert len(taken) < len(dgs) - len(gaps) and "rx_drop 0" not in log
    assert s["lost"] >= 80 and s["repdrop"] == 0


def test_board_garbage():
    """review (PR #120): junk on both ports between the sample datagrams: random bytes of random
    lengths, the right length with the wrong magic, empty datagrams, control datagrams that are too
    short ('C' under 20 bytes must not change the configuration), unknown commands, 'T' with any k
    and 'C' longer than needed; the board keeps taking samples, the reports still == the model fed
    exactly the datagrams taken, and the counters count the junk as bad"""
    rng = np.random.default_rng(77)
    c = dict(M.CFG_DEF)
    kx, ky = M.map_scale(47.5, 150)
    c.update(lat0=M.deg2ang(47.5) & 0xFFFFFFFF, lon0=M.deg2ang(-122.0) & 0xFFFFFFFF, kx=kx, ky=ky, range_nm=150)
    iq = traffic(0.08, seed=33)
    dgs = H.sample_datagrams(iq, 5000)
    dmap = {5000 + k: np.frombuffer(dg[8:], np.uint8) for k, dg in enumerate(dgs)}
    b = Board("board_garbage", extra=["+ifg=6000"])
    # 'C' longer than 20 bytes: the first 19 after 'C' count
    st = M.parse_stats(b.control(H.cfg_datagram(c) + bytes(rng.integers(0, 256, 40, dtype=np.uint8))))
    assert st["dgrams"] == 0
    bad = empty = 0
    for k, dg in enumerate(dgs):
        if k % 7 == 3:
            n = int(rng.integers(1, 1400))
            if n == M.DGRAM_LEN:
                n += 1
            b.send(bytes(rng.integers(0, 256, n, dtype=np.uint8)))            # random junk, wrong length
            bad += 1
        if k % 11 == 5:
            b.send(b"AC" + dg[2:])                                            # right length, wrong magic
            bad += 1
        if k % 13 == 6:
            b.send(b"")                                                       # empty, to the sample port
            empty += 1
        if k % 5 == 2:
            junk = [b"C" + bytes(rng.integers(0, 256, int(rng.integers(0, 19)), dtype=np.uint8)),   # short 'C'
                    b"T", b"Z" * int(rng.integers(1, 30)), b"", b"q", bytes([ord("T"), int(rng.integers(2, 256))])]
            b.net.udp(junk[k % len(junk)], H.CPORT, sport=CSPORT)
        b.send(dg)
        b.take()
    b.pump(lambda: len(b.reports) > 0)
    b.drain(3.0)
    s = b.query()
    t0 = b.control(b"T\x00")
    log = b.finish()
    taken = b.taken()
    assert taken == [5000 + k for k in range(len(dgs))]
    rx = model_of(dmap, taken, c)
    check_reports(b.reports, rx)
    assert s["dgrams"] == len(taken) and bad <= s["bad"] <= bad + empty and s["lost"] == 0 and s["resync"] == 0
    assert s["samples"] == rx.total and s["repdrop"] == 0
    kk, ents = M.parse_table(t0)
    assert kk == 0 and ents == M.table_dump(rx.trk, rx.total >> M.TSH, 0)
    # the table answered with the map set by the long 'C' (the short ones changed nothing)
    assert any(e[0] & 0x80 and (e[4] >> 6) & 1 for e in ents)

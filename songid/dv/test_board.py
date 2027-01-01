"""The whole board in simulation (songid/board/nexys_a7_si_top.sv: netstack + si_udp + si_core) with a
PC on its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to tb/si_board_tb.sv).

    python3 -m pytest -q songid/dv/test_board.py            (make -C songid board)

The PC sends exactly what the host tool sends (host/si_host.py), at the Ethernet's own pace. Checks:
  * a library loaded with 'W' datagrams (bucket ends, entries, titles, configuration), the counters
  * clips sent with 'A'/'E' (in the library, with noise, not in the library): every 'R' == the model's
  * 'S' throws a clip away; bad datagrams (unknown command, short, writes out of range) are answered
    'K' 1 and counted, and change nothing (the next clip's result is still the model's)
  * with SW15 up (the microphone is the source) 'A', 'E' and 'S' are answered 'K' 2
"""
import os
import sys
import time
import subprocess

import numpy as np

import sidv as V
from sidv import BUILD, HERE, NET, REPO, ROOT, BF, M, build, core_srcs

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
import wfnet             # noqa: E402

SRCS = NET + BF + core_srcs() + [os.path.join(ROOT, "rtl", "si_udp.sv"),
                                 os.path.join(ROOT, "board", "nexys_a7_si_top.sv"),
                                 os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                                 os.path.join(HERE, "tb", "si_board_tb.sv"),
                                 os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]
SPORT = 40000
KEYS = [k for k in V.RES_KEYS if k in ("match", "mic", "s1", "c1", "s2", "c2", "off", "secs", "frames", "peaks",
                                        "pairs", "hits", "votes")]


class Board:
    """the simulated board and the PC on its cable"""

    def __init__(self, name, sw=0x0000):
        exe = build("si_board_tb", SRCS, tag="board", defines=("BF_NMIC_OVERRIDE=2",))
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        for m in V.MEMS:
            dst = os.path.join(d, os.path.basename(m))
            if not os.path.exists(dst):
                os.symlink(m, dst)
        self.dir = d
        cable = os.path.join(d, "cable")
        self.log = open(os.path.join(d, "sim.log"), "w")
        args = ["stdbuf", "-oL", exe, "+net=unix:" + cable, "+sw=%x" % sw, "+verilator+rand+reset+2"]
        self.p = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT, cwd=d)
        self.net = wfnet.WfNet(cable)
        self.net.arp_request()
        t = time.monotonic()
        while self.net.n_arp_reply == 0:
            assert self.net.poll(1.0) is None and time.monotonic() - t < 60, "no ARP answer"
        self.seq = 0

    def __del__(self):
        if self.p.poll() is None:
            self.p.kill()

    def request(self, pl, secs=600):
        """send one datagram, wait for the answer that repeats its sequence number"""
        seq = int.from_bytes(pl[1:3], "big") if len(pl) >= 3 else None
        self.net.udp(pl, M.PORT, sport=SPORT)
        t = time.monotonic()
        while True:
            d = self.net.poll(1.0)
            if d:
                src, dst, sport, dport, rp = d
                assert src == wfnet.BOARD_IP and sport == M.PORT and dport == SPORT, d[:4]
                r = M.parse_reply(rp)
                if seq is None or r["seq"] == seq:
                    return r
            assert time.monotonic() - t < secs, "no answer"

    def next(self):
        self.seq = (self.seq + 1) & 0xFFFF
        return self.seq

    def load(self, lib, cfg):
        for reg, a, words in M.lib_writes(lib) + [(3, 0, M.cfg_words(cfg))]:
            r = self.request(M.dg_write(self.next(), reg, a, words))
            assert r["kind"] == "K" and r["status"] == 0, r

    def clip(self, x):
        for c in M.audio_chunks(x):
            r = self.request(M.dg_audio(self.next(), c))
            assert r == dict(kind="K", seq=self.seq, status=0), r
        return self.request(M.dg_end(self.next()))

    def finish(self):
        self.net.close()
        self.p.wait(timeout=300)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()


def lib4():
    return V.make_lib([1, 2, 3, 4], seconds=40.0)


def test_board_recognize():
    lib = lib4()
    cfg = dict(M.CFG_DEF, nsongs=4, win=160)
    m = V.CoreModel(lib)
    m.apply(("G", cfg))
    b = Board("board_recognize")
    b.load(lib, cfg)
    st = b.request(M.dg_query(b.next()))
    nw = ((1 << M.P["HB"]) + len(lib.words) + 16 * 4 + 7)
    assert st["kind"] == "T" and st["lib_words"] == nw and st["bad"] == 0, st
    n = 4 * int(M.FS)
    clips = [V.clip_of(V.song(2, 40.0), 25 * int(M.FS), n, 0.5),
             V.clip_of(V.song(4, 40.0), 20 * int(M.FS), n, 0.5, snr=5, seed=3),
             V.clip_of(V.song(77, 40.0), 10 * int(M.FS), n, 0.5)]
    want = []
    for i, x in enumerate(clips):
        r = b.clip(x)
        m.apply(("A", 0, x))
        m.apply(("X", 1, b.seq))
        e = m.res
        want.append(e)
        assert r["kind"] == "R" and r["seq"] == b.seq, r
        assert all(int(r[k]) == int(e.get(k, 0)) for k in KEYS), (i, {k: (r[k], int(e.get(k, 0))) for k in KEYS})
        assert r["cycles"] > 0
    assert want[0]["match"] and want[0]["s1"] == 1 and want[1]["match"] and want[1]["s1"] == 3
    assert not want[2]["match"]

    # 'S' throws a half clip away; bad datagrams are answered 'K' 1 and change nothing
    r = b.request(M.dg_audio(b.next(), clips[2][:700]))
    assert r["status"] == 0
    assert b.request(M.dg_start(b.next()))["status"] == 0
    m.apply(("X", 0, b.seq))
    bad = [b"Z" + bytes([0, b.next()]),                                   # unknown command
           b"Q" + bytes([0, b.next()]) + b"x",                            # wrong length
           M.dg_write(b.next(), 1, 65536 - 10, [0] * 20),                 # past the entries
           M.dg_write(b.next(), 3, 7, [1]),                               # past the configuration
           M.dg_write(b.next(), 0, 0, [0])[:-1],                          # a word cut short
           b"A" + bytes([0, b.next()]) + b"\x01"]                         # half a sample
    for pl in bad:
        r = b.request(pl)
        assert r["kind"] == "K" and r["status"] == 1, (pl[:8], r)
    r = b.clip(clips[0])
    m.apply(("A", 0, clips[0]))
    m.apply(("X", 1, b.seq))
    assert all(int(r[k]) == int(m.res.get(k, 0)) for k in KEYS), {k: (r[k], int(m.res.get(k, 0))) for k in KEYS}
    st = b.request(M.dg_query(b.next()))
    assert st["bad"] == len(bad) and st["clips"] == 5 and st["matches"] == 3 and st["dropped"] == 0, st
    assert st["eth_samples"] == 4 * n + 700, st
    log = b.finish()
    assert "STACK" in log and "DROP" not in log, log[-2000:]


def test_board_mic_mode():
    b = Board("board_mic", sw=0x8000)
    for pl in (M.dg_audio(b.next(), [1, 2, 3]), M.dg_end(b.next()), M.dg_start(b.next())):
        r = b.request(pl)
        assert r["kind"] == "K" and r["status"] == 2, r
    st = b.request(M.dg_query(b.next()))
    assert st["switches"] & 0x8000 and st["eth_samples"] == 0, st
    b.finish()

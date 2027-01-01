"""The whole board in simulation (fm/board/nexys_a7_fm_top.sv: netstack + fm_udp + fm_core + resampler +
jack + keyboard + screen) with a PC on its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix
socket to tb/fm_board_tb.sv) and a keyboard on its PS/2 pins.

    python3 -m pytest -q fm/dv/test_board.py            (make -C fm board)

test_board_radio, in order:
  * 'C' (tune, settings), then keys typed on the PS/2 pins (Left Right M M M D D D + + R): 'Q' shows the
    settings the keys leave
  * the demo band streamed at about real-time pace: every stereo frame and RDS group that comes back
    == fm_model.receive fed exactly the samples taken; the jack's resampler == fm_model.Asrc replayed on
    the same clock-by-clock writes and ticks; the counters ('Q') == the model's
  * once the stream stops and the jack has run dry: one VGA frame from the pins == fm_screen.render of
    the state the board shows, the spectra == fm_screen.spectra replayed on the same frames, PS/RT ==
    the model's decoder
  * Up (seek): the new tuning == fm_screen.seek on the board's band spectrum
test_board_garbage: junk datagrams on both ports and a gap in the numbers; the audio still == the model
    fed the samples taken with the gap filled (mid-scale samples), the counters count the junk
"""
import os
import subprocess
import sys
import time

import numpy as np

import fmdv as V
from fmdv import BUILD, HERE, REPO, M, P, S, T, build

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
import wfnet             # noqa: E402

SRCS = V.board_srcs() + [os.path.join(HERE, "tb", "fm_board_tb.sv"), os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]
SPORT, CSPORT = 40000, 40001
KEYPORT, SHOTPORT = 29298, 29299


class Board:
    """the simulated board, the PC on its cable and a keyboard"""

    def __init__(self, name, extra=()):
        exe = build("fm_board_tb", SRCS, tag="board")
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        for f in os.listdir(d):
            if f.startswith("out."):
                os.remove(os.path.join(d, f))
        self.dir = d
        cable = os.path.join(d, "cable")
        self.log = open(os.path.join(d, "sim.log"), "w")
        args = ["stdbuf", "-oL", exe, "+net=unix:" + cable, "+out=out", "+verilator+rand+reset+2"] + os.environ.get("FM_TB_ARGS", "").split()
        self.p = subprocess.Popen(args + list(extra), stdout=self.log, stderr=subprocess.STDOUT, cwd=d)
        self.net = wfnet.WfNet(cable)
        self.net.arp_request()
        t = time.monotonic()
        while self.net.n_arp_reply == 0:
            assert self.net.poll(1.0) is None and time.monotonic() - t < 60, "no ARP answer"
        self.ctl, self.audio, self.aseq, self.groups = [], [], [], []

    def __del__(self):
        if self.p.poll() is None:
            self.p.kill()

    def handle(self, d):
        src, dst, sport, dport, pl = d
        assert src == wfnet.BOARD_IP and dst == wfnet.PC_IP
        if sport == P.CPORT:
            assert dport == CSPORT
            self.ctl.append(pl)
        else:
            assert sport == P.PORT and dport == SPORT, (sport, dport, pl[:8])
            seq, g, L, R = P.parse_audio(pl)
            self.aseq.append(seq)
            self.groups += g
            self.audio.append((L, R))

    def pump(self, until, secs=900):
        t = time.monotonic()
        while not until():
            d = self.net.poll(1.0)
            if d:
                self.handle(d)
            assert time.monotonic() - t < secs, "timed out"

    def take(self):
        while True:
            d = self.net.poll(0.0005)
            if not d:
                return
            self.handle(d)

    def control(self, payload):
        n = len(self.ctl)
        self.net.udp(payload, P.CPORT, sport=CSPORT)
        self.pump(lambda: len(self.ctl) > n, 300)
        return self.ctl[-1]

    def query(self):
        return P.parse_stats(self.control(b"Q"))

    def send(self, payload, port=P.PORT):
        self.net.udp(payload, port, sport=SPORT)

    def keys(self, names):
        """type keys on the PS/2 pins (the tb says when it's done), then 'Q'"""
        path = os.path.join(self.dir, "sim.log")
        n0 = open(path).read().count("keys done")
        self.net.udp(b"".join(P.key_bytes(k) for k in names), KEYPORT, sport=SPORT)
        self.pump(lambda: open(path).read().count("keys done") > n0, 600)
        return self.query()

    def shot(self):
        self.net.udp(b"screen", SHOTPORT, sport=SPORT)
        done = os.path.join(self.dir, "out.shot_done")
        self.pump(lambda: os.path.exists(done), 1800)
        return V.read_frame(os.path.join(self.dir, "out.frame")), V.read_state(os.path.join(self.dir, "out.state"))

    def finish(self):
        self.net.close()
        self.p.wait(timeout=600)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()

    def taken(self):
        return [int(l.split()[1]) for l in open(os.path.join(self.dir, "out.dgrams"))]


def samples_of(dmap, taken):
    """the uc8 bytes fm_udp handed on: the datagrams taken, a gap of 1..64 numbers as mid-scale samples"""
    parts, exp = [], None
    for s in taken:
        if exp is not None and s != exp:
            d = (s - exp) & 0xFFFFFFFF
            if d <= 64:
                parts.append(np.full(2 * d * P.DG, 128, np.uint8))
        parts.append(dmap[s])
        exp = (s + 1) & 0xFFFFFFFF
    return np.concatenate(parts)


def check_audio(b, x):
    L = np.concatenate([a[0] for a in b.audio])
    R = np.concatenate([a[1] for a in b.audio])
    n = len(L)
    assert n > 0 and n <= len(x["L"])
    assert np.array_equal(L, x["L"][:n]) and np.array_equal(R, x["R"][:n])
    assert b.aseq == list(range(len(b.aseq)))
    want = x["rds"].groups
    assert b.groups == want[:len(b.groups)], (len(b.groups), len(want))
    return n


def rds_q(blocks):
    q = 0
    for _, _, st in blocks:
        e = (65536 if st != 2 else 0) - q
        q += e >> 5
    return q


def wait_dry(b, secs=600):
    """the stream has stopped: wait for the jack's resampler to run out and stop (the screen is still then)"""
    t = time.monotonic()
    while True:
        s = b.query()
        if not s["as_run"]:
            return s
        assert time.monotonic() - t < secs
        time.sleep(0.5)


def test_board_radio():
    secs = float(os.environ.get("FM_BOARD_SECS", "0.5"))
    _, (_, u, _) = T.demo_band(secs)
    dgs = P.sample_datagrams(u, 100)
    dmap = {100 + k: np.frombuffer(dg[8:], np.uint8) for k, dg in enumerate(dgs)}
    cfg = dict(M.CFG_DEF, tune_khz=100, vol=8)
    # real time is 512 samples / 12,500 clocks; a frame on the pins takes 4392 + ifg: 8104 = the PC's
    # clock 320 ppm fast
    b = Board("board_radio", extra=["+ifg=8104"])
    st = P.parse_stats(b.control(P.cfg_datagram(cfg)))
    assert st["dgrams"] == 0 and st["tune_khz"] == 100 and st["vol"] == 8
    st = b.keys(["left", "right", "m", "m", "m", "d", "d", "d", "+", "+", "r"])
    assert (st["tune_khz"], st["mode"], st["deemph"], st["vol"]) == (100, 0, 1, 10), st
    st = b.keys(["m"])
    assert st["mode"] == 1
    st = b.keys(["m", "m"])
    assert st["mode"] == 0
    for dg in dgs:
        b.send(dg)
        b.take()
    nfr = (len(u) // 2) // 64                                  # 32 kHz frames the model makes
    b.pump(lambda: sum(len(a[0]) for a in b.audio) >= (nfr // 256) * 256 - 256)
    s = wait_dry(b)
    frame, (state, ps, rt, lv) = b.shot()
    s_after = b.query()
    st2 = b.keys(["up"])
    log = b.finish()

    taken = b.taken()
    assert taken == [100 + k for k in range(len(dgs))]
    uu = samples_of(dmap, taken)
    x = M.receive(uu, dict(cfg, vol=10))
    check_audio(b, x)
    rd, dec = x["rds"], x["dec"]
    # counters
    assert s["dgrams"] == len(taken) and s["samples"] == len(uu) // 2 and s["bad"] == 0 and s["lost"] == 0
    assert s["groups"] == len(rd.groups)
    assert s["blk_ok"] == sum(1 for t in rd.blocks if t[2] != 2) and s["blk_bad"] == sum(1 for t in rd.blocks if t[2] == 2)
    assert s["q_m1"] == x["qm"][-1] and s["q_var"] == min(int(x["qv"][-1]), 2 ** 32 - 1)
    assert s["q_pw"] == min(int(x["qp"][-1]), 2 ** 32 - 1)
    assert s["p_snr"] == x["pll"]["snr"][-1] and s["p_li4"] == x["pll"]["li4"][-1]
    assert s["stereo"] == x["pll"]["stereo"][-1] and s["blend"] == x["pll"]["blend"][-1]
    assert s["n_sync"] == rd.n_sync and s["n_loss"] == rd.n_loss and s["rds_sync"] == rd.sync
    assert s["pi_v"] == (dec.pi is not None) and (dec.pi is None or s["pi"] == dec.pi) and s["pty"] == dec.pty
    assert s["adrop"] == 0 and s["gdrop"] == 0 and s["as_under"] == 1 and s["as_resync"] == 1
    # the jack's resampler, replayed on the same writes and ticks
    want, got, a = V.asrc_replay(os.path.join(b.dir, "out.asrc"))
    n = min(len(want), len(got))
    assert n > 1000 and want[:n] == got[:n]
    assert a.n_under == 1 and max(np.abs(got)) > 1000
    # the screen: state, spectra, picture
    assert ps == list(dec.ps) and rt == list(dec.rt) and state["tune"] == 100 and state["vol"] == 10
    assert state["rds_q"] == rds_q(rd.blocks) and state["n_grp"] == len(rd.groups)
    starts = [(w, i) for w, i in V.read_spec(os.path.join(b.dir, "out.spec"))
              if i + 512 <= (len(uu) // 2 if w == 0 else len(x["mpx"]))]
    sp = S.spectra(uu, x["mpx"], starts)
    assert len(starts) >= 10
    assert np.array_equal(lv[:512], sp.band) and np.array_equal(lv[512:], sp.mpx)
    img = S.render(state, lv[:512], lv[512:], ps, rt)
    S.to_png(frame, os.path.join(b.dir, "screen.png"))
    bad = np.argwhere(frame != img)
    assert len(bad) == 0, (len(bad), bad[:5].tolist())
    # seek up from +100 kHz on the board's own band spectrum
    assert st2["tune_khz"] == S.seek(lv[:512], 100, +1) and s_after["tune_khz"] == 100
    assert "rx_drop 0" in log and "sync during" not in log


def test_board_garbage():
    """junk between the sample datagrams: random bytes of random lengths, the right length with the wrong
    magic, empty datagrams, another port; on the control port short 'C's (under 13 bytes: ignored),
    unknown commands, empty; a gap of 3 numbers (filled with 1536 mid-scale samples) and a jump of 1000
    (a restart, no fill). The audio and groups still == the model fed exactly what was taken"""
    rng = np.random.default_rng(77)
    _, (_, u, _) = T.demo_band(0.15, seed=21)
    dgs = P.sample_datagrams(u, 7)
    seqs = [7 + k for k in range(len(dgs))]
    for k in range(200, len(seqs)):
        seqs[k] += 1000                                           # a jump: restart
    for k in range(100, len(seqs)):
        seqs[k] += 3                                              # a gap of three
    dgs = [P.sample_datagram(s, np.frombuffer(dg[8:], np.uint8)) for s, dg in zip(seqs, dgs)]
    dmap = {s: np.frombuffer(dg[8:], np.uint8) for s, dg in zip(seqs, dgs)}
    cfg = dict(M.CFG_DEF, tune_khz=-500, mode=2, deemph=2, maxb=1)
    b = Board("board_garbage", extra=["+ifg=8108"])
    st = P.parse_stats(b.control(P.cfg_datagram(cfg) + bytes(rng.integers(0, 256, 30, dtype=np.uint8))))
    assert (st["tune_khz"], st["mode"], st["deemph"], st["maxb"]) == (-500, 2, 2, 1)
    bad = empty = 0
    for k, dg in enumerate(dgs):
        if k % 7 == 3:
            n = int(rng.integers(1, 1400))
            n += n == P.DGRAM_LEN
            b.send(bytes(rng.integers(0, 256, n, dtype=np.uint8)))
            bad += 1
        if k % 11 == 5:
            b.send(b"FX" + dg[2:])
            bad += 1
        if k % 13 == 6:
            b.send(b"")                                           # no payload: the stack drops it
            empty += 1
        if k % 17 == 8:
            b.send(dg, 29202)                                     # nobody listens there
        if k % 5 == 2:
            junk = [b"C" + bytes(rng.integers(0, 256, int(rng.integers(0, 12)), dtype=np.uint8)), b"Z" * 9, b"", b"q"]
            b.net.udp(junk[(k // 5) % len(junk)], P.CPORT, sport=CSPORT)
            empty += (k // 5) % len(junk) == 2
        b.send(dg)
        b.take()
    nfr = (len(u) // 2) // 64
    b.pump(lambda: sum(len(a[0]) for a in b.audio) >= (nfr // 256) * 256 - 256)
    s = wait_dry(b)
    log = b.finish()
    taken = b.taken()
    assert taken == seqs
    uu = samples_of(dmap, taken)
    x = M.receive(uu, cfg)
    check_audio(b, x)
    assert s["dgrams"] == len(seqs) and s["lost"] == 3 and s["resync"] == 1 and s["bad"] == bad
    assert s["samples"] == len(uu) // 2 and (s["tune_khz"], s["mode"], s["deemph"], s["maxb"]) == (-500, 2, 2, 1)
    assert "rx_drop %d " % empty in log                 # only the empty datagrams (the stack takes no 0-byte UDP)

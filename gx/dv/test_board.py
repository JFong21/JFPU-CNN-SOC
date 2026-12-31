"""The whole board in simulation (gx/board/nexys_a7_gx_top.sv: netstack + gx_udp + gx_core) with a
PC on its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to tb/gx_board_tb.sv),
speaking what the host tool speaks (host/gx_host.py's Client). The testbench also takes keys for
the keyboard pins and grabs VGA frames off the pins (0x88B5 frames on the same cable).

    python3 -m pytest -q gx/dv/test_board.py            (make -C gx board)

Checks:
  * a galaxy loaded over UDP, n steps run ('S'), every star read back ('D') == the model's, the
    counters ('Q'); bad datagrams counted and harmless
  * run/pause while loading and stepping; requests while a request is served are dropped
  * the keyboard: held keys turn, zoom and pan the view (read back), presses run/pause, trails,
    time step and steps a frame; the VGA picture off the pins == gx_model's screen of the stars
"""
import os
import socket
import struct
import subprocess
import sys
import time

import numpy as np

import gxdv as V
from gxdv import BUILD, HERE, NET, PS2, REPO, ROOT, VCOV, M, S, build, core_srcs

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
sys.path.insert(0, os.path.join(ROOT, "host"))
import wfnet             # noqa: E402
import gx_host as H      # noqa: E402

P = int(os.environ.get("GX_P", "8"))
SRCS = NET + core_srcs() + [PS2, os.path.join(ROOT, "rtl", "gx_udp.sv"),
                            os.path.join(ROOT, "board", "nexys_a7_gx_top.sv"),
                            os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                            os.path.join(HERE, "tb", "gx_board_tb.sv"),
                            os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]
SPORT = 40000


class GxNet(wfnet.WfNet):
    """wfnet's cable, plus the testbench's own 0x88B5 frames"""

    def __init__(self, path):
        super().__init__(path)
        self.side = []

    def side_frame(self, payload):
        self.raw(wfnet.BOARD_MAC + wfnet.PC_MAC + b"\x88\xb5" + payload)

    def poll(self, timeout):
        t_end = time.monotonic() + timeout
        while True:
            left = t_end - time.monotonic()
            if left <= 0:
                return None
            self.s.settimeout(left)
            try:
                f = self.s.recv(4096)
            except socket.timeout:
                return None
            if f[12:14] == b"\x88\xb5":
                self.side.append(f[14:15])
                continue
            # hand everything else to wfnet's parser: put it back through a one-frame queue
            self._pending = f
            d = self._parse(f)
            if d is not None:
                return d

    def _parse(self, f):
        et = f[12:14]
        if et == b"\x08\x06":
            if f[20:22] == b"\x00\x02":
                self.n_arp_reply += 1
            elif f[20:22] == b"\x00\x01" and f[38:42] == socket.inet_aton(wfnet.PC_IP):
                self.n_arp += 1
                arp = (b"\x00\x01\x08\x00\x06\x04\x00\x02" + wfnet.PC_MAC + socket.inet_aton(wfnet.PC_IP) +
                       f[22:28] + f[28:32])
                self._put(f[6:12] + wfnet.PC_MAC + b"\x08\x06" + arp)
            return None
        if et != b"\x08\x00" or f[23] != 17:
            return None
        ihl = (f[14] & 15) * 4
        ip = f[14:14 + ihl]
        assert wfnet.csum(ip) == 0
        tot = struct.unpack("!H", ip[2:4])[0]
        u = f[14 + ihl:14 + tot]
        sport, dport, ulen, uc = struct.unpack("!HHHH", u[:8])
        if uc:
            pseudo = ip[12:20] + struct.pack("!BBH", 0, 17, ulen)
            assert wfnet.csum(pseudo + u) == 0
        return socket.inet_ntoa(ip[12:16]), socket.inet_ntoa(ip[16:20]), sport, dport, u[8:]


class SimLink:
    """the Client's link over the simulated cable"""

    def __init__(self, net):
        self.net = net

    def send(self, payload):
        self.net.udp(payload, M.PORT, sport=SPORT)

    def recv(self, timeout):
        d = self.net.poll(timeout)
        if d is None:
            return None
        src, dst, sport, dport, pl = d
        assert src == wfnet.BOARD_IP and sport == M.PORT and dport == SPORT, d[:4]
        return pl


class Board:
    def __init__(self, name, sw=0):
        exe = build("gx_board_tb", SRCS, defines={"P": P}, tag="board_p%d" % P)
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        self.dir = d
        cable = os.path.join(d, "cable")
        self.log = open(os.path.join(d, "sim.log"), "w")
        args = ["stdbuf", "-oL", exe, "+net=unix:" + cable, "+sw=%x" % sw, "+verilator+rand+reset+2"]
        if VCOV:
            os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
            args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
        self.p = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT, cwd=d)
        self.net = GxNet(cable)
        self.net.arp_request()
        t = time.monotonic()
        while self.net.n_arp_reply == 0:
            assert self.net.poll(1.0) is None and time.monotonic() - t < 120, "no ARP answer"
        self.c = H.Client(SimLink(self.net), timeout=60.0, tries=1)

    def __del__(self):
        if self.p.poll() is None:
            self.p.kill()

    def side(self, payload, answer, secs=1800):
        n = self.net.side.count(answer)
        self.net.side_frame(payload)
        t = time.monotonic()
        while self.net.side.count(answer) <= n:
            d = self.net.poll(1.0)
            if d is not None:
                self.c.got.append(d[4])
            assert time.monotonic() - t < secs, "testbench didn't answer"

    def keys(self, codes):
        self.side(b"K" + bytes(codes), b"k")

    def frame(self, name):
        path = os.path.join(self.dir, name)
        self.side(b"F" + path.encode() + b"\0", b"F")
        return read_ppm(path)

    def finish(self):
        self.net.close()
        self.p.wait(timeout=300)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()


def read_ppm(path):
    b = open(path, "rb").read()
    hdr = b"P6\n640 480\n255\n"
    assert b.startswith(hdr)
    a = np.frombuffer(b[len(hdr):], np.uint8).reshape(480, 640, 3).astype(np.int64) // 17
    return (a[:, :, 0] << 8) | (a[:, :, 1] << 4) | a[:, :, 2]


def model_for(recs, n, cfg):
    sim = M.Sim()
    sim.cfg = dict(M.CFG_DEF, **cfg)
    sim.load(0, recs)
    sim.set_n(n)
    return sim


def test_board_steps():
    """a disc galaxy over UDP; 'S' 6 steps; every star read back == the model; settings change, 3 more;
    bad datagrams; the counters"""
    n = 75
    cfg = dict(eps2=1 << 17, ks=10, ds=4)
    pos, vel, m, col = S.scene("disc", n, 5, cfg)
    recs = S.to_recs(pos, vel, m, col, cfg)
    b = Board("board_steps")
    c = b.c
    st = c.send_scene(recs, cfg, run=False)
    assert st["n"] == n and st["steps"] == 0 and st["run"] == 0 and st["loaded"] == n
    assert c.dump(0, n) == recs
    sim = model_for(recs, n, cfg)
    st = c.step(6)
    sim.step(6)
    assert st["steps"] == 6 and st["idle"] == 1
    assert st["step_clk"] == M.step_time(n, P)
    assert c.dump(0, n) == sim.recs(0, n)
    cfg2 = dict(eps2=1 << 16, ks=9, ds=5, k=1)
    c.config(**cfg2)
    sim.cfg = dict(M.CFG_DEF, **cfg2)
    c.step(3)
    sim.step(3)
    assert c.dump(0, n) == sim.recs(0, n)
    # bad datagrams: unknown, short, a load past the end, a load of the wrong length
    for pl in (b"Z", b"N\0", M.load_dgram(8190, recs[:3]), M.load_dgram(0, recs[:2])[:-1], M.dump_dgram(0, 53)):
        c.link.send(pl)
    st = c.query()
    assert st["bad"] == 5 and st["n"] == n and st["loaded"] == n
    assert c.dump(0, n) == sim.recs(0, n)
    log = b.finish()
    assert "DROP" not in log


def test_board_run_pause_keys_picture():
    """running freely and pausing; keys on the keyboard pins; the VGA picture off the pins"""
    n = 40
    cfg = dict(eps2=1 << 17, ks=10, ds=4, spf=2)
    pos, vel, m, col = S.scene("collision", n, 9, cfg)
    recs = S.to_recs(pos, vel, m, col, cfg)
    b = Board("board_keys")
    c = b.c
    c.send_scene(recs, cfg, view=dict(yaw=10, pitch=30, zoom=10, trails=0), run=True)
    time.sleep(0.5)
    st = c.pause()
    assert st["run"] == 0 and st["idle"] == 1 and st["steps"] > 0
    sim = model_for(recs, n, cfg)
    sim.step(st["steps"])
    assert c.dump(0, n) == sim.recs(0, n)
    # keys: Right held for a while, Q (zoom in) held, released; T pressed (trails 1)
    v0 = M.view_of(c.query())
    b.keys([0xE0, 0x74, 0x15])
    st1 = c.query()
    assert st1["flags"] >> 16 & 0x3FF == (1 << 1) | (1 << 8)
    while c.query()["frames"] < st1["frames"] + 2:      # held for two video frames at least
        time.sleep(0.05)
    b.keys([0xE0, 0xF0, 0x74, 0xF0, 0x15, 0x2C, 0xF0, 0x2C])
    st2 = c.query()
    v2 = M.view_of(st2)
    assert st2["flags"] >> 16 & 0x3FF == 0
    assert v2["yaw"] != v0["yaw"] and v2["zoom"] >= v0["zoom"] and v2["trails"] == 1
    # Space: run, Space: pause; ']' does nothing at k=0, '[' twice: k = 2; '.' -> spf 4
    b.keys([0x29, 0xF0, 0x29])
    assert c.query()["run"] == 1
    b.keys([0x29, 0xF0, 0x29, 0x5B, 0xF0, 0x5B, 0x54, 0xF0, 0x54, 0x54, 0xF0, 0x54, 0x49, 0xF0, 0x49])
    st = c.pause()
    assert st["run"] == 0 and st["k"] == 2 and st["spf"] == 4
    # the picture: paused, trails off; the frame off the pins == the model's screen of the stars
    st = c.view(**dict(v2, trails=0))
    got = c.dump(0, n)
    sim = M.Sim()
    sim.load(0, got)
    sim.set_n(n)
    fb = M.render(np.zeros(M.W * M.H, np.int64), sim.pos18(), sim.c[:n], M.view_of(st))
    b.frame("f0.ppm")                      # (the first may hold the view change)
    img = b.frame("f1.ppm")
    want = M.screen(fb)
    assert (want != 0).sum() > 0
    assert np.array_equal(img, want), (img != want).sum()
    b.finish()

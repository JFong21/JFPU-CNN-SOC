"""The whole board in simulation (qsim/board/nexys_a7_qs_top.sv: netstack + qs_udp + qs_core) with a
PC on its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to tb/qs_board_tb.sv),
speaking what the host tool speaks (host/qs_host.py's Client). The testbench also grabs VGA frames
off the pins (0x88B5 frames on the same cable).

    python3 -m pytest -q qsim/dv/test_board.py            (make -C qsim board)

Checks:
  * an OpenQASM circuit (Grover, 8 qubits) loaded over UDP in several datagrams, run, every
    amplitude read back == the model's; shots, the sums, the counters == the model's
  * teleportation (measurements, conditions) many times with different seeds == the model
  * bad datagrams counted and harmless; while a slow (paced) run is under way, requests are
    answered with the counters (busy) and not done; X stops it; the state is then the model's after
    the same number of instructions
  * the VGA picture off the pins == qs_model.screen of the model's state (heat map, bars, cbits)
"""
import os
import socket
import struct
import subprocess
import sys
import time

import numpy as np

import qsdv as V
from qsdv import BUILD, HERE, NET, REPO, ROOT, VCOV, M, Q

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
sys.path.insert(0, os.path.join(ROOT, "host"))
import wfnet             # noqa: E402
import qs_host as H      # noqa: E402

SRCS = NET + V.core_srcs() + [os.path.join(REPO, "gx", "rtl", "gx_seg.sv"), os.path.join(ROOT, "rtl", "qs_udp.sv"),
                              os.path.join(ROOT, "board", "nexys_a7_qs_top.sv"),
                              os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                              os.path.join(HERE, "tb", "qs_board_tb.sv"),
                              os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")]
SPORT = 40000


class QsNet(wfnet.WfNet):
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
        exe = V.build("qs_board_tb", SRCS, tag="board")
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
        self.net = QsNet(cable)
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


def model_run(c, nq, seed=None, n=None):
    sim = M.QSim()
    if seed is not None:
        sim.rng = M.seed_state(seed)
    sim.load(0, c.ins)
    sim.set_nq(nq)
    sim.run(0, len(c.ins) if n is None else n)
    return sim


def amps_of(sim, nq):
    return [(int(sim.re[k]), int(sim.im[k])) for k in range(1 << nq)]


def test_board_grover():
    """Grover (8 qubits) from OpenQASM: amplitudes, shots, sums, counters == the model; the picture"""
    nq = 8
    c = Q.parse(open(os.path.join(ROOT, "examples", "grover8.qasm")).read())
    c.ins = c.ins[:-nq]                     # (without the final measurements: shots instead)
    b = Board("board_grover")
    cl = b.c
    st0 = cl.query()
    assert st0["nq"] == 16 and st0["busy"] == 0 and st0["n_pass"] == 1      # the reset pass out of reset
    cl.seed(777)
    st = cl.circuit(c, nq)
    sim = model_run(c, nq, 777)
    assert st["n_ins"] == len(c.ins) and st["busy"] == 0 and st["E"] == sim.E and st["sat"] == 0
    assert st["pass_clk"] == M.pass_clocks(nq)
    e, amps = cl.amps(0, 1 << nq)
    assert e == sim.E and amps == amps_of(sim, nq)
    T, Ms = cl.marg()
    assert T == sim.T and Ms == sim.M
    shots = cl.shots(300)
    sim.shots(300)
    assert shots == sim.shotbuf[:300]
    assert sum(1 for x in shots if x == 0b11011110) > 280                    # the marked index
    # bad datagrams: unknown, short N, N 17, a run past the end, A 181, a load past the end (last:
    # netstack has two receive slots, so a long datagram then two more at wire speed can lose one)
    for pl in (b"W", b"N\0", M.n_dgram(17), M.run_dgram(500, 13), M.amp_dgram(0, 181),
               M.load_dgram(500, c.ins[:13])):
        cl.link.send(pl)
    st = cl.query()
    assert st["bad"] == 6 and st["n_ins"] == len(c.ins)
    # the picture
    b.frame("f0.ppm")
    img = b.frame("f1.ppm")
    want = M.screen(sim)
    assert np.array_equal(img, want), (img != want).sum()
    log = b.finish()
    assert "DROP" not in log


def test_board_teleport_busy_abort():
    """teleportation with 8 seeds == the model (cbits, amplitudes); a paced run: busy answers, X"""
    c = Q.parse(open(os.path.join(ROOT, "examples", "teleport.qasm")).read())
    b = Board("board_teleport")
    cl = b.c
    cl.load(c.ins)
    st0_sat = 0
    for seed in range(1, 9):
        cl.seed(seed)
        cl.set_n(3)
        st = cl.run(0, len(c.ins))
        sim = model_run(c, 3, seed)
        e, amps = cl.amps(0, 8)
        assert st["creg"] == sim.creg and amps == amps_of(sim, 3), seed
        st0_sat = st["sat"]
    # hostile records (qs_model.ins_from): op 9, qubit 20, cbit 17 load as nops; coefficients
    # past 25 bits, and -2^24, are clamped (they used to wrap: 2^24 = 2.0 became -2.0)
    recs = [struct.pack(">BBBBHHHH8i", 9, 0, 0, 0, 0, 0, 0, 0, *M.quant(Q.X)),
            struct.pack(">BBBBHHHH8i", 1, 20, 0, 0, 0, 0, 0, 0, *M.quant(Q.H)),
            struct.pack(">BBBBHHHH8i", 2, 1, 17, 0, 0, 0, 0, 0, *M.IDENT),
            struct.pack(">BBBBHHHH8i", 1, 1, 0, 0, 0, 0, 0, 0, *M.quant(Q.H)),
            struct.pack(">BBBBHHHH8i", 1, 0, 0, 0, 0, 0, 0, 0, 1 << 24, -(1 << 24), 0, 0,
                        0, 0, 2**31 - 1, -2**31),
            struct.pack(">BBBBHHHH8i", 1, 1, 0, 0, 0, 0, 0, 0, -(1 << 24), -(1 << 24), -(1 << 24), -(1 << 24),
                        -(1 << 24), -(1 << 24), -(1 << 24), -(1 << 24))]
    cl.ask(b"L\0" + struct.pack(">HBB", 200, len(recs), 0) + b"".join(recs))
    cl.set_n(3)
    st = cl.run(200, len(recs))
    sim = M.QSim()
    sim.load(200, [M.ins_from(r) for r in recs])
    sim.set_nq(3)
    sim.run(200, len(recs))
    e, amps = cl.amps(0, 8)
    assert (e, amps, st["creg"], st["sat"] - st0_sat) == (sim.E, amps_of(sim, 3), sim.creg, sim.n_sat)
    # a slow run: 2 video frames between instructions (so it lasts > 0.5 s of board time)
    g = Q.grover(6, 37, iters=2)
    cl.load(g.ins, 100)
    cl.set_n(6)
    cl.link.send(M.run_dgram(100, len(g.ins), 2))
    time.sleep(0.2)
    st = cl.query()
    assert st["busy"] == 1 and st["running"] == 1
    try:
        cl.amps(0, 4)
        assert False, "amplitudes read while busy"
    except H.Busy as e:
        assert e.args[0]["busy"] == 1
    while cl.query()["frames"] < st["frames"] + 6:
        time.sleep(0.05)
    st = cl.abort()
    d = cl._wait((b"QS",), 60.0)                 # the run's own answer, when it has stopped
    st = M.parse_stats(d)
    assert st["busy"] == 0
    n_done = st["n_ins"] - 8 * len(c.ins) - len(recs)
    assert 0 < n_done < len(g.ins)
    sim = M.QSim()
    sim.load(100, g.ins)
    sim.set_nq(6)
    sim.run(100, n_done)
    e, amps = cl.amps(0, 64)
    assert amps == amps_of(sim, 6)
    # the picture with cbits set (teleport, seed 3 sets both on some seeds: use the last one with any)
    for seed in range(1, 30):
        if model_run(c, 3, seed).creg == 0b11:
            break
    cl.seed(seed)
    cl.set_n(3)
    cl.run(0, len(c.ins))
    sim = model_run(c, 3, seed)
    b.frame("f0.ppm")
    img = b.frame("f1.ppm")
    want = M.screen(sim)
    assert np.array_equal(img, want), (img != want).sum()
    b.finish()

"""The whole board in simulation (deflate/board/nexys_a7_gzip_top.sv: netstack + the gzip service),
with a PC on its RMII pins.

    python3 -m pytest -q deflate/dv/test_board.py            (make -C deflate board)
    sudo python3 -m pytest -q deflate/dv/test_board.py -k tap  (make -C deflate tap)

Most tests use a Python PC (dv/simpc.py) on a Unix socket: it answers the board's ARP and runs
the real host tool's client (host/gz_send.py GzClient) unchanged, and can lose, repeat or delay
datagrams. The TAP test needs root: Linux itself is the PC (tap device, 192.168.7.1/24), and the
host tool runs as a separate program on a real UDP socket, then gunzip checks the .gz file.

Each .gz file must be byte for byte the model's (deflate/model/dfl_model.py) and give the file
back through stock gunzip.
"""
import gzip
import os
import random
import shutil
import struct
import subprocess
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(ROOT, "model"))
sys.path.insert(0, os.path.join(ROOT, "host"))
sys.path.insert(0, HERE)
import dfl_model as M      # noqa: E402
import gz_send             # noqa: E402
import simpc               # noqa: E402
from test_deflate import BUILD, RTL_ALL, VCOV, build, corpus      # noqa: E402

NET = [os.path.join(REPO, "netstack", "rtl", f) for f in
       ("net_pkg.sv", "rmii_rx.sv", "rmii_tx.sv", "net_rx.sv", "net_engine.sv", "net_ram.sv", "net_stack.sv")]
SRCS = NET + RTL_ALL + [os.path.join(ROOT, "board", "nexys_a7_gzip_top.sv"),
                    os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                    os.path.join(HERE, "tb", "gzip_board_tb.sv"), os.path.join(HERE, "tb", "net_dpi.c")]


class Board:
    """the simulated board, running until closed"""

    def __init__(self, name, net):
        exe = build("gzip_board_tb", SRCS, {}, "board")
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        self.log = open(os.path.join(d, "sim.log"), "w")
        args = ["stdbuf", "-oL", exe, "+net=" + net]
        if VCOV:
            os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
            args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
        self.p = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT, cwd=d)
        self.dir = d

    def counters(self):
        """after the end: frames to/from, bad FCS, jobs, requests, resends, full"""
        self.p.wait(timeout=60)
        self.log.close()
        for line in open(os.path.join(self.dir, "sim.log")):
            if line.startswith("N "):
                return [int(v) for v in line.split()[1:]]
        raise AssertionError("no counters: " + open(os.path.join(self.dir, "sim.log")).read()[-2000:])


def sim_pc(name, **kw):
    board = Board(name, "unix:" + os.path.join(BUILD, name, "cable"))
    link = simpc.SimLink(os.path.join(BUILD, name, "cable"), **kw)
    return board, link


def check(data, gz):
    assert gz == M.gzip(data), "not the model's .gz (%d vs %d bytes)" % (len(gz), len(M.gzip(data)))
    assert gzip.decompress(gz) == data
    r = subprocess.run(["gunzip", "-c"], input=gz, capture_output=True, check=True)
    assert r.stdout == data


def files():
    c = corpus()
    return {k: c[k] for k in ("empty", "one", "three", "run1000", "words", "random40k", "mixed", "far")}


def test_files():
    """files of every kind, one job each, on a clean cable"""
    board, link = sim_pc("board_files")
    cli = gz_send.GzClient(link, timeout=5.0, tries=20)
    try:
        for name, data in files().items():
            check(data, cli.compress(data))
    finally:
        link.close()
    n = board.counters()
    assert n[2] == 0                     # no bad FCS
    assert n[3] == len(files())          # jobs finished
    assert n[5] == 0                     # no resends on a clean cable
    assert cli.resends == 0


def test_lost_and_repeated():
    """datagrams lost, repeated and delayed on purpose both ways: the .gz is still exact, and the
    board answered resends with the same reply (counted)"""
    script = {("tx", 3): "drop", ("rx", 5): "drop", ("tx", 8): "dup", ("rx", 9): "drop",
              ("tx", 12): "late", ("tx", 20): "dup", ("rx", 20): "drop", ("rx", 21): "drop"}
    board, link = sim_pc("board_loss", script=script, drop_tx=0.05, drop_rx=0.05, dup_tx=0.05, seed=3)
    cli = gz_send.GzClient(link, timeout=1.0, tries=50)
    data = corpus()["mixed"]
    try:
        check(data, cli.compress(data, sid=0x1234))
        check(b"second job after losses " * 50, cli.compress(b"second job after losses " * 50, sid=0x1235))
    finally:
        link.close()
    n = board.counters()
    assert cli.resends >= 5
    assert n[5] >= 3                     # the board answered resends from its saved reply
    assert n[3] == 2


def test_jobs_and_strays():
    """a job abandoned half way and a new one started; requests for another job id, a stale
    sequence number, a short datagram and other ports are ignored; a repeated start doesn't
    restart a running job"""
    board, link = sim_pc("board_jobs")
    cli = gz_send.GzClient(link, timeout=5.0, tries=20)
    data = corpus()["words"][:20000]
    try:
        # half a job: start, three pieces, then walk away
        link.send(b"ZS" + struct.pack(">H", 7))
        assert link.recv(5.0) == b"zS\x00\x07\x01"
        for seq in range(3):
            link.send(b"ZD" + struct.pack(">HHB", 7, seq, 0) + data[seq * 1000:(seq + 1) * 1000])
            r = link.recv(5.0)
            assert r[:6] == b"zD" + struct.pack(">HH", 7, seq) and r[6] & 1
        # a repeated start for job 7 only answers (the job keeps going)
        link.send(b"ZS" + struct.pack(">H", 7))
        assert link.recv(5.0) == b"zS\x00\x07\x01"
        link.send(b"ZD" + struct.pack(">HHB", 7, 3, 0) + data[3000:4000])
        r = link.recv(5.0)
        assert r[:6] == b"zD" + struct.pack(">HH", 7, 3) and r[6] & 1
        # junk: another job id, a sequence number from the past, too short, another port
        link.send(b"ZD" + struct.pack(">HHB", 8, 4, 0) + b"x" * 10)
        link.send(b"ZD" + struct.pack(">HHB", 7, 1, 0) + b"x" * 10)
        link.send(b"ZD\x00")
        link.send(b"hello")
        link.send(b"ZS\x00\x09", dport=5006)
        assert link.recv(2.0) is None
        # a new job replaces the abandoned one
        check(data, cli.compress(data, sid=9))
    finally:
        link.close()
    n = board.counters()
    assert n[3] == 1


def test_big_file():
    """a 300 KB file of mixed text and noise: many blocks of every kind, positions past 64 KiB,
    the input FIFO filling ("full" replies)"""
    board, link = sim_pc("board_big")
    cli = gz_send.GzClient(link, timeout=10.0, tries=20)
    c = corpus()
    data = (c["netstack_rtl"] + c["random6k"] + c["words"])[:300000]
    try:
        t = time.time()
        gz = cli.compress(data)
        dt = time.time() - t
        check(data, gz)
    finally:
        link.close()
    n = board.counters()
    with open(os.path.join(BUILD, "board_big", "result.txt"), "w") as f:
        f.write("%d -> %d bytes, %d requests, %d full, %.1f s wall\n" % (len(data), len(gz), cli.requests,
                                                                        cli.fulls, dt))
    assert n[3] == 1


@pytest.mark.skipif(os.geteuid() != 0 or not os.path.exists("/dev/net/tun"), reason="needs root and /dev/net/tun")
def test_tap():
    """Linux is the PC: ping the board, then host/gz_send.py (a separate program, a real UDP
    socket) compresses files, gunzip opens the results"""
    tap = os.environ.get("TAP_IF", "tapgz")
    board = Board("board_tap", "tap:" + tap)
    d = board.dir
    try:
        for _ in range(100):
            if subprocess.run(["ip", "link", "show", tap], capture_output=True).returncode == 0:
                break
            time.sleep(0.1)
        sh = lambda c: subprocess.run(c, shell=True, check=False, capture_output=True)  # noqa: E731
        sh("sysctl -w net.ipv6.conf.%s.disable_ipv6=1" % tap)
        sh("ip addr flush dev %s" % tap)
        subprocess.run("ip addr add 192.168.7.1/24 dev %s && ip link set %s up" % (tap, tap), shell=True, check=True)
        if shutil.which("ping"):
            r = subprocess.run(["ping", "-c", "2", "-W", "5", "192.168.7.10"], capture_output=True, text=True)
            assert r.returncode == 0, r.stdout
        for name, data in (("readme.txt", corpus()["readme"]), ("noise.bin", corpus()["random6k"]),
                           ("empty.txt", b"")):
            path = os.path.join(d, name)
            open(path, "wb").write(data)
            r = subprocess.run([sys.executable, os.path.join(ROOT, "host", "gz_send.py"), path,
                                "--timeout", "3"], capture_output=True, text=True, timeout=600)
            assert r.returncode == 0, r.stderr
            gz = open(path + ".gz", "rb").read()
            check(data, gz)
            # gunzip on the file itself, as a user would
            os.unlink(path)
            subprocess.run(["gunzip", path + ".gz"], check=True)
            assert open(path, "rb").read() == data
    finally:
        board.p.terminate()
        board.p.wait(timeout=30)


class LateFullLink(simpc.SimLink):
    """holds back the first "full" reply until the PC has timed out and sent the same piece
    again, then hands it over just before the reply to that resend (a late datagram)"""

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.held_rx, self.queue = None, []
        self.done = False

    def recv(self, timeout):
        if self.queue:
            return self.queue.pop(0)
        r = super().recv(timeout)
        if r is None:
            return None
        if not self.done and len(r) == 7 and r[:2] == b"zD" and not r[6] & 1:
            if self.held_rx is None:
                self.held_rx = r             # the PC times out and sends the piece again
                return None
        if self.held_rx is not None and r[:6] == self.held_rx[:6]:
            self.queue.append(r)             # the late "full" first, then this reply
            r, self.held_rx, self.done = self.held_rx, None, True
        return r


def test_late_full_reply():
    """a "full" reply that arrives after the PC sent the same piece again, and that resend was
    accepted: the PC's poll then gets the resend's reply again. The reply says the piece was
    taken, so the PC doesn't send it a second time (it would end up twice in the file)"""
    name = "board_latefull"
    board = Board(name, "unix:" + os.path.join(BUILD, name, "cable"))
    link = LateFullLink(os.path.join(BUILD, name, "cable"))
    cli = gz_send.GzClient(link, timeout=2.0, tries=20)
    c = corpus()
    data = (c["random40k"] + c["words"])[:60000]
    try:
        check(data, cli.compress(data, sid=0x4242))
    finally:
        link.close()
    assert link.done, "no full reply happened"
    n = board.counters()
    assert n[3] == 1


def test_same_id_again():
    """two jobs one after the other with the same job id (the host tool picks ids at random, so
    this happens): once the first job is done, the start begins a new one instead of being
    taken for a repeat"""
    board, link = sim_pc("board_sameid")
    cli = gz_send.GzClient(link, timeout=5.0, tries=3)
    try:
        check(b"first file " * 300, cli.compress(b"first file " * 300, sid=0x0777))
        check(b"second file, same id " * 200, cli.compress(b"second file, same id " * 200, sid=0x0777))
    finally:
        link.close()
    n = board.counters()
    assert n[3] == 2

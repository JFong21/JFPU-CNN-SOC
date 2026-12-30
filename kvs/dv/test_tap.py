"""Real memcached clients against the simulated board over a real network stack: Linux's. A TAP
device (tap0, 192.168.7.1/24) is the PC's Ethernet port and the board testbench is the cable
(+net=tap:tap0). The clients run unchanged, as they would on the PC: Linux's UDP sockets and ARP.

    sudo make -C kvs tap        (needs root, /dev/net/tun and the ip tool; skipped otherwise)

  * kvs/host/kv_client.py: the same commands go to the board and to a real memcached 1.6
    (started here on 127.0.0.1 with -U), and every answer must match (version and stats aside)
  * libmemcached's memccp --udp stores files on the board; kv_client reads them back
  * memcaslap -U (libmemcached's load generator, UDP mode) runs against the board for a few
    seconds with no errors (the board runs at simulated speed, so its rate here means nothing)
  * a client that restarts (new socket, request IDs starting over) is answered at once
"""
import os
import re
import shutil
import socket
import subprocess
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "host"))
import kv_client as K      # noqa: E402
from test_board import board_exe      # noqa: E402
from test_kvs import BUILD      # noqa: E402

TAP = os.environ.get("TAP_IF", "tap0")
PC, BOARD = "192.168.7.1", "192.168.7.10"


def _can_tap():
    return os.geteuid() == 0 and os.path.exists("/dev/net/tun") and shutil.which("ip")


def _sh(cmd, check=True):
    return subprocess.run(cmd, shell=True, check=check, capture_output=True, text=True)


def _free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


@pytest.fixture(scope="module")
def board():
    exe = board_exe()
    d = os.path.join(BUILD, "tap")
    os.makedirs(d, exist_ok=True)
    _sh(f"ip link del {TAP}", check=False)
    _sh(f"ip tuntap add dev {TAP} mode tap")
    _sh(f"sysctl -w net.ipv6.conf.{TAP}.disable_ipv6=1", check=False)
    _sh(f"ip addr add {PC}/24 dev {TAP}")
    _sh(f"ip link set {TAP} up")
    log = open(os.path.join(d, "sim.log"), "w")
    sim = subprocess.Popen([exe, f"+net=tap:{TAP}"], stdout=log, stderr=subprocess.STDOUT, cwd=d)
    try:
        c = K.Client(BOARD, timeout=5.0, retries=5)
        t = time.monotonic()
        while True:                      # the index clear, then the first answer
            try:
                assert c.version() == b"VERSION 1.6.24-kvs"
                break
            except K.Error:
                assert time.monotonic() - t < 120, "the board never answered"
        c.close()
        yield d
    finally:
        sim.kill()
        log.close()
        _sh(f"ip link del {TAP}", check=False)


@pytest.fixture(scope="module")
def memcached():
    port = _free_port()
    p = subprocess.Popen(["memcached", "-u", "root", "-l", "127.0.0.1", "-p", str(port), "-U", str(port), "-m", "64"])
    time.sleep(0.5)
    yield port
    p.kill()


SCRIPT = [b"set a 0 0 5\r\nhello\r\n", b"get a b\r\n", b"add a 0 0 1\r\nx\r\n", b"add b 3 0 2\r\nhi\r\n",
          b"append a 0 0 6\r\n world\r\n", b"prepend b 0 0 1\r\n>\r\n", b"get a b\r\n",
          b"set n 0 0 2\r\n10\r\n", b"incr n 5\r\n", b"decr n 100\r\n", b"incr n 18446744073709551615\r\n",
          b"get n\r\n", b"touch a 100\r\n", b"gat 0 a\r\n", b"delete b\r\n", b"delete b\r\n",
          b"get " + b"k" * 251 + b"\r\n", b"set big 0 0 1300\r\n" + b"z" * 1300 + b"\r\n",
          b"get big big big\r\n", b"bogus\r\n", b"set a 0 0 2\r\nabc\r\n", b"flush_all\r\n", b"get a n big\r\n"]


@pytest.mark.skipif(not _can_tap(), reason="needs root, /dev/net/tun and the ip tool")
def test_same_answers_as_memcached(board, memcached):
    hw = K.Client(BOARD, timeout=5.0, retries=5)
    sw = K.Client("127.0.0.1", memcached)
    sw.flush_all()
    for text in SCRIPT:
        a, b = hw.request(text), sw.request(text, settle=0.3)
        assert a == b, (text[:60], a[:200], b[:200])
    # gets/cas: the cas numbers are each server's own; the protocol around them must agree
    for c in (hw, sw):
        c.set(b"c", b"1")
        v, cas = c.gets(b"c")
        assert c.cas(b"c", b"2", cas) == b"STORED" and c.cas(b"c", b"3", cas) == b"EXISTS"
        assert c.get(b"c") == b"2"
    st = hw.stats()
    assert st["version"] == "1.6.24-kvs" and int(st["curr_items"]) >= 1


@pytest.mark.skipif(not _can_tap(), reason="needs root, /dev/net/tun and the ip tool")
def test_memccp_udp(board, tmp_path):
    files = []
    for i, size in enumerate((1, 100, 1000)):
        f = tmp_path / ("file%d.txt" % i)
        f.write_bytes(bytes(65 + (j % 26) for j in range(size)))
        files.append(f)
    r = subprocess.run(["memccp", "--servers=%s:11211" % BOARD, "--udp"] + [str(f) for f in files],
                       capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, r.stdout + r.stderr
    c = K.Client(BOARD, timeout=5.0, retries=5)
    time.sleep(1.0)                      # memccp's UDP sets ask no answer: give the board time
    for f in files:
        assert c.get(f.name.encode()) == f.read_bytes(), f.name


@pytest.mark.skipif(not _can_tap(), reason="needs root, /dev/net/tun and the ip tool")
def test_memcaslap_udp(board):
    r = subprocess.run(["memcaslap", "-s", "%s:11211" % BOARD, "-U", "-t", "8s", "-T", "1", "-c", "1",
                        "-X", "64"], capture_output=True, text=True, timeout=120)
    out = r.stdout + r.stderr
    print(out[-1500:])
    gets = int(re.search(r"cmd_get: (\d+)", out).group(1))
    sets = int(re.search(r"cmd_set: (\d+)", out).group(1))
    assert gets + sets > 0, out
    assert int(re.search(r"packet_disorder: (\d+)", out).group(1)) == 0, out
    st = K.Client(BOARD, timeout=5.0).stats()
    assert int(st["cmd_set"]) >= sets, st


@pytest.mark.skipif(not _can_tap(), reason="needs root, /dev/net/tun and the ip tool")
def test_client_restart(board):
    a = K.Client(BOARD, timeout=5.0)
    assert a.set(b"r", b"before") == b"STORED"
    a.close()
    for i in range(3):                   # new sockets (new ports), request IDs from 0 each time
        b = K.Client(BOARD, timeout=5.0, retries=0)
        b.rid = 0xFFFF
        assert b.get(b"r") == (b"after%d" % (i - 1) if i else b"before")
        assert b.set(b"r", b"after%d" % i) == b"STORED"
        b.close()

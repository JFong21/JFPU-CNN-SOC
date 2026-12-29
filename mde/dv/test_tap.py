"""The PC tools (mde/host/md_feed.py, md_watch.py) against the simulated board over a real network
stack: Linux's. A TAP device (tap0, 192.168.7.1/24) is the PC's Ethernet port and the board
testbench is the cable (+net=tap:tap0, tb/net_dpi.c). The two tools run unchanged, as they would
on the PC: Linux's own UDP sockets, multicast routing, IGMP join and ARP.

    sudo make -C mde tap        (needs root, /dev/net/tun and the ip tool; skipped otherwise)

Checks: md_feed configures the board, its feed (with packets dropped on purpose) is caught up by
re-requests to the exchange's last message, and md_watch receives every update the board counted
(pub_seq 0, 1, 2, ... with none missing). Linux runs on the wall clock and the board on simulated
time, much slower, so the board sees the feed in bursts and folds more of it into each update.
"""
import os
import re
import shutil
import subprocess
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from test_board import SRCS      # noqa: E402
from test_mde import BUILD, build      # noqa: E402

TAP = os.environ.get("TAP_IF", "tap0")
PC = "192.168.7.1"
HOST = os.path.join(ROOT, "host")


def _can_tap():
    return os.geteuid() == 0 and os.path.exists("/dev/net/tun") and shutil.which("ip")


def _sh(cmd, check=True):
    return subprocess.run(cmd, shell=True, check=check, capture_output=True, text=True)


@pytest.mark.skipif(not _can_tap(), reason="needs root, /dev/net/tun and the ip tool")
def test_pc_tools_over_tap():
    exe = build("mde_board_tb", SRCS, {}, "board")
    d = os.path.join(BUILD, "tap")
    os.makedirs(d, exist_ok=True)
    _sh(f"ip link del {TAP}", check=False)
    _sh(f"ip tuntap add dev {TAP} mode tap")
    _sh(f"sysctl -w net.ipv6.conf.{TAP}.disable_ipv6=1", check=False)
    _sh(f"ip addr add {PC}/24 dev {TAP}")
    _sh(f"ip link set {TAP} up")
    log = open(os.path.join(d, "sim.log"), "w")
    sim = subprocess.Popen([exe, f"+net=tap:{TAP}", "+cycles=400000000"], stdout=log,
                           stderr=subprocess.STDOUT, cwd=d)
    watch = None
    try:
        time.sleep(1.0)
        wlog = open(os.path.join(d, "watch.log"), "w")      # a file: a full pipe would stall it
        watch = subprocess.Popen([sys.executable, "-u", os.path.join(HOST, "md_watch.py"), "--iface", PC],
                                 stdout=wlog, stderr=subprocess.STDOUT)
        time.sleep(0.5)
        feed = subprocess.run([sys.executable, os.path.join(HOST, "md_feed.py"), "--iface", PC,
                               "--seconds", "4", "--rate", "100", "--drop", "0.1", "--symbols", "8",
                               "--seed", "7"], capture_output=True, text=True, timeout=300)
        print(feed.stdout, feed.stderr)
        assert feed.returncode == 0, feed.stdout + feed.stderr
        time.sleep(1.0)
    finally:
        if watch:
            watch.terminate()
            watch.wait(timeout=10)
            wlog.close()
        sim.kill()
        log.close()
        _sh(f"ip link del {TAP}", check=False)
    out = open(os.path.join(d, "watch.log")).read()
    st = dict(re.findall(r"^\s+(\w+)\s+(\d+)$", feed.stdout, re.M))
    m = re.search(r"board expects seq (\d+), exchange is at (\d+)", feed.stdout)
    assert m and m.group(1) == m.group(2), feed.stdout
    assert int(st["gaps"]) > 0 and int(st["requests"]) > 0 and int(st["malformed"]) == 0
    pubs = int(st["pubs"])
    seqs = sorted({int(x) for x in re.findall(r"^#(\d+)", out, re.M)})
    assert "missing" not in out, out[-2000:]
    assert seqs == list(range(pubs)), (pubs, seqs[:5], seqs[-5:])

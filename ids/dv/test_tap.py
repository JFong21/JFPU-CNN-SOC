"""The PC side for real: Linux's network stack, the PC tools and tcpreplay against the simulated
board. A TAP device (tap0, 192.168.7.1/24) is the PC's Ethernet port and the board testbench is
the cable (+net=tap:tap0, mde/dv/tb/net_dpi.c).

    sudo make -C ids tap        (needs root, /dev/net/tun, ip and tcpreplay; skipped otherwise)

Steps, as on the real PC (docs/learn/79): ids_load.py loads the demo rules over Linux's UDP
socket; ids_alerts.py --json listens on port 9301; ids_traffic.py writes a pcap of synthetic
connections; tcpreplay sends it onto tap0 (the board is a sniffer: the frames are for other
MACs). The alerts printed must be the model's for that pcap (Linux's own frames on the link,
ARP and the like, are sniffed too and change the frame numbers, so those aren't compared).
"""
import json
import os
import shutil
import subprocess
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from test_board import SRCS      # noqa: E402
import test_ids as TI            # noqa: E402
from test_ids import M, R, BUILD     # noqa: E402

TAP = os.environ.get("TAP_IF", "tap0")
PC = "192.168.7.1"
HOST = os.path.join(ROOT, "host")


def _can_tap():
    return (os.geteuid() == 0 and os.path.exists("/dev/net/tun") and shutil.which("ip")
            and shutil.which("tcpreplay"))


def _sh(cmd, check=True):
    return subprocess.run(cmd, shell=True, check=check, capture_output=True, text=True)


@pytest.mark.skipif(not _can_tap(), reason="needs root, /dev/net/tun, ip and tcpreplay")
def test_tcpreplay_over_tap():
    exe = TI.build("ids_board_tb", SRCS, {"NPOS": 1024, "FB": 8}, "board")
    d = os.path.join(BUILD, "tap")
    os.makedirs(d, exist_ok=True)
    rules = os.path.join(ROOT, "rules", "demo.rules")
    pcap = os.path.join(d, "traffic.pcap")
    r = subprocess.run([sys.executable, os.path.join(HOST, "ids_traffic.py"), rules, pcap, "--seed", "9",
                        "--flows", "10", "--udp", "10", "--faults", "0.1"], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    _sh(f"ip link del {TAP}", check=False)
    _sh(f"ip tuntap add dev {TAP} mode tap")
    _sh(f"sysctl -w net.ipv6.conf.{TAP}.disable_ipv6=1", check=False)
    _sh(f"ip addr add {PC}/24 dev {TAP}")
    _sh(f"ip link set {TAP} up")
    log = open(os.path.join(d, "sim.log"), "w")
    sim = subprocess.Popen([exe, f"+net=tap:{TAP}", "+cycles=600000000"], stdout=log,
                           stderr=subprocess.STDOUT, cwd=d)
    alog = open(os.path.join(d, "alerts.jsonl"), "w")
    al = None
    try:
        time.sleep(1.0)
        al = subprocess.Popen([sys.executable, "-u", os.path.join(HOST, "ids_alerts.py"), "--json", "--bind", PC],
                              stdout=alog, stderr=subprocess.STDOUT)
        ld = subprocess.run([sys.executable, os.path.join(HOST, "ids_load.py"), rules, "--board", "192.168.7.10"],
                            capture_output=True, text=True, timeout=900)
        print(ld.stdout, ld.stderr)
        assert ld.returncode == 0 and "generation 1" in ld.stdout, ld.stdout + ld.stderr
        rp = _sh(f"tcpreplay -i {TAP} --pps 50 {pcap}")
        print(rp.stdout[-400:])
        time.sleep(3.0)
        st = subprocess.run([sys.executable, os.path.join(HOST, "ids_load.py"), "--stats"],
                            capture_output=True, text=True, timeout=120)
        print(st.stdout)
    finally:
        if al:
            al.terminate()
            al.wait(timeout=10)
        alog.close()
        sim.kill()
        log.close()
        _sh(f"ip link del {TAP}", check=False)
    from scapy.utils import rdpcap
    from scapy.all import raw
    m = M.IDS()
    m.load_image(R.compile_file(rules))
    for p in rdpcap(pcap):
        m.frame(raw(p))
    want = [a[:8] for a in m.alerts]
    got = []
    for line in open(os.path.join(d, "alerts.jsonl")):
        j = json.loads(line)
        import socket
        ipn = lambda s: int.from_bytes(socket.inet_aton(s), "big")      # noqa: E731
        got.append((j["kind"], j["proto"], j["rule"], ipn(j["src"]), ipn(j["dst"]), j["sport"], j["dport"], j["offset"]))
    assert got == want, "board %d alerts, model %d\n%s\n%s" % (len(got), len(want), got[:5], want[:5])
    assert len(got) > 3
    assert " 0\n" in st.stdout.split("ring_drop")[1][:20]

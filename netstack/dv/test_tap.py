"""The web server against a real TCP stack: Linux's. A TAP device (tap0, 192.168.7.1/24) is
the PC's Ethernet port, and this test is the cable: every frame Linux sends on tap0 goes into
the simulated board's RMII pins, and every frame the board sends comes out on tap0. Then
ordinary programs talk to the RTL: ping, curl for the page, the JSON and a 404, several
curls at once, and Python's http.client reading the page twice on fresh connections.

    sudo make -C netstack/dv tap        (needs /dev/net/tun, the ip tool, curl, ping)

Linux's timers run on the wall clock and the board's on simulated time, which here runs at
roughly a hundredth of real time; TCP doesn't care (its retransmit timer only makes it
send a request again, which the board answers again).
"""
import fcntl
import json
import os
import shutil
import struct
import subprocess
import time

import cocotb
from cocotb.triggers import ClockCycles, Timer

import netbfm as B

TAP = os.environ.get("TAP_IF", "tap0")
PC = "192.168.7.1"
BOARD = B.MY_IP


def open_tap(name):
    fd = os.open("/dev/net/tun", os.O_RDWR | os.O_NONBLOCK)
    ifr = struct.pack("16sH", name.encode(), 0x0002 | 0x1000)    # IFF_TAP | IFF_NO_PI
    fcntl.ioctl(fd, 0x400454CA, ifr)                              # TUNSETIFF
    sh = lambda c: subprocess.run(c, shell=True, check=False, capture_output=True)  # noqa: E731
    sh(f"sysctl -w net.ipv6.conf.{name}.disable_ipv6=1")          # no IPv6 chatter
    sh(f"ip addr flush dev {name}")
    subprocess.run(f"ip addr add {PC}/24 dev {name}", shell=True, check=True)
    subprocess.run(f"ip link set {name} up", shell=True, check=True)
    return fd


class Cable:
    """moves frames between tap0 and the board's pins, both ways"""

    def __init__(self, dut, fd):
        self.fd = fd
        self.drv = B.LineDriver(dut)
        self.mon = B.LineMonitor(dut)
        self.to_board = self.from_board = 0
        cocotb.start_soon(self._in())
        cocotb.start_soon(self._out())

    async def _in(self):
        while True:
            try:
                f = os.read(self.fd, 2048)
            except BlockingIOError:
                await Timer(2, "us")
                continue
            f = B.pad60(f)
            self.to_board += 1
            await self.drv.send(f + B.fcs(f))

    async def _out(self):
        while True:
            f = await self.mon.q.get()
            self.from_board += 1
            os.write(self.fd, f)


async def run(cmd, timeout_s=120):
    """run a program while the simulation keeps going; returns (exit code, stdout)"""
    p = subprocess.Popen(cmd, shell=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    t0 = time.time()
    while p.poll() is None:
        await Timer(5, "us")
        if time.time() - t0 > timeout_s:
            p.kill()
            raise AssertionError(f"{cmd}: timed out")
    out, err = p.communicate()
    return p.returncode, out.decode(errors="replace"), err.decode(errors="replace")


@cocotb.test()
async def test_linux(dut):
    """ping, curl and Python's http.client against the simulated board through tap0"""
    for tool in ("ip", "curl", "ping"):
        assert shutil.which(tool), f"needs {tool}"
    dut.my_mac.value = B.mac_int(B.MY_MAC)
    dut.my_ip.value = B.ip_int(BOARD)
    dut.sw.value = 0x1234
    dut.rst_n.value = 0
    fd = open_tap(TAP)
    cable = Cable(dut, fd)
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    log = dut._log

    rc, out, err = await run(f"ping -c 3 -i 0.3 -W 5 {BOARD}")
    log.info(out.strip().splitlines()[-2] if out else err)
    assert rc == 0, out + err

    t0 = time.time()
    rc, out, err = await run(f"curl -sS -i --max-time 60 http://{BOARD}/")
    log.info(f"curl / took {time.time() - t0:.1f} s wall:\n{out}")
    assert rc == 0 and out.startswith("HTTP/1.1 200 OK") and "switches  4660" in out, out + err

    rc, out, err = await run(f"curl -sS --max-time 60 http://{BOARD}/json")
    assert rc == 0, err
    d = json.loads(out)
    log.info(f"/json: {d}")
    assert d["sw"] == 0x1234 and d["http"] >= 1 and d["icmp_tx"] == 3, d

    rc, out, err = await run(f"curl -sS -o /dev/null -w '%{{http_code}}' --max-time 60 "
                             f"http://{BOARD}/nothing-here")
    assert rc == 0 and out == "404", out + err

    # a browser-sized request: Chrome's GET with its User-Agent, Accept, Accept-Language and
    # Cache-Control lines is 500..700 bytes, more than the 536 a client may send without an MSS
    # option from the server. It must still come in one segment (the server's SYN+ACK offers
    # an MSS of 1460) and get the page
    big = " ".join(f"-H 'X-Pad{k}: {'v' * 60}'" for k in range(10))
    rc, out, err = await run(f"curl -sS -i --max-time 60 {big} http://{BOARD}/")
    assert rc == 0 and out.startswith("HTTP/1.1 200 OK"), out + err
    log.info(f"a {len(big)}-byte-header request got the page")

    # five at once, as a browser opening several connections would
    cmd = " & ".join(f"curl -sS --max-time 90 http://{BOARD}/json > /tmp/tap_par{k}.txt"
                     for k in range(5)) + " & wait"
    rc, out, err = await run(cmd, timeout_s=180)
    for k in range(5):
        with open(f"/tmp/tap_par{k}.txt") as fh:
            json.loads(fh.read())
    log.info("five parallel curls: all got their JSON")

    py = ("import http.client as h\n"
          "for _ in range(2):\n"
          f"    c = h.HTTPConnection('{BOARD}', 80, timeout=60)\n"
          "    c.request('GET', '/')\n"
          "    r = c.getresponse()\n"
          "    b = r.read()\n"
          "    assert r.status == 200 and b'made by RTL' in b, (r.status, b)\n"
          "    c.close()\n"
          "print('ok')\n")
    with open("/tmp/tap_http.py", "w") as fh:
        fh.write(py)
    rc, out, err = await run("python3 -I /tmp/tap_http.py")
    assert rc == 0 and out.strip() == "ok", out + err

    u = dut.u
    log.info(f"frames to the board {cable.to_board}, from it {cable.from_board}; "
             f"connections {int(u.n_conn.value)}, pages {int(u.n_page.value)}, "
             f"404s {int(u.n_404.value)}, RSTs {int(u.n_rst.value)}, "
             f"dropped {B.stats(u)['rx_drop']}")
    assert int(u.n_404.value) == 1
    cable.mon.check()
    os.close(fd)

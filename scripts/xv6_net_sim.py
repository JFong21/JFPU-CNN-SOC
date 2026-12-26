#!/usr/bin/env python3
"""xv6 on the network, end to end (guide 45): the Ethernet build of the SoC model (NIC=1) boots xv6,
and Linux, through a TAP device on the model's RMII pins (sim/tb_soc.cpp +tap=), talks to it with
its own ping and sockets. Then hostile frames, and xv6 must still answer afterwards.

    sudo xv6_net_sim.py <Vsoc_top> [--port 5591] [--tap xv6tap0] [--log FILE] [--quick]
    sudo xv6_net_sim.py <Vsoc_top> --setup-only        only make the TAP device (make xv6-net-run)

Needs root (or CAP_NET_ADMIN) for the TAP device, iproute2, iputils ping and scapy. Linux is
192.168.7.1 on the TAP device; xv6 is 192.168.7.2, MAC 02:4a:46:50:00:02 (kernel/net.h).

Steps (each must pass; the script stops the model at the end):
  boot      the kernel finds the controller ("nic: ..." on the console)
  xv6->pc   udpsend from xv6 to a Linux socket and back (xv6 sends ARP first: nothing has
            told it Linux's MAC yet)
  ping      Linux pings xv6: 5 small, 3 of the largest unfragmented size (1472 bytes of data)
  udp       udpecho on xv6; Linux sends datagrams one at a time, then 1472 bytes, then a burst of 20
            back to back (the 8-frame receive ring drops some: every echo that comes back is checked)
  pc        xv6 pings Linux
  api       nettest: the socket system calls against bad arguments
  hostile   malformed IPv4/UDP/ICMP/ARP headers, fragments, bad FCS, runts, giants, frames cut short,
            foreign and multicast destinations: none may reach udpecho, each must land in a drop counter
  flood     Linux ping -f (as fast as answers come) and 300 back-to-back broadcast frames; 300 frames
            of random mutations of a valid datagram (6 at a time, so each one is parsed); then the shell, ping and udpecho must still work
"""
import argparse
import os
import random
import re
import socket
import subprocess
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PC_IP, XV6_IP = "192.168.7.1", "192.168.7.2"
XV6_MAC = "02:4a:46:50:00:02"


def sh(cmd, check=True):
    r = subprocess.run(cmd, shell=True, capture_output=True, text=True)
    if check and r.returncode:
        sys.exit(f"xv6-net: '{cmd}' failed: {r.stderr.strip()}")
    return r


def setup_tap(tap):
    # another device left with the same address (an earlier run with another --tap) takes the
    # 192.168.7.0/24 route, even while down: Linux's replies then go there and xv6 waits forever
    for ln in sh("ip -o -4 addr show", check=False).stdout.splitlines():
        dev = ln.split()[1]
        if dev != tap and f" {PC_IP}/" in ln:
            sys.exit(f"xv6-net: {dev} already has {PC_IP}; remove it (ip link del {dev}) or use --tap {dev}")
    if sh(f"ip link show {tap}", check=False).returncode:
        sh(f"ip tuntap add dev {tap} mode tap")
    sh(f"ip addr flush dev {tap}")
    sh(f"ip addr add {PC_IP}/24 dev {tap}")
    sh(f"ip link set {tap} mtu 1500 up")
    sh(f"ip neigh flush dev {tap}", check=False)


class Console:
    """the model's UART over TCP; a thread collects everything it prints"""

    def __init__(self, port, log):
        self.s = None
        for _ in range(100):
            try:
                self.s = socket.create_connection(("127.0.0.1", port))
                break
            except OSError:
                time.sleep(0.1)
        if self.s is None:
            sys.exit("xv6-net: could not connect to the model's UART")
        self.s.settimeout(0.5)
        self.buf = ""
        self.pos = 0
        self.log = log
        self.lock = threading.Lock()
        threading.Thread(target=self._rx, daemon=True).start()

    def _rx(self):
        while True:
            try:
                d = self.s.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                return
            if not d:
                return
            d = d.decode("latin-1")
            sys.stdout.write(d)
            sys.stdout.flush()
            if self.log:
                self.log.write(d)
            with self.lock:
                self.buf += d

    def wait(self, text, timeout=600):
        """everything after the last wait up to and including text; None on timeout"""
        end = time.time() + timeout
        while time.time() < end:
            with self.lock:
                i = self.buf.find(text, self.pos)
                if i >= 0:
                    out = self.buf[self.pos:i + len(text)]
                    self.pos = i + len(text)
                    return out
            time.sleep(0.05)
        return None

    def since(self, mark):
        with self.lock:
            return self.buf[mark:]

    def mark(self):
        with self.lock:
            return len(self.buf)

    def cmd(self, line, timeout=600):
        self.s.sendall((line + "\n").encode())
        out = self.wait("$ ", timeout)
        return None if out is None else out[len(line) + 1:] if out.startswith(line) else out


def ping(args, count):
    r = sh(f"ping -n {args} {XV6_IP}", check=False)
    m = re.search(r"(\d+) packets transmitted, (\d+) received", r.stdout)
    print(f"\n[linux ping {args}: {m.group(0) if m else r.stdout.strip()[-200:]}]")
    return int(m.group(2)) if m else 0


def netstat(con):
    out = con.cmd("netstat")
    st = {}
    for ln in (out or "").splitlines():
        f = ln.split()
        if len(f) == 2 and f[1].isdigit():
            st[f[0]] = int(f[1])
    return st


class Udp:
    """a Linux UDP socket talking to xv6's udpecho"""

    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind((PC_IP, 0))
        self.s.settimeout(20)

    def echo(self, data, port=7):
        self.s.sendto(data, (XV6_IP, port))
        while True:
            try:
                d, a = self.s.recvfrom(4096)
            except socket.timeout:
                return False
            if d == data and a == (XV6_IP, port):
                return True


def hostile_frames(scapy):
    """(name, frame bytes or (tag, bytes) for the testbench, drop counter that must move)"""
    from scapy.layers.l2 import ARP, Ether
    from scapy.layers.inet import ICMP, IP, UDP
    from scapy.packet import Raw
    tap_mac = scapy["mac"]
    E = Ether(dst=XV6_MAC, src=tap_mac)

    def ip(**kw):
        return IP(src=PC_IP, dst=XV6_IP, **kw)

    def raw_ip(hdr_bytes, payload=b""):
        return bytes(Ether(dst=XV6_MAC, src=tap_mac, type=0x0800) / Raw(hdr_bytes + payload))

    def fixsum(h):
        h = bytearray(h)
        h[10:12] = b"\0\0"
        s = sum(int.from_bytes(h[i:i + 2], "big") for i in range(0, len(h), 2))
        while s >> 16:
            s = (s & 0xFFFF) + (s >> 16)
        h[10:12] = (~s & 0xFFFF).to_bytes(2, "big")
        return bytes(h)

    good = bytes(ip() / UDP(sport=40000, dport=7) / Raw(b"BAD-SHOULD-NOT-ARRIVE"))
    hdr, body = good[:20], good[20:]
    f = []
    # IPv4 header
    f.append(("ip version 6", raw_ip(fixsum(bytes([0x65]) + hdr[1:]), body), "drop_ip_bad"))
    f.append(("ip ihl 4", raw_ip(fixsum(bytes([0x44]) + hdr[1:]), body), "drop_ip_bad"))
    f.append(("ip ihl 15 past the frame", raw_ip(fixsum(bytes([0x4F]) + hdr[1:]), body[:8]), "drop_ip_bad"))
    f.append(("ip total length 2000", raw_ip(fixsum(hdr[:2] + (2000).to_bytes(2, "big") + hdr[4:]), body), "drop_ip_bad"))
    f.append(("ip total length 10", raw_ip(fixsum(hdr[:2] + (10).to_bytes(2, "big") + hdr[4:]), body), "drop_ip_bad"))
    f.append(("ip bad header checksum", raw_ip(hdr[:10] + bytes([hdr[10] ^ 0x55]) + hdr[11:], body), "drop_ip_bad"))
    f.append(("ip more fragments", bytes(E / ip(flags="MF") / UDP(sport=40000, dport=7) / Raw(b"BAD-FRAG")), "drop_ip_frag"))
    f.append(("ip fragment offset", bytes(E / ip(frag=100) / Raw(b"BAD-FRAG2-xxxxxxxx")), "drop_ip_frag"))
    f.append(("ip for another host", bytes(E / IP(src=PC_IP, dst="192.168.7.99") / UDP(dport=7) / Raw(b"BAD-NOTME")), "drop_not_me"))
    f.append(("ip protocol 99", bytes(E / ip(proto=99) / Raw(b"x" * 20)), "drop_eth_type"))
    # UDP
    f.append(("udp length 4", bytes(E / ip() / UDP(sport=40000, dport=7, len=4) / Raw(b"BAD-ULEN4")), "drop_udp_bad"))
    f.append(("udp length past the packet", bytes(E / ip() / UDP(sport=40000, dport=7, len=600) / Raw(b"BAD-ULEN600")), "drop_udp_bad"))
    f.append(("udp bad checksum", bytes(E / ip() / UDP(sport=40000, dport=7, chksum=0x1234) / Raw(b"BAD-UCSUM")), "drop_udp_bad"))
    f.append(("udp header cut by ip length", raw_ip(fixsum(hdr[:2] + (24).to_bytes(2, "big") + hdr[4:]), body), "drop_udp_bad"))
    f.append(("udp to a closed port", bytes(E / ip() / UDP(sport=40000, dport=4444) / Raw(b"BAD-PORT")), "drop_no_port"))
    # ICMP
    f.append(("icmp bad checksum", bytes(E / ip() / ICMP(type=8, chksum=0x4321) / Raw(b"BAD-ICMP")), "drop_icmp_bad"))
    f.append(("icmp shorter than its header", raw_ip(fixsum(hdr[:2] + (24).to_bytes(2, "big") + hdr[4:9] + b"\x01" + hdr[10:]), b"\x08\0\xf7\xff"), "drop_icmp_bad"))
    # ARP
    f.append(("arp hlen 7", bytes(Ether(dst="ff:ff:ff:ff:ff:ff", src=tap_mac) / ARP(hwlen=7, op=1, psrc=PC_IP, pdst=XV6_IP)), "drop_arp_bad"))
    f.append(("arp op 3", bytes(Ether(dst="ff:ff:ff:ff:ff:ff", src=tap_mac) / ARP(op=3, psrc=PC_IP, pdst=XV6_IP)), "drop_arp_bad"))
    f.append(("arp ptype ipv6", bytes(Ether(dst="ff:ff:ff:ff:ff:ff", src=tap_mac) / ARP(ptype=0x86DD, op=1, psrc=PC_IP, pdst=XV6_IP)), "drop_arp_bad"))
    # Ethernet
    f.append(("unknown ethertype", bytes(Ether(dst=XV6_MAC, src=tap_mac, type=0x1234) / Raw(b"BAD-TYPE" * 6)), "drop_eth_type"))
    f.append(("another station's MAC", bytes(Ether(dst="02:4a:46:50:00:03", src=tap_mac) / ip() / UDP(dport=7) / Raw(b"BAD-MAC")), "nic_rxfilt"))
    f.append(("multicast", bytes(Ether(dst="01:00:5e:00:00:01", src=tap_mac) / ip() / UDP(dport=7) / Raw(b"BAD-MC")), "nic_rxfilt"))
    # the frames Linux can't send through a TAP device: testbench control frames (EtherType 0x88B5)
    ok = bytes(E / ip() / UDP(sport=40000, dport=7) / Raw(b"BAD-CTL-SHOULD-NOT-ARRIVE"))
    f.append(("bad FCS", ("BAD!", ok), "nic_rxbad"))
    f.append(("runt, 40 bytes", ("RAW!", ok[:40]), "nic_rxbad"))
    f.append(("frame cut mid-way", ("CUT!", (50).to_bytes(2, "big") + ok), "nic_rxbad"))
    f.append(("giant, 1600 bytes", ("RAW!", bytes(E / ip() / UDP(sport=40000, dport=7) / Raw(b"BAD-GIANT" + bytes(1550)))), "nic_rxbad"))
    f.append(("giant, 3000 bytes", ("RAW!", ok + bytes(3000)), "nic_rxbad"))
    return f


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sim")
    ap.add_argument("--port", type=int, default=5591)
    ap.add_argument("--tap", default="xv6tap0")
    ap.add_argument("--log", default=None)
    ap.add_argument("--setup-only", action="store_true")
    ap.add_argument("--quick", action="store_true", help="skip the flood and fuzz steps")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("plusargs", nargs="*", help="more +args for the model (+sd_image=... for an SD=1 build)")
    a = ap.parse_args()

    if os.geteuid() != 0:
        sys.exit("xv6-net: needs root for the TAP device (sudo make xv6-net-test)")
    setup_tap(a.tap)
    if a.setup_only:
        print(f"{a.tap}: {PC_IP}/24; xv6 will be {XV6_IP}")
        return

    from scapy.all import conf, get_if_hwaddr, sendp      # noqa: E402 (slow import)
    conf.verb = 0
    log = open(a.log, "w") if a.log else None
    image = os.path.join(ROOT, "os", "xv6", "build", "xv6.ddr.hex")
    sim = subprocess.Popen([a.sim, f"+ddr_image={image}", f"+tap={a.tap}", f"+tcp={a.port}", "+uart_div=16",
                            "+cycles=0xffffffffffff"] + a.plusargs, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    lines = [sim.stdout.readline() for _ in range(2)]
    if not any(ln.startswith("UART tcp:") for ln in lines):
        print("".join(lines))
        sim.kill()
        sys.exit("xv6-net: the model did not open its UART socket")
    threading.Thread(target=lambda: [None for _ in sim.stdout], daemon=True).start()
    con = Console(a.port, log)
    results = []

    def step(name, ok, detail=""):
        results.append((name, ok))
        print(f"\n[{'PASS' if ok else 'FAIL'}: {name}{' - ' + detail if detail else ''}]")
        return ok

    t0 = time.time()
    try:
        boot = con.wait("$ ", 900)
        if not step("boot", boot is not None and "nic: 2:4a:46:50:0:2" in boot,
                    f"shell after {time.time() - t0:.0f} s"):
            raise SystemExit

        # xv6 -> Linux: a listener that answers one datagram
        ls = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        ls.bind((PC_IP, 9000))
        ls.settimeout(600)

        def answer():
            try:
                d, addr = ls.recvfrom(2000)
                ls.sendto(b"pong:" + d, addr)
            except OSError:
                pass
        th = threading.Thread(target=answer, daemon=True)
        th.start()
        out = con.cmd(f"udpsend {PC_IP} 9000 hello-from-xv6", 900)
        step("xv6 udp to linux and back", out is not None and "answer from port 9000: pong:hello-from-xv6" in out)
        st = netstat(con)
        step("xv6 asked for Linux's MAC with ARP", st.get("arp_requests", 0) >= 1, f"{st.get('arp_requests')} requests")
        step("linux ping xv6", ping("-c 5 -i 0.2 -W 10", 5) == 5)
        step("linux ping xv6, 1472 bytes", ping("-c 3 -i 0.2 -W 10 -s 1472 -M do", 3) == 3)

        out = con.cmd("udpecho 7 &", 60)
        con.wait("listening on port 7", 120)
        u = Udp()
        step("udp echo, one at a time", all(u.echo(f"hello {k} from linux".encode()) for k in range(5)))
        big = bytes(random.Random(a.seed).randrange(256) for _ in range(1472))
        step("udp echo, 1472 bytes", u.echo(big))
        # a burst: Linux sends 20 at once; the ring holds 8, so some are dropped
        burst = [f"burst {k:02d} ".encode() + bytes(200) for k in range(20)]
        for d in burst:
            u.s.sendto(d, (XV6_IP, 7))
        got = []
        u.s.settimeout(15)
        try:
            while len(got) < 20:
                got.append(u.s.recvfrom(4096)[0])
        except socket.timeout:
            pass
        step("udp burst of 20", len(got) >= 8 and all(g in burst for g in got) and len(set(got)) == len(got),
             f"{len(got)} echoed")
        u.s.settimeout(20)

        out = con.cmd(f"ping {PC_IP} 3", 900)
        step("xv6 ping linux", out is not None and "3 sent, 3 received" in out)
        out = con.cmd("nettest", 900)
        step("socket api", out is not None and "nettest: OK" in out)

        # hostile frames
        sh(f"ip link set {a.tap} mtu 4000")
        before = netstat(con)
        mark = con.mark()
        tap_mac = get_if_hwaddr(a.tap)
        frames = hostile_frames({"mac": tap_mac})
        from scapy.layers.l2 import Ether
        from scapy.layers.inet import IP, UDP
        from scapy.packet import Raw
        want = {}
        for name, fr, counter in frames:
            if isinstance(fr, tuple):
                fr = bytes(Ether(dst=XV6_MAC, src=tap_mac, type=0x88B5) / Raw(fr[0].encode() + fr[1]))
            sendp(fr, iface=a.tap)
            want[counter] = want.get(counter, 0) + 1
        step("udp echo after hostile frames", u.echo(b"MARK after hostile"))
        after = netstat(con)
        printed = con.since(mark)
        leaked = [ln for ln in printed.splitlines() if "BAD-" in ln]
        step("no hostile datagram reached udpecho", not leaked, "; ".join(leaked))
        short = {c: (after.get(c, 0) - before.get(c, 0), n) for c, n in want.items()
                 if after.get(c, 0) - before.get(c, 0) < n}
        step("every hostile frame counted where it should be", not short,
             ", ".join(f"{c}: {d} of {n}" for c, (d, n) in short.items()) or
             ", ".join(f"{c} +{after.get(c, 0) - before.get(c, 0)}" for c in sorted(want)))

        if not a.quick:
            # ping -f sends at least 100 a second of Linux's time, which is ~40 us of the model's:
            # several times faster than xv6 answers in the model. The receive ring overflows (the
            # controller counts the drops) and some are answered; the point is that xv6 lives
            n = ping("-f -c 200 -W 10", 200)
            step("linux ping -f, 200", n >= 20, f"{n} answered")
            junk = [bytes(Ether(dst="ff:ff:ff:ff:ff:ff", src=tap_mac, type=0x88B6) / Raw(bytes([k & 0xFF]) * 46))
                    for k in range(300)]
            sendp(junk, iface=a.tap)
            # fuzz: a valid datagram to udpecho with 1-4 random bytes changed in its headers
            rng = random.Random(a.seed)
            base = bytearray(bytes(Ether(dst=XV6_MAC, src=tap_mac) / IP(src=PC_IP, dst=XV6_IP) /
                                   UDP(sport=40000, dport=7) / Raw(b"FUZZ" + bytes(30))))
            fuzz = []
            for _ in range(300):
                b = bytearray(base)
                for _ in range(rng.randint(1, 4)):
                    b[rng.randrange(12, 42)] = rng.randrange(256)
                fuzz.append(bytes(b[:rng.choice([len(b), rng.randrange(14, len(b) + 1)])]))
            # in groups of 6 with an echo after each, so the ring never overflows and every fuzzed
            # frame is really parsed
            for k in range(0, len(fuzz), 6):
                sendp(fuzz[k:k + 6], iface=a.tap)
                if not u.echo(b"MARK fuzz %d" % k):
                    break
            out = con.cmd("echo still alive", 600)
            step("shell after the flood", out is not None and "still alive" in out)
            step("udp echo after the flood", u.echo(b"MARK after flood"))
            step("linux ping xv6 after the flood", ping("-c 3 -i 0.2 -W 10", 3) == 3)
            st = netstat(con)
            print(f"\n[netstat after the flood: {st}]")
            step("no panic", "panic" not in con.since(0))
        sh(f"ip link set {a.tap} mtu 1500", check=False)
    except SystemExit:
        pass
    finally:
        sim.kill()
        sim.wait()
    ok = results and all(r for _, r in results)
    print(f"\n[{sum(r for _, r in results)} of {len(results)} steps passed, {time.time() - t0:.0f} s]")
    print("\nXV6-NET", "PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

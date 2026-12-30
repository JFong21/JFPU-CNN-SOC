"""The network on the simulated board's cable, without root: Ethernet frames over a Unix datagram
socket to the board testbench (mde/dv/tb/net_dpi.c, +net=unix:<path>). The PC, 192.168.7.1,
answers the board's ARP and talks to its control port; any other frame (the traffic the board
sniffs) goes onto the cable as it is. Every frame from the board is kept, in order.
"""
import os
import socket
import struct
import time

from scapy.all import ARP, ICMP, IP, UDP, Ether, raw

BOARD_MAC, BOARD_IP = "02:4a:46:50:00:0a", "192.168.7.10"
PC_MAC, PC_IP = "02:00:00:00:00:01", "192.168.7.1"
BURST_MAC = "02:00:00:00:00:7e"          # the testbench repeats such a frame +rep times


class SimNet:
    def __init__(self, path):
        self.path = path
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        if os.path.exists(path + ".pc"):
            os.unlink(path + ".pc")
        self.s.bind(path + ".pc")
        self.frames = []

    def put(self, frame):
        self.s.settimeout(None)
        for _ in range(400):
            try:
                self.s.sendto(frame, self.path + ".sim")
                return
            except (FileNotFoundError, ConnectionRefusedError):
                time.sleep(0.05)
        raise RuntimeError("no simulation on " + self.path)

    def udp(self, payload, sport=40000, dport=9300):
        self.put(raw(Ether(src=PC_MAC, dst=BOARD_MAC) / IP(src=PC_IP, dst=BOARD_IP) /
                     UDP(sport=sport, dport=dport) / payload))

    def ping(self, seq):
        self.put(raw(Ether(src=PC_MAC, dst=BOARD_MAC) / IP(src=PC_IP, dst=BOARD_IP) / ICMP(id=7, seq=seq) / b"hello"))

    def poll(self, timeout):
        """the next datagram from the board: ("udp", dport, sport, payload) / ("icmp",) / None"""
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
            e = Ether(f)
            self.frames.append(e)
            if ARP in e and e[ARP].op == 1 and e[ARP].pdst == PC_IP:
                self.put(raw(Ether(src=PC_MAC, dst=e.src) /
                             ARP(op=2, hwsrc=PC_MAC, psrc=PC_IP, hwdst=e[ARP].hwsrc, pdst=e[ARP].psrc)))
                continue
            if ICMP in e and e[ICMP].type == 0:
                return ("icmp",)
            if UDP in e:
                return ("udp", e[UDP].dport, e[UDP].sport, bytes(e[UDP].payload)[:e[UDP].len - 8])

    def close(self):
        try:
            self.s.sendto(b"Q", self.path + ".sim")
        except OSError:
            pass
        self.s.close()

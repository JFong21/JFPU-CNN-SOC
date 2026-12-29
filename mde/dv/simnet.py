"""The network on the simulated board's cable, without root: Ethernet frames over a Unix datagram
socket to the board testbench (tb/net_dpi.c, +net=unix:<path>). Two hosts sit on it:
  the exchange  192.168.7.2: sends the feed to the multicast group 239.7.7.1 and answers
                MoldUDP64 re-requests on its request port (unicast back to the board)
  the PC        192.168.7.1: sends control datagrams, receives the replies
Both answer the board's ARP. Every frame from the board is kept, in order, so the test can line
them up with the testbench's timestamps ("TX <clock>" lines).
"""
import os
import socket
import struct
import time

from scapy.all import ARP, IP, UDP, Ether, raw

BOARD_MAC, BOARD_IP = "02:4a:46:50:00:0a", "192.168.7.10"
HOSTS = {"192.168.7.1": "02:00:00:00:00:01", "192.168.7.2": "02:00:00:00:00:02"}
PC_IP, EXCH_IP = "192.168.7.1", "192.168.7.2"
FEED_MAC = "01:00:5e:07:07:01"           # 239.7.7.1's group MAC (RFC 1112)


def ip32(s):
    return struct.unpack(">I", socket.inet_aton(s))[0]


class SimNet:
    def __init__(self, path):
        self.path = path
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        if os.path.exists(path + ".pc"):
            os.unlink(path + ".pc")
        self.s.bind(path + ".pc")
        self.frames = []                 # every frame from the board: (index, scapy packet)
        self.n_sent = 0                  # frames to the board
        self.sent = []                   # and the frames themselves

    def _put(self, frame):
        self.s.settimeout(None)          # wait while the simulation's queue is full
        for _ in range(400):
            try:
                self.s.sendto(frame, self.path + ".sim")
                self.n_sent += 1
                self.sent.append(frame)
                return
            except (FileNotFoundError, ConnectionRefusedError):
                time.sleep(0.05)         # the simulation isn't up yet
        raise RuntimeError("no simulation on " + self.path)

    def feed(self, payload, multicast=True, sport=26400):
        """from the exchange to the feed group (or straight to the board: a re-request answer)"""
        dst_mac, dst_ip = (FEED_MAC, "239.7.7.1") if multicast else (BOARD_MAC, BOARD_IP)
        self._put(raw(Ether(src=HOSTS[EXCH_IP], dst=dst_mac) / IP(src=EXCH_IP, dst=dst_ip, ttl=1) /
                      UDP(sport=sport, dport=26400) / payload))

    def ctrl(self, payload, sport=40000):
        self._put(raw(Ether(src=HOSTS[PC_IP], dst=BOARD_MAC) / IP(src=PC_IP, dst=BOARD_IP) /
                      UDP(sport=sport, dport=26401) / payload))

    def poll(self, timeout):
        """the next UDP datagram from the board: (dst ip, dport, sport, payload, frame index), or None"""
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
            idx = len(self.frames)
            self.frames.append(e)
            if ARP in e and e[ARP].op == 1 and e[ARP].pdst in HOSTS:
                mac = HOSTS[e[ARP].pdst]
                self._put(raw(Ether(src=mac, dst=e.src) /
                              ARP(op=2, hwsrc=mac, psrc=e[ARP].pdst, hwdst=e[ARP].hwsrc, pdst=e[ARP].psrc)))
                continue
            if UDP in e:
                pl = bytes(e[UDP].payload)[:e[UDP].len - 8]          # without the Ethernet padding
                return e[IP].dst, e[UDP].dport, e[UDP].sport, pl, idx

    def close(self):
        try:
            self.s.sendto(b"Q", self.path + ".sim")      # the testbench stops
        except OSError:
            pass
        self.s.close()

"""The network on the simulated board's cable, without root: Ethernet frames over a Unix datagram
socket to the board testbench (mde/dv/tb/net_dpi.c, +net=unix:<path>). One host sits on it, the
PC (192.168.7.1), which answers the board's ARP and sends memcached UDP requests from any port.
"""
import os
import socket
import time

from scapy.all import ARP, ICMP, IP, UDP, Ether, raw

BOARD_MAC, BOARD_IP = "02:4a:46:4b:00:0a", "192.168.7.10"
PC_MAC, PC_IP = "02:00:00:00:00:01", "192.168.7.1"


class SimNet:
    def __init__(self, path):
        self.path = path
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        if os.path.exists(path + ".pc"):
            os.unlink(path + ".pc")
        self.s.bind(path + ".pc")
        self.n_frames = 0                # frames from the board (their order = the "TX" lines)
        self.n_sent = 0                  # frames to the board (the "RX" lines)
        self.sent_len = []               # their lengths (without FCS, before padding to 60)

    def _put(self, frame):
        self.s.settimeout(None)
        for _ in range(400):
            try:
                self.s.sendto(frame, self.path + ".sim")
                self.n_sent += 1
                self.sent_len.append(len(frame))
                return
            except (FileNotFoundError, ConnectionRefusedError):
                time.sleep(0.05)         # the simulation isn't up yet
        raise RuntimeError("no simulation on " + self.path)

    def udp(self, payload, sport=40000, dport=11211):
        """-> the index of the frame (for the testbench's RX stamps)"""
        self._put(raw(Ether(src=PC_MAC, dst=BOARD_MAC) / IP(src=PC_IP, dst=BOARD_IP) /
                      UDP(sport=sport, dport=dport) / payload))
        return self.n_sent - 1

    def ping(self, seq=1):
        self._put(raw(Ether(src=PC_MAC, dst=BOARD_MAC) / IP(src=PC_IP, dst=BOARD_IP) /
                      ICMP(type=8, id=0x77, seq=seq) / b"kvs ping"))

    def poll(self, timeout):
        """the next datagram (or ping answer) from the board: ("udp", dport, sport, payload, frame
        index) or ("icmp", seq, None, payload, index), or None after `timeout` seconds of nothing"""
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
            idx = self.n_frames
            self.n_frames += 1
            if ARP in e and e[ARP].op == 1 and e[ARP].pdst == PC_IP:
                self._put(raw(Ether(src=PC_MAC, dst=e.src) /
                              ARP(op=2, hwsrc=PC_MAC, psrc=PC_IP, hwdst=e[ARP].hwsrc, pdst=e[ARP].psrc)))
                continue
            if UDP in e:
                assert e[IP].dst == PC_IP and e[IP].src == BOARD_IP
                pl = bytes(e[UDP].payload)[:e[UDP].len - 8]          # without the Ethernet padding
                return "udp", e[UDP].dport, e[UDP].sport, pl, idx
            if ICMP in e and e[ICMP].type == 0:
                return "icmp", e[ICMP].seq, None, bytes(e[ICMP].payload), idx

    def close(self):
        try:
            self.s.sendto(b"Q", self.path + ".sim")      # the testbench stops
        except OSError:
            pass
        self.s.close()

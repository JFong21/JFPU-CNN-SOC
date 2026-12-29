"""A PC on the simulated board's cable without root: Ethernet frames over a Unix datagram socket
to the board testbench (tb/net_dpi.c, +net=unix:<path>). It answers the board's ARP requests
and carries the host tool's UDP datagrams (host/gz_send.py's GzClient runs on it unchanged).
It can also lose, repeat and delay datagrams on purpose, both ways.
"""
import os
import random
import socket
import time

from scapy.all import ARP, IP, UDP, Ether, raw

PC_MAC, PC_IP = "02:00:00:00:00:01", "192.168.7.1"
BOARD_MAC, BOARD_IP = "02:4a:46:50:00:0a", "192.168.7.10"


class SimLink:
    def __init__(self, path, sport=40000, dport=5005, drop_tx=0.0, drop_rx=0.0, dup_tx=0.0,
                 seed=1, script=None):
        self.path, self.sport, self.dport = path, sport, dport
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        if os.path.exists(path + ".pc"):
            os.unlink(path + ".pc")
        self.s.bind(path + ".pc")
        self.rnd = random.Random(seed)
        self.drop_tx, self.drop_rx, self.dup_tx = drop_tx, drop_rx, dup_tx
        self.script = script or {}       # {("tx"|"rx", n): "drop"|"dup"}: the n-th datagram
        self.n_tx = self.n_rx = 0
        self.dropped = {"tx": 0, "rx": 0}
        self.held = []                   # a datagram to the board held back (sent late)
        self.stray = []                  # other UDP the board sent (not to our port)

    def _frame(self, payload, dport=None):
        return raw(Ether(src=PC_MAC, dst=BOARD_MAC) / IP(src=PC_IP, dst=BOARD_IP) /
                   UDP(sport=self.sport, dport=dport or self.dport) / payload)

    def _put(self, frame):
        for _ in range(200):
            try:
                self.s.sendto(frame, self.path + ".sim")
                return
            except (FileNotFoundError, ConnectionRefusedError):
                time.sleep(0.05)         # the simulation isn't up yet
        raise RuntimeError("no simulation on " + self.path)

    def send(self, payload, dport=None):
        if dport:                        # to another port: no tricks, not counted
            self._put(self._frame(payload, dport))
            return
        n = self.n_tx
        self.n_tx += 1
        act = self.script.get(("tx", n))
        if act == "drop" or (act is None and self.rnd.random() < self.drop_tx):
            self.dropped["tx"] += 1
            return
        if act == "late":                # goes after the next one
            self.held.append(self._frame(payload))
            return
        self._put(self._frame(payload))
        for f in self.held:
            self._put(f)
        self.held = []
        if act == "dup" or (act is None and self.rnd.random() < self.dup_tx):
            self._put(self._frame(payload))

    def recv(self, timeout):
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
            if ARP in e and e[ARP].op == 1 and e[ARP].pdst == PC_IP:
                self._put(raw(Ether(src=PC_MAC, dst=e.src) /
                              ARP(op=2, hwsrc=PC_MAC, psrc=PC_IP, hwdst=e[ARP].hwsrc, pdst=e[ARP].psrc)))
                continue
            if UDP in e and e[IP].dst == PC_IP:
                if e[UDP].dport != self.sport:
                    self.stray.append(e)
                    continue
                n = self.n_rx
                self.n_rx += 1
                act = self.script.get(("rx", n))
                if act == "drop" or (act is None and self.rnd.random() < self.drop_rx):
                    self.dropped["rx"] += 1
                    continue
                return bytes(e[UDP].payload)[:e[UDP].len - 8]     # (without the Ethernet padding)

    def close(self):
        try:
            self.s.sendto(b"Q", self.path + ".sim")      # the testbench stops
        except OSError:
            pass
        self.s.close()

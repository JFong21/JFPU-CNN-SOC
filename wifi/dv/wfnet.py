"""The cable of the simulated board, without root and without scapy: Ethernet frames over a Unix
datagram socket to the board testbench (netstack-style tb/net_dpi.c, +net=unix:<path>). One host,
the PC at 192.168.7.1: it answers the board's ARP and sends and receives UDP."""
import os
import socket
import struct
import time

BOARD_MAC, BOARD_IP = bytes.fromhex("024a4650000a"), "192.168.7.10"
PC_MAC, PC_IP = bytes.fromhex("020000000001"), "192.168.7.1"


def csum(b):
    if len(b) % 2:
        b += b"\0"
    s = sum(struct.unpack("!%dH" % (len(b) // 2), b))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return ~s & 0xFFFF


def udp_frame(payload, sport, dport, src_ip=PC_IP, dst_ip=BOARD_IP, ident=0):
    sip, dip = socket.inet_aton(src_ip), socket.inet_aton(dst_ip)
    ulen = 8 + len(payload)
    pseudo = sip + dip + struct.pack("!BBH", 0, 17, ulen)
    u = struct.pack("!HHHH", sport, dport, ulen, 0) + payload
    c = csum(pseudo + u) or 0xFFFF
    u = u[:6] + struct.pack("!H", c) + u[8:]
    ip = struct.pack("!BBHHHBBH4s4s", 0x45, 0, 20 + ulen, ident & 0xFFFF, 0x4000, 64, 17, 0, sip, dip)
    ip = ip[:10] + struct.pack("!H", csum(ip)) + ip[12:]
    return BOARD_MAC + PC_MAC + b"\x08\x00" + ip + u


class WfNet:
    def __init__(self, path):
        self.path = path
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        if os.path.exists(path + ".pc"):
            os.unlink(path + ".pc")
        self.s.bind(path + ".pc")
        self.n_sent = 0
        self.n_arp = 0                   # the board's ARP requests
        self.n_arp_reply = 0             # its answers to ours

    def _put(self, frame):
        self.s.settimeout(None)
        for _ in range(400):
            try:
                self.s.sendto(frame, self.path + ".sim")
                self.n_sent += 1
                return
            except (FileNotFoundError, ConnectionRefusedError):
                time.sleep(0.05)
        raise RuntimeError("no simulation on " + self.path)

    def arp_request(self):
        """ask for the board's MAC, as a PC does before its first datagram; the board learns the
        PC's address from it (so it never has to ask back, which would hold up its receive path)"""
        arp = (b"\x00\x01\x08\x00\x06\x04\x00\x01" + PC_MAC + socket.inet_aton(PC_IP) + bytes(6) +
               socket.inet_aton(BOARD_IP))
        self._put(b"\xff" * 6 + PC_MAC + b"\x08\x06" + arp)

    def udp(self, payload, dport, sport=40000):
        self._put(udp_frame(payload, sport, dport, ident=self.n_sent))

    def raw(self, frame):
        self._put(frame)

    def poll(self, timeout):
        """the next UDP datagram from the board: (src ip, dst ip, sport, dport, payload), or None.
        Answers ARP on the way; IP and UDP checksums of the board's frames are checked."""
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
            et = f[12:14]
            if et == b"\x08\x06" and f[20:22] == b"\x00\x02":
                self.n_arp_reply += 1
                continue
            if et == b"\x08\x06" and f[20:22] == b"\x00\x01" and f[38:42] == socket.inet_aton(PC_IP):
                self.n_arp += 1
                arp = (b"\x00\x01\x08\x00\x06\x04\x00\x02" + PC_MAC + socket.inet_aton(PC_IP) + f[22:28] + f[28:32])
                self._put(f[6:12] + PC_MAC + b"\x08\x06" + arp)
                continue
            if et != b"\x08\x00" or f[23] != 17:
                continue
            ihl = (f[14] & 15) * 4
            ip = f[14:14 + ihl]
            assert csum(ip) == 0, "bad IP checksum from the board"
            tot = struct.unpack("!H", ip[2:4])[0]
            u = f[14 + ihl:14 + tot]
            sport, dport, ulen, uc = struct.unpack("!HHHH", u[:8])
            assert ulen == len(u)
            if uc:
                pseudo = ip[12:20] + struct.pack("!BBH", 0, 17, ulen)
                assert csum(pseudo + u) == 0, "bad UDP checksum from the board"
            return socket.inet_ntoa(ip[12:16]), socket.inet_ntoa(ip[16:20]), sport, dport, u[8:]

    def close(self):
        try:
            self.s.sendto(b"Q", self.path + ".sim")      # the testbench stops
        except OSError:
            pass
        self.s.close()

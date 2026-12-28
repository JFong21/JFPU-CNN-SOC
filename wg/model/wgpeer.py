"""A whole WireGuard peer in Python on a real UDP socket, built on wgref.py.

It can play either side: answer a handshake (as the board does) or start one (as the PC does),
then seal and open transport data. The tests use it three ways:

* against wireguard-go over loopback (test_peer_wggo.py), to show the model itself interoperates
  with an unmodified WireGuard implementation before anything is compared with it;
* as the hostile PC in wg/dv/wg_soc_test.py: it sends the simulated board forged, replayed and
  truncated packets that wireguard-go would never send;
* in the RTL block tests, to make and check transport messages.

`board_reply` is what the board's hardware does with a decrypted inner packet (ping and UDP
echo inside the tunnel), so the RTL can be compared with it byte for byte.
"""
import os
import socket
import struct
import time

import wgref as W


# ------------------------------------------------------------------ inner IPv4 packets
def csum(b):
    if len(b) % 2:
        b += b'\0'
    s = sum(struct.unpack('!%dH' % (len(b) // 2), b))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return (~s) & 0xFFFF


def ip4(a):
    return socket.inet_aton(a)


def ipv4(src, dst, proto, payload, ttl=64, ident=0):
    hdr = struct.pack('!BBHHHBBH4s4s', 0x45, 0, 20 + len(payload), ident, 0x4000, ttl, proto, 0,
                      ip4(src), ip4(dst))
    hdr = hdr[:10] + struct.pack('!H', csum(hdr)) + hdr[12:]
    return hdr + payload


def icmp_echo(src, dst, ident, seq, data, reply=False):
    m = struct.pack('!BBHHH', 0 if reply else 8, 0, 0, ident, seq) + data
    m = m[:2] + struct.pack('!H', csum(m)) + m[4:]
    return ipv4(src, dst, 1, m)


def udp(src, dst, sport, dport, data):
    u = struct.pack('!HHHH', sport, dport, 8 + len(data), 0) + data
    ph = ip4(src) + ip4(dst) + struct.pack('!BBH', 0, 17, len(u))
    c = csum(ph + u) or 0xFFFF
    return ipv4(src, dst, 17, u[:6] + struct.pack('!H', c) + u[8:])


def board_reply(pkt, my_ip, allowed_net, allowed_mask, echo_port=7):
    """What wg_engine does with a decrypted inner packet (padding included): the reply packet
    (unpadded), 'cpu' if it goes to the firmware, or None if it is dropped."""
    if len(pkt) == 0:
        return None                                   # keepalive
    if len(pkt) < 20 or pkt[0] >> 4 != 4:
        return None
    src, dst = struct.unpack_from('!II', pkt, 12)     # (at 12-19 with or without IP options)
    if dst != my_ip or (src & allowed_mask) != allowed_net:
        return None
    if pkt[0] != 0x45:                                # IP options: the firmware's business
        return 'cpu'
    tot = struct.unpack_from('!H', pkt, 2)[0]
    if tot < 20 or tot > len(pkt) or csum(pkt[:20]) != 0:
        return None
    if struct.unpack_from('!H', pkt, 6)[0] & 0x3FFF:  # a fragment: the firmware's business
        return 'cpu'
    proto, body = pkt[9], bytearray(pkt[20:tot])
    hdr = bytearray(pkt[:20])
    hdr[12:16], hdr[16:20] = pkt[16:20], pkt[12:16]
    hdr[8] = 64
    hdr[10:12] = b'\0\0'
    hdr[10:12] = struct.pack('!H', csum(bytes(hdr)))
    if proto == 1 and len(body) >= 8 and body[0] == 8 and body[1] == 0:
        body[0] = 0
        c = struct.unpack_from('!H', body, 2)[0] + 0x0800      # RFC 1624 incremental update
        c = (c & 0xFFFF) + (c >> 16)
        body[2:4] = struct.pack('!H', c & 0xFFFF)
        return bytes(hdr) + bytes(body)
    if proto == 17 and len(body) >= 8 and struct.unpack_from('!H', body, 2)[0] == echo_port:
        body[0:2], body[2:4] = body[2:4], body[0:2]
        return bytes(hdr) + bytes(body)
    return 'cpu'


# ------------------------------------------------------------------ the peer
class Keypair:
    def __init__(self, local, remote, send, recv, initiator):
        self.local, self.remote, self.send, self.recv = local, remote, send, recv
        self.initiator = initiator
        self.send_ctr = 0
        self.win = W.ReplayWindow(2048)
        self.born = time.monotonic()
        self.confirmed = initiator


class Peer:
    def __init__(self, s_priv, peer_pub, bind=('0.0.0.0', 0), endpoint=None, psk=b'\0' * 32):
        self.s_priv, self.s_pub = s_priv, W.x25519_pub(s_priv)
        self.peer_pub, self.psk = peer_pub, psk
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(bind)
        self.endpoint = endpoint
        self.cur = self.prev = self.next = None
        self.hs = None
        self.last_ts = b''
        self.rand = os.urandom

    def close(self):
        self.sock.close()

    # ---- raw socket helpers
    def send_raw(self, b, to=None):
        self.sock.sendto(b, to or self.endpoint)

    def recv_raw(self, timeout):
        self.sock.settimeout(timeout)
        try:
            b, addr = self.sock.recvfrom(4096)
        except socket.timeout:
            return None, None
        return b, addr

    # ---- handshake
    def initiation(self, ts=None, e_priv=None, idx=None):
        self.hs = W.Handshake(self.s_priv, self.s_pub, self.peer_pub, self.psk)
        idx = idx if idx is not None else struct.unpack('<I', self.rand(4))[0]
        return W.create_initiation(self.hs, idx, e_priv or self.rand(32), ts or W.tai64n())

    def initiate(self, timeout=10.0, ts=None):
        """Send an initiation, wait for the response; the new keypair becomes current."""
        self.send_raw(self.initiation(ts))
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            b, addr = self.recv_raw(t_end - time.monotonic())
            if b is None:
                break
            if b[:1] == b'\x02':
                r = W.consume_response(self.hs, b)
                if r:
                    idx, ts_, tr = r
                    self._rotate(Keypair(self.hs.sender, idx, ts_, tr, True))
                    self.endpoint = addr
                    return True
        return False

    def respond(self, msg, addr):
        """Answer an initiation (as the board does). True if it was accepted."""
        st = W.consume_initiation(self.s_priv, self.s_pub, msg)
        if not st or st['peer_pub'] != self.peer_pub or st['timestamp'] <= self.last_ts:
            return False
        self.last_ts = st['timestamp']
        idx = struct.unpack('<I', self.rand(4))[0]
        m2, ts_, tr = W.create_response(st, self.s_priv, idx, self.rand(32), self.psk)
        self.next = Keypair(idx, st['sender'], ts_, tr, False)
        self.endpoint = addr
        self.send_raw(m2, addr)
        return True

    def _rotate(self, kp):
        self.prev, self.cur, self.next = self.cur, kp, None

    # ---- transport
    def seal(self, packet, kp=None):
        kp = kp or self.cur
        m = W.data_message(kp.remote, kp.send_ctr, kp.send, packet)
        kp.send_ctr += 1
        return m

    def send(self, packet):
        self.send_raw(self.seal(packet))

    def open(self, msg):
        """(keypair, padded plaintext) or None: tag, replay window, key confirmation."""
        if len(msg) < W.DATA_MIN or msg[:4] != b'\x04\0\0\0':
            return None
        idx = struct.unpack_from('<I', msg, 4)[0]
        for kp in (self.cur, self.prev, self.next):
            if kp and kp.local == idx:
                break
        else:
            return None
        ctr = struct.unpack_from('<Q', msg, 8)[0]
        if not kp.win.check(ctr):
            return None
        r = W.open_data(msg, kp.recv)
        if r is None:
            return None
        kp.win.update(ctr)
        if kp is self.next:
            self._rotate(kp)
        return kp, r[2]

    def serve(self, until, on_packet):
        """Answer handshakes and hand each decrypted packet to on_packet(pkt, peer) until the
        time.monotonic() deadline."""
        while time.monotonic() < until:
            b, addr = self.recv_raw(max(0.01, until - time.monotonic()))
            if b is None:
                continue
            if b[:1] == b'\x01':
                self.respond(b, addr)
            elif b[:1] == b'\x04':
                r = self.open(b)
                if r:
                    self.endpoint = addr
                    on_packet(r[1], self)

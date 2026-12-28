"""WireGuard in plain Python: the reference the RTL and the firmware are checked against.

Two layers:

* The primitives written out by hand, the way the hardware computes them: the ChaCha20 block
  function (RFC 8439 2.3), Poly1305 (2.5) in 26-bit limbs like poly1305_core.sv, the
  ChaCha20-Poly1305 AEAD (2.8), X25519 (RFC 7748 5) as the same Montgomery ladder x25519_core.sv
  steps through, BLAKE2s (RFC 7693), HMAC and WireGuard's KDF. test_vectors.py checks each one
  against the RFCs' own test vectors and against independent libraries (`cryptography`, hashlib).

* The protocol (the WireGuard paper, "Protocol & Cryptography"): Noise_IKpsk2 handshake messages
  (initiation, response), mac1, transport data messages, the replay window, the timers'
  constants. `Peer` is a whole WireGuard peer in Python that talks to wireguard-go and to the
  simulated board over a real UDP socket (wg/dv/wg_peer.py).

Nothing here is constant time or careful with secrets: it is a model, not a VPN.
"""
import hashlib
import hmac as _hmac
import struct
import time

MASK32 = 0xFFFF_FFFF

# ------------------------------------------------------------------ ChaCha20 (RFC 8439 2.1-2.4)


def rotl32(v, c):
    return ((v << c) & MASK32) | (v >> (32 - c))


def quarter_round(s, a, b, c, d):
    s[a] = (s[a] + s[b]) & MASK32; s[d] = rotl32(s[d] ^ s[a], 16)
    s[c] = (s[c] + s[d]) & MASK32; s[b] = rotl32(s[b] ^ s[c], 12)
    s[a] = (s[a] + s[b]) & MASK32; s[d] = rotl32(s[d] ^ s[a], 8)
    s[c] = (s[c] + s[d]) & MASK32; s[b] = rotl32(s[b] ^ s[c], 7)


SIGMA = (0x61707865, 0x3320646E, 0x79622D32, 0x6B206574)   # "expand 32-byte k"


def chacha20_init(key, counter, nonce):
    """The 16-word starting state: constants, key, 32-bit block counter, 96-bit nonce."""
    assert len(key) == 32 and len(nonce) == 12
    return (list(SIGMA) + list(struct.unpack('<8I', key)) + [counter & MASK32]
            + list(struct.unpack('<3I', nonce)))


def chacha20_rounds(s):
    """20 rounds (10 double rounds: a column round then a diagonal round), in place."""
    for _ in range(10):
        quarter_round(s, 0, 4, 8, 12); quarter_round(s, 1, 5, 9, 13)
        quarter_round(s, 2, 6, 10, 14); quarter_round(s, 3, 7, 11, 15)
        quarter_round(s, 0, 5, 10, 15); quarter_round(s, 1, 6, 11, 12)
        quarter_round(s, 2, 7, 8, 13); quarter_round(s, 3, 4, 9, 14)


def chacha20_block(key, counter, nonce):
    """64 bytes of keystream (RFC 8439 2.3)."""
    init = chacha20_init(key, counter, nonce)
    s = list(init)
    chacha20_rounds(s)
    return struct.pack('<16I', *[(x + y) & MASK32 for x, y in zip(s, init)])


def chacha20_xor(key, counter, nonce, data):
    """Encrypt or decrypt (RFC 8439 2.4): XOR with blocks counter, counter + 1, ..."""
    out = bytearray()
    for i in range(0, len(data), 64):
        ks = chacha20_block(key, counter + i // 64, nonce)
        out += bytes(a ^ b for a, b in zip(data[i:i + 64], ks))
    return bytes(out)


def hchacha20(key, nonce16):
    """HChaCha20 (draft-irtf-cfrg-xchacha 2.2): for XChaCha20-Poly1305 in cookie replies."""
    s = list(SIGMA) + list(struct.unpack('<8I', key)) + list(struct.unpack('<4I', nonce16))
    chacha20_rounds(s)
    return struct.pack('<8I', *(s[0:4] + s[12:16]))

# ------------------------------------------------------------------ Poly1305 (RFC 8439 2.5)


P1305 = (1 << 130) - 5


def poly1305_clamp(r):
    return r & 0x0FFFFFFC_0FFFFFFC_0FFFFFFC_0FFFFFFF


def poly1305_mac(key, msg):
    """Poly1305 with big integers: the definition."""
    r = poly1305_clamp(int.from_bytes(key[:16], 'little'))
    s = int.from_bytes(key[16:], 'little')
    acc = 0
    for i in range(0, len(msg), 16):
        blk = msg[i:i + 16]
        n = int.from_bytes(blk + b'\x01', 'little')
        acc = (acc + n) * r % P1305
    return ((acc + s) & ((1 << 128) - 1)).to_bytes(16, 'little')


def limbs26(v, n=5):
    return [(v >> (26 * i)) & 0x3FFFFFF for i in range(n)]


class Poly1305Limbs:
    """Poly1305 the way poly1305_core.sv computes it: h and r in five 26-bit limbs, each block
    h = (h + m) * r with 25 limb products (r's upper limbs pre-multiplied by 5 for the wrap past
    2^130), then a carry pass that leaves h only partly reduced, and the full reduction at the
    end. `trace` collects h after each block, for comparison with the RTL."""

    def __init__(self, key):
        self.r = limbs26(poly1305_clamp(int.from_bytes(key[:16], 'little')))
        self.s = int.from_bytes(key[16:], 'little')
        self.h = [0] * 5
        self.trace = []

    def block(self, blk16, last_len=16):
        """One block: last_len bytes of message (1..16) and the 2^(8 len) bit above them."""
        m = int.from_bytes(blk16[:last_len], 'little') | (1 << (8 * last_len))
        mm = limbs26(m)
        mm[4] |= (m >> 130) << 26          # never: m < 2^129
        h = [self.h[i] + mm[i] for i in range(5)]
        r = self.r
        s = [0] + [5 * x for x in r[1:]]
        d = [0] * 5
        for i in range(5):
            for j in range(5):
                # h_j * r_(i-j): wraps (i < j) bring the factor 5 (2^130 = 5 mod p)
                k = i - j
                d[i] += h[j] * (r[k] if k >= 0 else s[k + 5])
        c = 0
        for i in range(5):
            d[i] += c
            c = d[i] >> 26
            d[i] &= 0x3FFFFFF
        d[0] += c * 5
        c = d[0] >> 26
        d[0] &= 0x3FFFFFF
        d[1] += c
        self.h = d
        self.trace.append(sum(v << (26 * i) for i, v in enumerate(d)))

    def finish(self):
        h = sum(v << (26 * i) for i, v in enumerate(self.h)) % P1305
        return ((h + self.s) & ((1 << 128) - 1)).to_bytes(16, 'little')


def poly1305_limbs(key, msg):
    p = Poly1305Limbs(key)
    for i in range(0, len(msg), 16):
        blk = msg[i:i + 16]
        p.block(blk.ljust(16, b'\0'), len(blk))
    return p.finish()

# ------------------------------------------------------------------ AEAD (RFC 8439 2.8)


def pad16(b):
    return b'\0' * (-len(b) % 16)


def aead_mac_data(aad, ct):
    return aad + pad16(aad) + ct + pad16(ct) + struct.pack('<QQ', len(aad), len(ct))


def aead_encrypt(key, nonce, pt, aad=b''):
    otk = chacha20_block(key, 0, nonce)[:32]
    ct = chacha20_xor(key, 1, nonce, pt)
    return ct + poly1305_mac(otk, aead_mac_data(aad, ct))


def aead_decrypt(key, nonce, ct_tag, aad=b''):
    """The plaintext, or None if the tag is wrong (or the input is shorter than a tag)."""
    if len(ct_tag) < 16:
        return None
    ct, tag = ct_tag[:-16], ct_tag[-16:]
    otk = chacha20_block(key, 0, nonce)[:32]
    if not _hmac.compare_digest(poly1305_mac(otk, aead_mac_data(aad, ct)), tag):
        return None
    return chacha20_xor(key, 1, nonce, ct)


def wg_nonce(counter):
    """WireGuard's 96-bit nonce: 32 zero bits, then the 64-bit counter little-endian."""
    return b'\0' * 4 + struct.pack('<Q', counter)


def xaead_decrypt(key, nonce24, ct_tag, aad=b''):
    """XChaCha20-Poly1305 (cookie replies)."""
    return aead_decrypt(hchacha20(key, nonce24[:16]), b'\0' * 4 + nonce24[16:], ct_tag, aad)


def xaead_encrypt(key, nonce24, pt, aad=b''):
    return aead_encrypt(hchacha20(key, nonce24[:16]), b'\0' * 4 + nonce24[16:], pt, aad)

# ------------------------------------------------------------------ X25519 (RFC 7748 5)


P25519 = (1 << 255) - 19
A24 = 121665


def x25519_clamp(k):
    k = bytearray(k)
    k[0] &= 248
    k[31] &= 127
    k[31] |= 64
    return int.from_bytes(k, 'little')


def x25519(k, u, steps=None):
    """X25519(k, u): clamp k, mask u's top bit, Montgomery ladder over 255 bits (RFC 7748 5),
    then x_2 / z_2 by Fermat (z^(p-2)). Constant sequence of operations like the RTL; `steps`,
    if given, collects (x2, z2, x3, z3) after each ladder step."""
    kk = x25519_clamp(k)
    x1 = int.from_bytes(u, 'little') & ((1 << 255) - 1)
    x1 %= P25519
    x2, z2, x3, z3 = 1, 0, x1, 1
    swap = 0
    for t in range(254, -1, -1):
        kt = (kk >> t) & 1
        swap ^= kt
        if swap:
            x2, x3 = x3, x2
            z2, z3 = z3, z2
        swap = kt
        a = (x2 + z2) % P25519
        aa = a * a % P25519
        b = (x2 - z2) % P25519
        bb = b * b % P25519
        e = (aa - bb) % P25519
        c = (x3 + z3) % P25519
        d = (x3 - z3) % P25519
        da = d * a % P25519
        cb = c * b % P25519
        x3 = (da + cb) ** 2 % P25519
        z3 = x1 * (da - cb) ** 2 % P25519
        x2 = aa * bb % P25519
        z2 = e * (aa + A24 * e) % P25519
        if steps is not None:
            steps.append((x2, z2, x3, z3))
    if swap:
        x2, x3 = x3, x2
        z2, z3 = z3, z2
    return (x2 * pow(z2, P25519 - 2, P25519) % P25519).to_bytes(32, 'little')


X25519_BASE = (9).to_bytes(32, 'little')


def x25519_pub(priv):
    return x25519(priv, X25519_BASE)

# ------------------------------------------------------------------ BLAKE2s (RFC 7693)


B2S_IV = (0x6A09E667, 0xBB67AE85, 0x3C6EF372, 0xA54FF53A,
          0x510E527F, 0x9B05688C, 0x1F83D9AB, 0x5BE0CD19)
B2S_SIGMA = (
    (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15),
    (14, 10, 4, 8, 9, 15, 13, 6, 1, 12, 0, 2, 11, 7, 5, 3),
    (11, 8, 12, 0, 5, 2, 15, 13, 10, 14, 3, 6, 7, 1, 9, 4),
    (7, 9, 3, 1, 13, 12, 11, 14, 2, 6, 5, 10, 4, 0, 15, 8),
    (9, 0, 5, 7, 2, 4, 10, 15, 14, 1, 11, 12, 6, 8, 3, 13),
    (2, 12, 6, 10, 0, 11, 8, 3, 4, 13, 7, 5, 15, 14, 1, 9),
    (12, 5, 1, 15, 14, 13, 4, 10, 0, 7, 6, 3, 9, 2, 8, 11),
    (13, 11, 7, 14, 12, 1, 3, 9, 5, 0, 15, 4, 8, 6, 2, 10),
    (6, 15, 14, 9, 11, 3, 0, 8, 12, 2, 13, 7, 1, 4, 10, 5),
    (10, 2, 8, 4, 7, 6, 1, 5, 15, 11, 9, 14, 3, 12, 13, 0))


def rotr32(v, c):
    return (v >> c) | ((v << (32 - c)) & MASK32)


def _b2s_compress(h, block, t, last):
    m = struct.unpack('<16I', block)
    v = list(h) + list(B2S_IV)
    v[12] ^= t & MASK32
    v[13] ^= t >> 32
    if last:
        v[14] ^= MASK32

    def g(a, b, c, d, x, y):
        v[a] = (v[a] + v[b] + x) & MASK32; v[d] = rotr32(v[d] ^ v[a], 16)
        v[c] = (v[c] + v[d]) & MASK32;     v[b] = rotr32(v[b] ^ v[c], 12)
        v[a] = (v[a] + v[b] + y) & MASK32; v[d] = rotr32(v[d] ^ v[a], 8)
        v[c] = (v[c] + v[d]) & MASK32;     v[b] = rotr32(v[b] ^ v[c], 7)
    for r in range(10):
        s = B2S_SIGMA[r]
        g(0, 4, 8, 12, m[s[0]], m[s[1]]); g(1, 5, 9, 13, m[s[2]], m[s[3]])
        g(2, 6, 10, 14, m[s[4]], m[s[5]]); g(3, 7, 11, 15, m[s[6]], m[s[7]])
        g(0, 5, 10, 15, m[s[8]], m[s[9]]); g(1, 6, 11, 12, m[s[10]], m[s[11]])
        g(2, 7, 8, 13, m[s[12]], m[s[13]]); g(3, 4, 9, 14, m[s[14]], m[s[15]])
    return [h[i] ^ v[i] ^ v[i + 8] for i in range(8)]


def blake2s(data, outlen=32, key=b''):
    h = list(B2S_IV)
    h[0] ^= 0x01010000 ^ (len(key) << 8) ^ outlen
    buf = (key.ljust(64, b'\0') if key else b'') + data
    t = 0
    if not buf:
        buf = b'\0' * 64
        return struct.pack('<8I', *_b2s_compress(h, buf, 0, True))[:outlen]
    nblk = (len(buf) + 63) // 64
    for i in range(nblk):
        blk = buf[64 * i:64 * i + 64]
        t += len(blk)
        h = _b2s_compress(h, blk.ljust(64, b'\0'), t, i == nblk - 1)
    return struct.pack('<8I', *h)[:outlen]

# ------------------------------------------------------------------ WireGuard's hash, MAC, HMAC, KDF


def HASH(b):
    return blake2s(b)


def MAC(key, b):
    """Keyed BLAKE2s with a 16-byte output (mac1, mac2, cookies)."""
    return blake2s(b, 16, key)


def HMAC(key, b):
    """HMAC (RFC 2104) on BLAKE2s-256, block 64 bytes."""
    k = key.ljust(64, b'\0')
    inner = HASH(bytes(x ^ 0x36 for x in k) + b)
    return HASH(bytes(x ^ 0x5C for x in k) + inner)


def KDF(n, key, inp):
    t0 = HMAC(key, inp)
    out, prev = [], b''
    for i in range(1, n + 1):
        prev = HMAC(t0, prev + bytes([i]))
        out.append(prev)
    return out

# ------------------------------------------------------------------ the protocol


CONSTRUCTION = b'Noise_IKpsk2_25519_ChaChaPoly_BLAKE2s'
IDENTIFIER = b'WireGuard v1 zx2c4 Jason@zx2c4.com'
LABEL_MAC1 = b'mac1----'
LABEL_COOKIE = b'cookie--'
MSG_INIT, MSG_RESP, MSG_COOKIE, MSG_DATA = 1, 2, 3, 4
INIT_LEN, RESP_LEN, COOKIE_LEN, DATA_MIN = 148, 92, 64, 32

REKEY_AFTER_MESSAGES = 1 << 60
REJECT_AFTER_MESSAGES = (1 << 64) - (1 << 13) - 1
REKEY_AFTER_TIME = 120
REJECT_AFTER_TIME = 180
REKEY_ATTEMPT_TIME = 90
REKEY_TIMEOUT = 5
KEEPALIVE_TIMEOUT = 10

C0 = HASH(CONSTRUCTION)
H0 = HASH(C0 + IDENTIFIER)


def tai64n(t=None):
    t = time.time() if t is None else t
    sec = int(t)
    return struct.pack('>QI', (1 << 62) + 10 + sec, int((t - sec) * 1e9))


def mac1_key(spub):
    return HASH(LABEL_MAC1 + spub)


def add_macs(msg_wo_macs, peer_spub, cookie=None):
    m1 = MAC(mac1_key(peer_spub), msg_wo_macs)
    m2 = MAC(cookie, msg_wo_macs + m1) if cookie else b'\0' * 16
    return msg_wo_macs + m1 + m2


def check_mac1(msg, my_spub):
    return _hmac.compare_digest(MAC(mac1_key(my_spub), msg[:-32]), msg[-32:-16])


class Handshake:
    """One Noise_IKpsk2 handshake's state (chaining key C, hash H, ephemeral)."""

    def __init__(self, s_priv, s_pub, peer_pub, psk=b'\0' * 32):
        self.s_priv, self.s_pub, self.peer_pub, self.psk = s_priv, s_pub, peer_pub, psk


def create_initiation(hs, sender_idx, e_priv, timestamp, cookie=None):
    """Initiator side: message 1 (148 bytes). Leaves hs.c, hs.h, hs.e_priv for the response."""
    c, h = C0, HASH(H0 + hs.peer_pub)
    e_pub = x25519_pub(e_priv)
    c = KDF(1, c, e_pub)[0]
    h = HASH(h + e_pub)
    c, k = KDF(2, c, x25519(e_priv, hs.peer_pub))
    enc_static = aead_encrypt(k, wg_nonce(0), hs.s_pub, h)
    h = HASH(h + enc_static)
    c, k = KDF(2, c, x25519(hs.s_priv, hs.peer_pub))
    enc_ts = aead_encrypt(k, wg_nonce(0), timestamp, h)
    h = HASH(h + enc_ts)
    hs.c, hs.h, hs.e_priv, hs.e_pub, hs.sender = c, h, e_priv, e_pub, sender_idx
    body = struct.pack('<I I', MSG_INIT, sender_idx) + e_pub + enc_static + enc_ts
    return add_macs(body, hs.peer_pub, cookie)


def consume_initiation(s_priv, s_pub, msg):
    """Responder side: (initiator static, timestamp, state) or None if anything fails."""
    if len(msg) != INIT_LEN or msg[0:4] != b'\x01\0\0\0' or not check_mac1(msg, s_pub):
        return None
    sender = struct.unpack_from('<I', msg, 4)[0]
    e_pub, enc_static, enc_ts = msg[8:40], msg[40:88], msg[88:116]
    c, h = C0, HASH(H0 + s_pub)
    c = KDF(1, c, e_pub)[0]
    h = HASH(h + e_pub)
    c, k = KDF(2, c, x25519(s_priv, e_pub))
    peer_pub = aead_decrypt(k, wg_nonce(0), enc_static, h)
    if peer_pub is None:
        return None
    h = HASH(h + enc_static)
    c, k = KDF(2, c, x25519(s_priv, peer_pub))
    ts = aead_decrypt(k, wg_nonce(0), enc_ts, h)
    if ts is None:
        return None
    h = HASH(h + enc_ts)
    return dict(peer_pub=peer_pub, timestamp=ts, c=c, h=h, e_pub_i=e_pub, sender=sender)


def create_response(st, s_priv, sender_idx, e_priv, psk=b'\0' * 32, cookie=None):
    """Responder side: message 2 (92 bytes) and the transport keys (send, recv)."""
    c, h = st['c'], st['h']
    e_pub = x25519_pub(e_priv)
    c = KDF(1, c, e_pub)[0]
    h = HASH(h + e_pub)
    c = KDF(1, c, x25519(e_priv, st['e_pub_i']))[0]
    c = KDF(1, c, x25519(e_priv, st['peer_pub']))[0]
    c, tau, k = KDF(3, c, psk)
    h = HASH(h + tau)
    enc_nothing = aead_encrypt(k, wg_nonce(0), b'', h)
    body = struct.pack('<III', MSG_RESP, sender_idx, st['sender']) + e_pub + enc_nothing
    t_recv, t_send = KDF(2, c, b'')          # the initiator's (send, recv) = our (recv, send)
    return add_macs(body, st['peer_pub'], cookie), t_send, t_recv


def consume_response(hs, msg):
    """Initiator side: (peer's sender index, send key, recv key) or None."""
    if len(msg) != RESP_LEN or msg[0:4] != b'\x02\0\0\0' or not check_mac1(msg, hs.s_pub):
        return None
    sender, receiver = struct.unpack_from('<II', msg, 4)
    if receiver != hs.sender:
        return None
    e_pub, enc_nothing = msg[12:44], msg[44:60]
    c, h = hs.c, hs.h
    c = KDF(1, c, e_pub)[0]
    h = HASH(h + e_pub)
    c = KDF(1, c, x25519(hs.e_priv, e_pub))[0]
    c = KDF(1, c, x25519(hs.s_priv, e_pub))[0]
    c, tau, k = KDF(3, c, hs.psk)
    h = HASH(h + tau)
    if aead_decrypt(k, wg_nonce(0), enc_nothing, h) is None:
        return None
    t_send, t_recv = KDF(2, c, b'')
    return sender, t_send, t_recv


def data_message(receiver_idx, counter, key, packet):
    """Transport data message: header, then the packet padded to 16 and sealed."""
    pt = packet + pad16(packet)
    return (struct.pack('<IIQ', MSG_DATA, receiver_idx, counter)
            + aead_encrypt(key, wg_nonce(counter), pt))


def open_data(msg, key):
    """(receiver index, counter, padded plaintext) or None."""
    if len(msg) < DATA_MIN or msg[0:4] != b'\x04\0\0\0':
        return None
    idx, ctr = struct.unpack_from('<IQ', msg, 4)
    pt = aead_decrypt(key, wg_nonce(ctr), msg[16:])
    return None if pt is None else (idx, ctr, pt)


class ReplayWindow:
    """Sliding window (RFC 6479 style, as wg_replay.sv): `top` is the highest counter
    accepted, bit i of `bits` marks top - i as seen. WIN counters back are accepted once."""

    def __init__(self, win=128):
        self.win, self.top, self.bits, self.any = win, 0, 0, False

    def check(self, ctr):
        if ctr >= REJECT_AFTER_MESSAGES:
            return False
        if not self.any or ctr > self.top:
            return True
        off = self.top - ctr
        return off < self.win and not (self.bits >> off) & 1

    def update(self, ctr):
        """After the tag checked: accept ctr (call check first)."""
        if not self.any:
            self.top, self.bits, self.any = ctr, 1, True
        elif ctr > self.top:
            sh = ctr - self.top
            self.bits = ((self.bits << sh) | 1) & ((1 << self.win) - 1) if sh < self.win else 1
            self.top = ctr
        else:
            self.bits |= 1 << (self.top - ctr)

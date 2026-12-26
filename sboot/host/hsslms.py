"""LMS and HSS hash-based signatures (RFC 8554; NIST SP 800-208), in plain Python.

This is the PC side of secure boot (guide 49): key generation, signing and a reference verifier.
The boot ROM (fw/sboot.c) has its own verifier in C; both are checked against the RFC's test cases
and NIST's ACVP vectors (sboot/host/test_vectors.py).

Supported: LMS_SHA256_M32_H5..H25 and LMOTS_SHA256_N32_W1..W8 (RFC 8554), and the SHA-256/192
types LMS_SHA256_M24_* / LMOTS_SHA256_N24_* of SP 800-208 (the ACVP sample vectors use those; the
boot ROM doesn't). HSS with 1 to 8 levels.

Private keys are generated from a SEED and an identifier I as RFC 8554 Appendix A describes
(x_q[i] = H(I || u32str(q) || u16str(i) || u8str(0xff) || SEED)). How an HSS key derives the
SEED and I of its lower-level trees is up to each implementation; ours is in HssKey.child().

LMS is a *stateful* scheme: every signature uses up one leaf (one-time key) of a tree, and signing
two different messages with the same leaf lets anyone forge signatures. HssKey keeps the next
unused leaf; sbsign.py stores it beside the key and refuses to go backwards.
"""
import hashlib
import struct

D_PBLC, D_MESG, D_LEAF, D_INTR = 0x8080, 0x8181, 0x8282, 0x8383


def u32(x):
    return struct.pack(">I", x)


def u16(x):
    return struct.pack(">H", x)


def u8(x):
    return bytes([x])


class LmotsType:
    """An LMOTS parameter set: n (hash bytes), w (Winternitz width), p (chains), ls (checksum shift)."""
    def __init__(self, code, n, w):
        self.code, self.n, self.w = code, n, w
        u = (8 * n + w - 1) // w
        v = (((((1 << w) - 1) * u).bit_length() - 1) + 1 + w - 1) // w
        self.p, self.ls = u + v, 16 - v * w
        self.u = u

    def H(self, data):
        return hashlib.sha256(data).digest()[:self.n]

    @property
    def sig_len(self):
        return 4 + self.n * (self.p + 1)


class LmsType:
    def __init__(self, code, m, h):
        self.code, self.m, self.h = code, m, h


LMOTS = {t.code: t for t in [LmotsType(1, 32, 1), LmotsType(2, 32, 2), LmotsType(3, 32, 4), LmotsType(4, 32, 8),
                             LmotsType(5, 24, 1), LmotsType(6, 24, 2), LmotsType(7, 24, 4), LmotsType(8, 24, 8)]}
LMS = {t.code: t for t in [LmsType(5 + i, 32, 5 * (i + 1)) for i in range(5)] +
                          [LmsType(10 + i, 24, 5 * (i + 1)) for i in range(5)]}
NAMES = {**{c: "LMS_SHA256_M%d_H%d" % (t.m, t.h) for c, t in LMS.items()},
         **{1000 + c: "LMOTS_SHA256_N%d_W%d" % (t.n, t.w) for c, t in LMOTS.items()}}


def lms_by_name(name):
    for c, t in LMS.items():
        if NAMES[c] == name:
            return t
    raise KeyError(name)


def lmots_by_name(name):
    for c, t in LMOTS.items():
        if NAMES[1000 + c] == name:
            return t
    raise KeyError(name)


def coef(S, i, w):
    return ((1 << w) - 1) & (S[(i * w) // 8] >> (8 - (w * (i % (8 // w)) + w)))


def cksm(ots, S):
    s = 0
    for i in range(ots.n * 8 // ots.w):
        s += (1 << ots.w) - 1 - coef(S, i, ots.w)
    return u16((s << ots.ls) & 0xFFFF)


def digits(ots, Q):
    QC = Q + cksm(ots, Q)
    return [coef(QC, i, ots.w) for i in range(ots.p)]


# ---- LMOTS ----------------------------------------------------------------------------------
def lmots_x(ots, I, q, seed):
    return [ots.H(I + u32(q) + u16(i) + u8(0xFF) + seed) for i in range(ots.p)]


def chain(ots, I, q, i, tmp, start, stop):
    """tmp hashed for j = start .. stop-1: one Winternitz chain (RFC 8554 4.4 / 4.6)."""
    pre = I + u32(q) + u16(i)
    for j in range(start, stop):
        tmp = ots.H(pre + u8(j) + tmp)
    return tmp


def lmots_pub(ots, I, q, seed):
    top = (1 << ots.w) - 1
    ys = [chain(ots, I, q, i, x, 0, top) for i, x in enumerate(lmots_x(ots, I, q, seed))]
    return ots.H(I + u32(q) + u16(D_PBLC) + b"".join(ys))


def lmots_sign(ots, I, q, seed, msg, C):
    Q = ots.H(I + u32(q) + u16(D_MESG) + C + msg)
    xs = lmots_x(ots, I, q, seed)
    ys = [chain(ots, I, q, i, xs[i], 0, a) for i, a in enumerate(digits(ots, Q))]
    return u32(ots.code) + C + b"".join(ys)


def lmots_candidate(ots_code, I, q, sig, msg):
    """Algorithm 4b: the public key this signature implies, or None if it is malformed."""
    if len(sig) < 4 or struct.unpack(">I", sig[:4])[0] != ots_code:
        return None
    ots = LMOTS[ots_code]
    if len(sig) != ots.sig_len:
        return None
    n = ots.n
    C, ys = sig[4:4 + n], [sig[4 + n * (i + 1):4 + n * (i + 2)] for i in range(ots.p)]
    Q = ots.H(I + u32(q) + u16(D_MESG) + C + msg)
    top = (1 << ots.w) - 1
    zs = [chain(ots, I, q, i, ys[i], a, top) for i, a in enumerate(digits(ots, Q))]
    return ots.H(I + u32(q) + u16(D_PBLC) + b"".join(zs))


def lmots_message_digest(ots_code, I, q, C, msg):
    return LMOTS[ots_code].H(I + u32(q) + u16(D_MESG) + C + msg)


# ---- LMS ------------------------------------------------------------------------------------
class LmsKey:
    """One LMS tree: all 2^h one-time public keys hashed into a Merkle tree (RFC 8554 5)."""
    def __init__(self, lms, ots, I, seed):
        assert lms.m == ots.n and len(I) == 16 and len(seed) == ots.n
        self.lms, self.ots, self.I, self.seed = lms, ots, I, seed
        n_leaves = 1 << lms.h
        H = ots.H
        T = [b""] * (2 * n_leaves)
        for q in range(n_leaves):
            r = n_leaves + q
            T[r] = H(I + u32(r) + u16(D_LEAF) + lmots_pub(ots, I, q, seed))
        for r in range(n_leaves - 1, 0, -1):
            T[r] = H(I + u32(r) + u16(D_INTR) + T[2 * r] + T[2 * r + 1])
        self.T = T

    @property
    def pub(self):
        return u32(self.lms.code) + u32(self.ots.code) + self.I + self.T[1]

    def sign(self, q, msg, C=None):
        if not 0 <= q < (1 << self.lms.h):
            raise ValueError("LMS key exhausted: leaf %d of %d" % (q, 1 << self.lms.h))
        if C is None:   # deterministic randomizer, so a re-run makes the same signature
            C = self.ots.H(self.I + u32(q) + u16(0xFFFD) + u8(0xFF) + self.seed)
        path, r = [], (1 << self.lms.h) + q
        while r > 1:
            path.append(self.T[r ^ 1])
            r //= 2
        return (u32(q) + lmots_sign(self.ots, self.I, q, self.seed, msg, C) + u32(self.lms.code)
                + b"".join(path))


def lms_sig_len(sig, off=0):
    """Length of the LMS signature starting at sig[off], from its type fields, or None."""
    if len(sig) < off + 8:
        return None
    ots_code = struct.unpack(">I", sig[off + 4:off + 8])[0]
    if ots_code not in LMOTS:
        return None
    ots = LMOTS[ots_code]
    t = off + 4 + ots.sig_len
    if len(sig) < t + 4:
        return None
    lms_code = struct.unpack(">I", sig[t:t + 4])[0]
    if lms_code not in LMS:
        return None
    return 4 + ots.sig_len + 4 + LMS[lms_code].m * LMS[lms_code].h


def lms_verify(pub, msg, sig):
    """Algorithm 6 (with 6a): True if sig is a valid LMS signature on msg under pub."""
    if len(pub) < 8:
        return False
    lms_code, ots_code = struct.unpack(">II", pub[:8])
    if lms_code not in LMS or ots_code not in LMOTS:
        return False
    lms, ots = LMS[lms_code], LMOTS[ots_code]
    if len(pub) != 24 + lms.m:
        return False
    I, T1 = pub[8:24], pub[24:]
    if lms_sig_len(sig) != len(sig) or len(sig) < 8:
        return False
    q = struct.unpack(">I", sig[:4])[0]
    ots_sig = sig[4:4 + ots.sig_len]
    if struct.unpack(">I", ots_sig[:4])[0] != ots_code:
        return False
    t = 4 + ots.sig_len
    if struct.unpack(">I", sig[t:t + 4])[0] != lms_code:
        return False
    if q >= (1 << lms.h):
        return False
    path = [sig[t + 4 + lms.m * i:t + 4 + lms.m * (i + 1)] for i in range(lms.h)]
    Kc = lmots_candidate(ots_code, I, q, ots_sig, msg)
    if Kc is None:
        return False
    H = ots.H
    node = (1 << lms.h) + q
    tmp = H(I + u32(node) + u16(D_LEAF) + Kc)
    for p in path:
        if node & 1:
            tmp = H(I + u32(node // 2) + u16(D_INTR) + p + tmp)
        else:
            tmp = H(I + u32(node // 2) + u16(D_INTR) + tmp + p)
        node //= 2
    return tmp == T1


# ---- HSS ------------------------------------------------------------------------------------
def hss_verify(pub, msg, sig):
    """RFC 8554 6.3: True if sig is a valid HSS signature on msg under the HSS public key pub."""
    if len(pub) < 4 or len(sig) < 4:
        return False
    L = struct.unpack(">I", pub[:4])[0]
    nspk = struct.unpack(">I", sig[:4])[0]
    if not 1 <= L <= 8 or nspk + 1 != L:
        return False
    key, off = pub[4:], 4
    for _ in range(nspk):
        n = lms_sig_len(sig, off)
        if n is None:
            return False
        s = sig[off:off + n]
        off += n
        if len(sig) < off + 8:
            return False
        lc = struct.unpack(">I", sig[off:off + 4])[0]
        if lc not in LMS:
            return False
        npub = sig[off:off + 24 + LMS[lc].m]
        off += len(npub)
        if not lms_verify(key, npub, s):
            return False
        key = npub
    return lms_verify(key, msg, sig[off:])


class HssKey:
    """An HSS private key: the top tree's SEED and I, the parameter sets of every level, and the
    index of the next unused signature (bottom-level leaves counted across all trees)."""
    def __init__(self, levels, seed, I, index=0):
        self.levels = levels          # [(LmsType, LmotsType)] top first
        self.seed, self.I, self.index = seed, I, index
        self._cache = {}

    @property
    def capacity(self):
        c = 1
        for lms, _ in self.levels:
            c <<= lms.h
        return c

    def child(self, seed, I, q):
        # our own derivation of a lower tree's SEED and I from its parent's (RFC 8554 leaves this
        # to the implementation): SHA-256 of the parent's SEED and I, the parent leaf q, and a tag
        h = hashlib.sha256(b"jfpu-hss-child" + seed + I + u32(q)).digest()
        return h, hashlib.sha256(b"jfpu-hss-child-I" + seed + I + u32(q)).digest()[:16]

    def tree(self, level, path):
        """The LMS tree at this level reached through the parent leaves in path."""
        key = (level, tuple(path))
        if key not in self._cache:
            seed, I = self.seed, self.I
            for lv, q in enumerate(path):
                seed, I = self.child(seed, I, q)
                seed = seed[:self.levels[lv + 1][1].n]
            lms, ots = self.levels[level]
            self._cache = {k: v for k, v in self._cache.items() if k[0] < level}   # keep memory small
            self._cache[key] = LmsKey(lms, ots, I, seed[:ots.n])
        return self._cache[key]

    @property
    def pub(self):
        return u32(len(self.levels)) + self.tree(0, []).pub

    def leaf_path(self, index):
        qs = []
        for lms, _ in reversed(self.levels):
            qs.append(index & ((1 << lms.h) - 1))
            index >>= lms.h
        if index:
            raise ValueError("HSS key exhausted")
        return list(reversed(qs))

    def sign(self, msg, index=None):
        """Sign with the leaf at index (default: the next unused one, which is then used up)."""
        if index is None:
            index = self.index
            self.index += 1
        qs = self.leaf_path(index)
        L = len(self.levels)
        out = u32(L - 1)
        for lv in range(L - 1):
            parent = self.tree(lv, qs[:lv])
            child = self.tree(lv + 1, qs[:lv + 1])
            out += parent.sign(qs[lv], child.pub) + child.pub
        return out + self.tree(L - 1, qs[:L - 1]).sign(qs[L - 1], msg)

    def sig_len(self):
        n = 4
        for lv, (lms, ots) in enumerate(self.levels):
            n += 4 + ots.sig_len + 4 + lms.m * lms.h
            if lv < len(self.levels) - 1:
                n += 24 + self.levels[lv + 1][0].m
        return n

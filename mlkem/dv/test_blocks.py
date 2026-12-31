"""Block tests: the Keccak sponge against hashlib, the polynomial unit against the FIPS 203 reference,
and the whole engine (sequencer + microprograms + both units) against model/mk_hw.py and NIST's
ACVP vectors.

    python3 -m pytest -q mlkem/dv/test_blocks.py          (make -C mlkem test)
"""
import hashlib
import os
import random

import pytest

import mkdv as V
from mkdv import BUILD, build, run
import acvp
import mk_hw
import mk_isa as I
import mlkem_ref as R

Q = 3329
HASHES = [hashlib.sha3_256, hashlib.sha3_512, hashlib.shake_128, hashlib.shake_256]


def _script(name, lines):
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    open(os.path.join(d, "in.txt"), "w").write("\n".join(lines) + "\n")
    return d


# ---------------------------------------------------------------------------------------------
@pytest.mark.parametrize("seed", [1, 2, 3])
def test_hash(seed):
    """random sponge jobs: SHA3-256/512 into memory, SHAKE128/256 into memory or streamed (taken
    one or three bytes at a time, at random paces); input from two memory runs and a literal; the
    rate edges (135/136/137, 71/72, 167/168 bytes) on purpose"""
    rnd = random.Random(seed)
    mem = bytearray(rnd.randbytes(32768))
    jobs = []
    for t in range(30):
        mode = rnd.randrange(4)
        if t < 8:
            n0, n1, nl = [0, 1, 135, 136, 137, 71, 72, 167][t], 0, 0
        else:
            n0 = rnd.choice([0, 1, 2, 31, 32, 33, 64, 100, 136, 168, 300, 1184, 1568, rnd.randrange(2000)])
            n1 = rnd.choice([0, 0, 32, rnd.randrange(300)])
            nl = rnd.randrange(3)
        a0 = rnd.randrange(0, 28000 - n0)
        a1 = rnd.randrange(0, 28000 - n1)
        lit = rnd.randrange(65536)
        stream = mode >= 2 and (rnd.random() < 0.6 or t < 8)
        n2 = 0 if stream else rnd.randrange(1, [32, 64, 168, 136][mode] + 1)
        a2 = 0x7000 + t * 170
        want = rnd.choice([3 * 56 * 3, 168, 504]) if mode == 2 else rnd.choice([136 * 2, 192, 128])
        pace = rnd.choice([1, 1, 2, 3])
        jobs.append((mode, a0, n0, a1, n1, lit, nl, a2, n2, want, pace))
    lines = ["M %d %d" % (i, b) for i, b in enumerate(mem)] + ["J " + " ".join(map(str, j)) for j in jobs]
    d = _script("hash_%d" % seed, lines)
    run(build("mk_hash_tb", V.ENGINE[:4] + [os.path.join(V.TB, "mk_hash_tb.sv")], tag="hash"),
        "hash_%d" % seed, ["+in=in.txt", "+out=out.txt"])
    out = open(os.path.join(d, "out.txt")).read().split("\n")
    k = 0
    for j in jobs:
        mode, a0, n0, a1, n1, lit, nl, a2, n2, want, pace = j
        k += 1                                                   # clocks
        data = bytes(mem[a0:a0 + n0]) + bytes(mem[a1:a1 + n1]) + (lit.to_bytes(2, "big")[2 - nl:] if nl else b"")
        h = HASHES[mode](data)
        exp = h.digest(n2 or want) if mode >= 2 else h.digest()[:n2]
        assert out[k] == exp.hex(), j
        k += 1
        if n2:
            mem[a2:a2 + n2] = exp


# ---------------------------------------------------------------------------------------------
def _hx(p):
    return "".join("%06x" % (p[2 * w] | (p[2 * w + 1] << 12)) for w in range(128))


def _unhx(s):
    g = []
    for w in range(128):
        x = int(s[6 * w:6 * w + 6], 16)
        g += [x & 0xFFF, x >> 12]
    return g


@pytest.mark.parametrize("seed", [1, 2])
def test_poly(seed):
    """the polynomial unit's ops on random polynomials (any value < q) and edge values, against
    mlkem_ref: NTT, inverse NTT (with its 3303 scale), ADD, SUB, MAC (multiply in the NTT domain,
    md 1 = first term, 0 = accumulate), MACA (the same with SampleNTT from the hash stream) and CBD
    (eta 3 and 2, md 1 = add)"""
    rnd = random.Random(seed)
    a, b, c = ([rnd.randrange(Q) for _ in range(256)] for _ in range(3))
    edge = [0, 1, Q - 1, Q - 2] * 64
    L = ["L 0 " + _hx(a), "L 1 " + _hx(b), "L 2 " + _hx(c), "L 5 " + _hx(edge)]
    E = []

    def op(o, md, sa, sb, sd, want, d=0, take3=0, stream=b""):
        if stream:
            L.append("B " + stream.hex())
        L.append("O %d %d %d %d %d %d 0 0 %d" % (o, md, sa, sb, sd, d, take3))
        L.append("D %d" % sd)
        E.append(want)

    na = R.ntt(a)
    op(I.NTT, 0, 0, 0, 0, na)                           # in place: slot 0 = NTT(a)
    ib = R.ntt_inv(b)
    op(I.INTT, 0, 1, 0, 1, ib)
    op(I.ADD, 0, 2, 0, 3, R.padd(c, na))                # 3 = c + NTT(a)
    m1 = R.multiply_ntts(c, na)
    op(I.MAC, 1, 2, 0, 4, m1)                           # md 1: 4 = c * NTT(a)
    m2 = R.padd(m1, R.multiply_ntts(c, ib))
    op(I.MAC, 0, 2, 1, 4, m2)                           # md 0: 4 += c * b'
    op(I.SUB, 0, 2, 0, 6, R.psub(c, na))                # 6 = c - NTT(a)
    ne = R.ntt(edge)
    op(I.NTT, 0, 5, 0, 5, ne)
    op(I.INTT, 0, 5, 0, 5, edge)                        # back again
    # the samplers, fed the hash stream's bytes: SampleNTT (3 bytes at a time) into MACA, CBD
    seedb = rnd.randbytes(34)
    A = R.sample_ntt(seedb)
    st = hashlib.shake_128(seedb).digest(168 * 6)
    op(I.MACA, 1, 0, 0, 7, R.multiply_ntts(A, na), take3=1, stream=st)     # 7 = A * slot 0
    op(I.MACA, 0, 2, 0, 7, R.padd(R.multiply_ntts(A, na), R.multiply_ntts(A, c)), take3=1, stream=st)
    for eta, md in ((3, 0), (2, 0), (2, 1)):
        prf = rnd.randbytes(64 * eta)
        e = R.sample_poly_cbd(eta, prf)
        want = R.padd(c, e) if md else e
        if md:
            L.append("L 8 " + _hx(c))
        op(I.CBD, md, 0, 0, 8, want, d=eta, stream=prf)
    d = _script("poly_%d" % seed, L)
    run(build("mk_poly_tb", V.ENGINE[:2] + [V.ENGINE[4], os.path.join(V.TB, "mk_poly_tb.sv")], tag="poly"),
        "poly_%d" % seed, ["+in=in.txt", "+out=out.txt"])
    out = [ln.split() for ln in open(os.path.join(d, "out.txt"))]
    ds = [o for o in out if o[0] == "D"]
    assert len(ds) == len(E)
    for i, (o, want) in enumerate(zip(ds, E)):
        assert _unhx(o[1]) == want, i


# ---------------------------------------------------------------------------------------------
class EngineScript:
    """a script for mk_engine_tb and what model/mk_hw.py expects back"""

    def __init__(self):
        self.lines, self.exp, self.m = [], [], mk_hw.Engine()

    def W(self, a, b):
        self.lines.append("W %d %s" % (a, b.hex()))
        self.m.wr(a, b)

    def T(self, raw, ok=True):
        self.lines.append("T " + raw.hex())
        self.lines.append("K %d" % int(ok))
        self.m.trng, self.m.trng_ok = raw, ok

    def J(self, ps, job, det, tag=None):
        self.lines.append("J %d %d %d" % (I.SETS.index(ps), job, int(det)))
        st, n = self.m.run(ps, job, det)
        self.exp.append(("J", st, n, tag))
        return st, n

    def R(self, a, n):
        self.lines.append("R %d %d" % (a, n))
        self.exp.append(("R", self.m.rd(a, n).hex()))

    def check(self, name):
        d = _script(name, self.lines)
        run(build("mk_engine_tb", V.ENGINE + [os.path.join(V.TB, "mk_engine_tb.sv")], tag="engine"),
            name, ["+in=in.txt", "+out=out.txt"])
        out = [ln.split() for ln in open(os.path.join(d, "out.txt"))]
        assert len(out) == len(self.exp)
        cyc = []
        for e, o in zip(self.exp, out):
            if e[0] == "J":
                assert (int(o[1]), int(o[2])) == e[1:3], (e, o)
                cyc.append((e[3], int(o[3])))
            else:
                assert o[1] == e[1], e
        return cyc


def test_engine_acvp():
    """the engine runs NIST's vectors bit exact (and == the model's memory): keygen, encaps, load +
    decaps of every set (valid, modified and the vectors' other rejections), bad ek / dk refused"""
    v = acvp.load()
    s = EngineScript()
    for t in v["keyGen"][::12]:
        s.W(I.SEED_D, t["d"]); s.W(I.SEED_Z, t["z"])
        st, n = s.J(t["ps"], I.P_KEYGEN, True)
        assert st == 0 and s.m.rd(I.OUT, n) == t["ek"]
        s.R(I.OUT, n)
        s.R(I.KEY, R.sizes(t["ps"])[1])
    for t in [x for x in v["encapDecap"] if x["fn"] == "encapsulation"][::8]:
        s.W(I.IN, t["ek"]); s.W(I.SEED_M, t["m"])
        st, n = s.J(t["ps"], I.P_ENC, True)
        assert s.m.rd(I.OUT, n) == t["c"] + t["k"]
        s.R(I.OUT, n)
    for t in [x for x in v["encapDecap"] if x["fn"] == "decapsulation"][::3]:
        s.W(I.IN, t["dk"]); s.J(t["ps"], I.P_LOAD, False)
        s.W(I.IN, t["c"])
        st, n = s.J(t["ps"], I.P_DEC, False)
        assert s.m.rd(I.OUT, n) == t["k"]
        s.R(I.OUT, n)
    for t in [x for x in v["encapDecap"] if x["fn"].endswith("KeyCheck")][::4]:
        if t["fn"] == "encapsulationKeyCheck":
            s.W(I.IN, t["ek"]); s.W(I.SEED_M, bytes(32))
            st, _ = s.J(t["ps"], I.P_ENC, True)
            assert (st == 0) == t["testPassed"] or (st == I.ST_EK_BAD) != t["testPassed"]
        else:
            s.W(I.IN, t["dk"])
            st, _ = s.J(t["ps"], I.P_LOAD, False)
            assert (st == I.ST_DK_BAD) != t["testPassed"]
    s.check("engine_acvp")


def test_engine_trng_and_timing():
    """seeds from the TRNG buffer (keygen's d, z and encaps' m: SHAKE256 of the pool and 256 raw
    bytes), refused while the TRNG is not OK; encaps to the stored key; the bench program's compare
    (a wrong K gives MISMATCH); decapsulation's clocks
    the same for a valid and a modified ciphertext (implicit rejection is constant time) for every
    set"""
    rnd = random.Random(5)
    s = EngineScript()
    for ps in I.SETS:
        s.T(rnd.randbytes(256))
        st, n = s.J(ps, I.P_KEYGEN, False)
        assert st == 0
        ek = s.m.rd(I.OUT, n)
        s.R(I.OUT, n)
        s.T(rnd.randbytes(256))
        st, n = s.J(ps, I.P_ENC_KEY, False)
        s.R(I.OUT, n)
        out = s.m.rd(I.OUT, n)
        c = out[:-32]
        s.W(I.IN, c)
        s.J(ps, I.P_DEC, False, tag=(ps, "ok"))
        s.R(I.OUT, 32)
        assert s.m.rd(I.OUT, 32) == out[-32:]
        # the bench's decaps: c from OUT, then K compared with encaps' K (after c in OUT)
        s.W(I.OUT, out)
        st, _ = s.J(ps, I.P_DEC_OUT, False)
        assert st == 0
        s.W(I.OUT, c + bytes([out[-32] ^ 1]) + out[-31:])
        st, _ = s.J(ps, I.P_DEC_OUT, False)
        assert st == I.ST_MISMATCH
        for pos in (0, len(c) // 2, len(c) - 1):
            bad = bytearray(c)
            bad[pos] ^= 1 << rnd.randrange(8)
            s.W(I.IN, bytes(bad))
            s.J(ps, I.P_DEC, False, tag=(ps, "bad"))
            s.R(I.OUT, 32)
    s.T(bytes(256), ok=False)
    st, _ = s.J(768, I.P_KEYGEN, False)
    assert st == I.ST_TRNG
    cyc = s.check("engine_trng")
    for ps in I.SETS:
        cs = {c for tag, c in cyc if tag and tag[0] == ps}
        assert len(cs) == 1, (ps, cs)


def _ek_set(ek, pos, val):
    """ek with coefficient pos of t^ set to the 12-bit value val"""
    b = bytearray(ek)
    i = 3 * (pos // 2)
    x = b[i] | (b[i + 1] << 8) | (b[i + 2] << 16)
    x = (x & ~0xFFF) | val if pos % 2 == 0 else (x & 0xFFF) | (val << 12)
    b[i:i + 3] = x.to_bytes(3, "little")
    return bytes(b)


def test_engine_kyberpy():
    """the engine against a second, independent FIPS 203 implementation (kyber-py, pip install
    kyber-py; skipped without it) on random seeds of every set: keygen's ek and the stored dk,
    encaps to that ek, decaps of the valid c and of random, all-zero, all-0xFF and one-bit-flipped
    ciphertexts (implicit rejection), an ek coefficient of q-1 taken and of q, q+1, 4095 refused,
    loads with a wrong H(ek) or a changed ek refused (then the good dk loads); decaps clocks equal
    for every ciphertext of a key"""
    kp = pytest.importorskip("kyber_py.ml_kem")
    kems = {512: kp.ML_KEM_512, 768: kp.ML_KEM_768, 1024: kp.ML_KEM_1024}
    rnd = random.Random(11)
    lines, exp = [], []

    def W(a, b):
        lines.append("W %d %s" % (a, b.hex()))

    def J(ps, job, det, st, tag=None):
        lines.append("J %d %d %d" % (I.SETS.index(ps), job, int(det)))
        exp.append(("J", st, tag))

    def Rd(a, want):
        lines.append("R %d %d" % (a, len(want)))
        exp.append(("R", want.hex(), None))

    for ps in I.SETS:
        K = kems[ps]
        k = K.k
        for t in range(3):
            d, z, m = rnd.randbytes(32), rnd.randbytes(32), rnd.randbytes(32)
            ek, dk = K._keygen_internal(d, z)
            W(I.SEED_D, d + z)
            J(ps, I.P_KEYGEN, True, 0)
            Rd(I.OUT, ek)
            Rd(I.KEY, dk)
            Kk, c = K._encaps_internal(ek, m)
            W(I.IN, ek)
            W(I.SEED_M, m)
            J(ps, I.P_ENC, True, 0)
            Rd(I.OUT, c + Kk)
            cs = [c, rnd.randbytes(len(c)), bytes(len(c)), b"\xff" * len(c)]
            for pos in (0, rnd.randrange(len(c)), len(c) - 1):
                bb = bytearray(c)
                bb[pos] ^= 1 << rnd.randrange(8)
                cs.append(bytes(bb))
            for cc in cs:
                W(I.IN, cc)
                J(ps, I.P_DEC, False, 0, (ps, t))
                Rd(I.OUT, K._decaps_internal(dk, cc))
            for val in (Q - 1, Q, Q + 1, 4095):
                e2 = _ek_set(ek, rnd.randrange(256 * k), val)
                W(I.IN, e2)
                J(ps, I.P_ENC, True, 0 if val < Q else I.ST_EK_BAD)
                if val < Q:
                    K2, c2 = K._encaps_internal(e2, m)
                    Rd(I.OUT, c2 + K2)
            for lo, hi in ((768 * k + 32, 768 * k + 64), (384 * k, 768 * k)):
                bad = bytearray(dk)
                bad[rnd.randrange(lo, hi)] ^= 1
                W(I.IN, bytes(bad))
                J(ps, I.P_LOAD, False, I.ST_DK_BAD)
            W(I.IN, dk)
            J(ps, I.P_LOAD, False, 0)
    d = _script("engine_kyberpy", lines)
    run(build("mk_engine_tb", V.ENGINE + [os.path.join(V.TB, "mk_engine_tb.sv")], tag="engine"),
        "engine_kyberpy", ["+in=in.txt", "+out=out.txt"])
    out = [ln.split() for ln in open(os.path.join(d, "out.txt"))]
    assert len(out) == len(exp)
    cyc = {}
    for i, (e, o) in enumerate(zip(exp, out)):
        if e[0] == "J":
            assert int(o[1]) == e[1], (i, e, o)
            if e[2]:
                cyc.setdefault(e[2], set()).add(int(o[3]))
        else:
            assert o[1] == e[1], i
    assert all(len(v) == 1 for v in cyc.values()), cyc

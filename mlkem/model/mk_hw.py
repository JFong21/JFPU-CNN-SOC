"""The engine as Python: runs mk_isa's ROM instruction by instruction on the same state the RTL has
(16 KB byte memory, 18 polynomial slots, the hash unit's output stream, the flags).

This checks the microprograms themselves (they must give FIPS 203's answers on NIST's vectors,
test_model.py) and is what the RTL tests compare against: the same jobs give the same memory
contents, the same status and the same output length. The arithmetic is plain mod q (the RTL's
reductions are exact; test_model.py checks their formulas over every input), so the model needs no
bit tricks. TRNG: the raw bytes the hash unit reads at 0x4000 are given by the caller.
"""
import hashlib

import mlkem_ref as R
import mk_isa as I

Q = R.Q


class Engine:
    def __init__(self):
        self.mem = bytearray(0x4000)
        self.slot = [[0] * 256 for _ in range(I.NSLOT)]
        self.rom, self.entry = I.assemble()
        self.trng = bytes(I.TRNG_N)
        self.trng_ok = True
        self.stream = None
        self.trace = None

    # ---- byte memory (with the TRNG behind 0x4000 for reads) ----
    def rd(self, a, n):
        if a >= I.TRNG:
            o = a - I.TRNG
            return bytes(self.trng[(o + i) % I.TRNG_N] for i in range(n))
        return bytes(self.mem[a:a + n])

    def wr(self, a, b):
        assert a + len(b) <= 0x4000
        self.mem[a:a + len(b)] = b

    def run(self, ps, job, det=False):
        """-> (status, output length)"""
        pc = self.entry[I.SETS.index(ps)][job]
        f_mod = f_diff = False
        while True:
            i = self.rom[pc]
            op = i["op"]
            if self.trace is not None:
                self.trace.append((pc, I.OPNAMES[op]))
            pc += 1
            if op == I.END:
                return I.ST_OK, i["n0"]
            elif op == I.HASH:
                data = self.rd(i["a0"], i["n0"]) + self.rd(i["a1"], i["n1"])
                lit = i["lit"].to_bytes(2, "big")[2 - i["nl"]:] if i["nl"] else b""
                data += lit
                h = [hashlib.sha3_256, hashlib.sha3_512, hashlib.shake_128, hashlib.shake_256][i["md"]](data)
                if i["n2"]:
                    out = h.digest(i["n2"]) if i["md"] >= 2 else h.digest()[:i["n2"]]
                    self.wr(i["a2"], out)
                    self.stream = None
                else:
                    self.stream = h      # a SHAKE: read as much as the next job needs
            elif op == I.CBD:
                eta = i["d"]
                f = R.sample_poly_cbd(eta, self.stream.digest(64 * eta))
                d = self.slot[i["sd"]]
                self.slot[i["sd"]] = [(x + y) % Q for x, y in zip(d, f)] if i["md"] & 1 else f
            elif op in (I.MACA, I.MAC):
                if op == I.MACA:
                    a = self._sample_ntt()
                else:
                    a = self.slot[i["sb"]]
                p = R.multiply_ntts(a, self.slot[i["sa"]])
                if not i["md"] & 1:
                    p = R.padd(p, self.slot[i["sd"]])
                self.slot[i["sd"]] = p
            elif op == I.NTT:
                self.slot[i["sa"]] = R.ntt(self.slot[i["sa"]])
            elif op == I.INTT:
                self.slot[i["sa"]] = R.ntt_inv(self.slot[i["sa"]])
            elif op == I.ADD:
                self.slot[i["sd"]] = R.padd(self.slot[i["sa"]], self.slot[i["sb"]])
            elif op == I.SUB:
                self.slot[i["sd"]] = R.psub(self.slot[i["sa"]], self.slot[i["sb"]])
            elif op == I.UNPACK:
                d = i["d"]
                raw = self.rd(i["a0"], 32 * d)
                b = R.bytes_to_bits(raw)
                vals = [sum(b[n * d + j] << j for j in range(d)) for n in range(256)]
                if i["md"] == I.U_RAW:
                    f_mod |= any(v >= Q for v in vals)
                    self.slot[i["sd"]] = [v % Q for v in vals]
                elif i["md"] == I.U_DEC:
                    self.slot[i["sd"]] = [R.decompress(d, v) for v in vals]
                else:
                    s = self.slot[i["sd"]]
                    self.slot[i["sd"]] = [(x + R.decompress(1, v)) % Q for x, v in zip(s, vals)]
            elif op == I.PACK:
                d = i["d"]
                f = self.slot[i["sa"]]
                if i["md"] & I.P_COMP:
                    f = [R.compress(d, x) for x in f]
                out = R.byte_encode(d, f)
                self.wr(i["a0"], out)
                if i["md"] & I.P_DUAL:
                    self.wr(i["a1"], out)
                if i["md"] & I.P_CMP:
                    f_diff |= out != self.rd(i["a1"], len(out))
            elif op == I.COPY:
                self.wr(i["a1"], self.rd(i["a0"], i["n0"]))
            elif op == I.CMP:
                f_diff = self.rd(i["a0"], i["n0"]) != self.rd(i["a1"], i["n0"])
            elif op == I.SEL:
                a, b = self.rd(i["a0"], i["n0"]), self.rd(i["a1"], i["n0"])
                self.wr(i["a2"], b if f_diff else a)
            elif op == I.JDET:
                if det:
                    pc = i["a0"]
            elif op == I.JMP:
                pc = i["a0"]
            elif op == I.CHK:
                if (i["md"] & I.F_MOD and f_mod) or (i["md"] & I.F_DIFF and f_diff) or \
                   (i["md"] & I.F_TRNG and not self.trng_ok):
                    return i["lit"], 0
            else:
                raise ValueError(op)

    def _sample_ntt(self):
        """Algorithm 7 on the stream (SHAKE128, read 168 bytes at a time as the hardware squeezes)"""
        a = []
        n = 168
        s = self.stream.digest(n)
        p = 0
        while len(a) < 256:
            if p == n:
                n += 168
                s = self.stream.digest(n)
            d1 = s[p] + 256 * (s[p + 1] % 16)
            d2 = s[p + 1] // 16 + 16 * s[p + 2]
            p += 3
            if d1 < Q:
                a.append(d1)
            if d2 < Q and len(a) < 256:
                a.append(d2)
        return a

    # ---- jobs as the network uses them (test mode: the seeds come in IN) ----
    def keygen(self, ps, d, z):
        self.wr(I.SEED_D, d)
        self.wr(I.SEED_Z, z)
        st, n = self.run(ps, I.P_KEYGEN, det=True)
        assert st == I.ST_OK
        _, dkl, _ = R.sizes(ps)
        return self.rd(I.OUT, n), self.rd(I.KEY, dkl)

    def encaps(self, ps, ek, m):
        self.wr(I.IN, ek)
        self.wr(I.SEED_M, m)
        st, n = self.run(ps, I.P_ENC, det=True)
        assert st == I.ST_OK, I.STATUS[st]
        out = self.rd(I.OUT, n)
        return out[-32:], out[:-32]

    def load(self, ps, dk):
        self.wr(I.IN, dk)
        return self.run(ps, I.P_LOAD)[0]

    def decaps(self, ps, dk, c):
        assert self.load(ps, dk) == I.ST_OK
        self.wr(I.IN, c)
        st, n = self.run(ps, I.P_DEC)
        assert st == I.ST_OK
        return self.rd(I.OUT, n)

    def ek_check(self, ps, ek):
        self.wr(I.IN, ek)
        self.wr(I.SEED_M, bytes(32))
        return self.run(ps, I.P_ENC, det=True)[0] == I.ST_OK

    def dk_check(self, ps, dk):
        return self.load(ps, dk) == I.ST_OK

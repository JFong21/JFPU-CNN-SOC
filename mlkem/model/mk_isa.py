"""The ML-KEM engine's microprograms: instruction format, memory map and the programs themselves.

The engine (rtl/mk_engine.sv) has no CPU. A small sequencer steps through a ROM of wide
instructions; each instruction is one whole job for a hardware unit (hash some bytes, sample a
polynomial, an NTT, a matrix-vector product's step, pack a polynomial into bytes, ...). gen.py
writes the ROM (rtl/mk_prog.svh) from PROGRAMS below; model/mk_hw.py runs the same instructions in
Python. One program per (parameter set, job): key generation, encapsulation (ek from the network
buffer or from the stored key), decapsulation (c from the network buffer or from the output
buffer), loading a decapsulation key.

Byte memory (16 KB, byte addresses; the hash unit also reads the TRNG's raw bytes at 0x4000):
    0x0000 IN    the network writes here: ek, c or dk at 0, seeds d/z/m at 0x0F00/0x0F20/0x0F40
    0x1000 OUT   the network reads here: ek after keygen, c || K after encaps, K after decaps
    0x2000 KEY   the stored decapsulation key dk = dk_PKE || ek || H(ek) || z (never sent out)
    0x3000 SCR   scratch: G's output, H(ek), K-bar, m', the re-encryption c', the RNG pool
Polynomial slots (18 x 256 coefficients, 2 a word): S0-3 = s^, T4-7 = t^, U8-11 = u, Y12-15 = y^,
V16 = v, W17 = w.
"""
import mlkem_ref as R

IN, OUT, KEY, SCR, TRNG = 0x0000, 0x1000, 0x2000, 0x3000, 0x4000
SEED_D, SEED_Z, SEED_M = IN + 0xF00, IN + 0xF20, IN + 0xF40
G_OUT = SCR + 0x060          # 64 bytes: rho || sigma (keygen), K || r (encaps, decaps)
H_EK = SCR + 0x0A0           # H(ek) during encaps
KBAR = SCR + 0x0C0           # J(z || c)
MP = SCR + 0x0E0             # m' (decaps)
CP = SCR + 0x100             # c' (decaps' re-encryption, compared with c as it is written)
HCHK = SCR + 0x800           # H(dk[384k:768k+32]) for the key check
POOL = SCR + 0xFA0           # 32-byte RNG pool, then the random bytes the RNG gives: 0xFC0, 0xFE0
RND = POOL + 32
TRNG_N = 256                 # raw TRNG bytes the RNG reads

# opcodes
END, HASH, CBD, MACA, MAC, NTT, INTT, ADD, SUB, UNPACK, PACK, COPY, CMP, SEL, JDET, JMP, CHK = range(17)
OPNAMES = ["END", "HASH", "CBD", "MACA", "MAC", "NTT", "INTT", "ADD", "SUB", "UNPACK", "PACK", "COPY",
           "CMP", "SEL", "JDET", "JMP", "CHK"]
# HASH modes
SHA3_256, SHA3_512, SHAKE128, SHAKE256 = range(4)
RATE = [136, 72, 168, 136]
# UNPACK modes (md): 0 raw 12-bit (ByteDecode12: >= q reduced, flagged), 1 decompress d, 2 m: add Decompress1
U_RAW, U_DEC, U_MSG = 0, 1, 2
# PACK md bits: 1 compress d (else raw 12-bit), 2 also write each byte at a1, 4 compare each byte with a1
P_COMP, P_DUAL, P_CMP = 1, 2, 4
# CHK md bits: which flags stop the program (with status = lit)
F_MOD, F_DIFF, F_TRNG = 1, 2, 4

# job status codes (the reply's status byte)
ST_OK, ST_EK_BAD, ST_DK_BAD, ST_TESTMODE, ST_BADREQ, ST_NOKEY, ST_TRNG, ST_BENCH, ST_MISMATCH = range(9)
STATUS = ["OK", "EK REJECTED", "DK REJECTED", "TEST MODE OFF", "BAD REQUEST", "NO KEY", "TRNG FAIL", "BENCH ON",
          "MISMATCH"]

# programs: index = job; the ROM's entry table is [set][job]
P_KEYGEN, P_ENC, P_ENC_KEY, P_DEC, P_DEC_OUT, P_LOAD = range(6)
PROGNAMES = ["KEYGEN", "ENCAPS", "ENCAPS_KEY", "DECAPS", "DECAPS_OUT", "LOADDK"]
SETS = [512, 768, 1024]

# slots
S_, T_, U_, Y_, V_, W_ = 0, 4, 8, 12, 16, 17
NSLOT = 18

# instruction fields: (name, low bit, width)
FIELDS = [("op", 0, 5), ("md", 5, 8), ("sa", 13, 5), ("sb", 18, 5), ("sd", 23, 5),
          ("a0", 28, 15), ("n0", 43, 12), ("a1", 55, 15), ("n1", 70, 12),
          ("a2", 82, 15), ("n2", 97, 8), ("lit", 105, 16), ("nl", 121, 2), ("d", 123, 4)]
IW = 128


def ins(op, **kw):
    i = dict((f, 0) for f, _, _ in FIELDS)
    i["op"] = op
    for k, v in kw.items():
        assert k in i or k == "label" or k == "to", k
        i[k] = v
    return i


def encode(i):
    w = 0
    for f, lo, wd in FIELDS:
        v = i[f]
        assert 0 <= v < (1 << wd), (OPNAMES[i["op"]], f, v)
        w |= v << lo
    return w


def decode(w):
    return dict((f, (w >> lo) & ((1 << wd) - 1)) for f, lo, wd in FIELDS)


# ---- building blocks ---------------------------------------------------------------------------------
def hash_(mode, a0, n0, a1=0, n1=0, lit=b"", out=0, nout=0):
    """hash seg0 || seg1 || lit; nout = 0: the output stays a stream for the next CBD/MACA"""
    v = 0
    for b in lit:
        v = (v << 8) | b                  # first literal byte in the high byte when there are two
    return ins(HASH, md=mode, a0=a0, n0=n0, a1=a1, n1=n1, lit=v, nl=len(lit), a2=out, n2=nout)


def seed(prog, base_off, n):
    """the job's random bytes: from the IN seeds in test mode (JDET), else from the RNG:
    SHAKE256(pool || 256 raw TRNG bytes) -> new pool || n random bytes at RND"""
    return [ins(JDET, to="det"),
            ins(CHK, md=F_TRNG, lit=ST_TRNG),
            hash_(SHAKE256, POOL, 32, TRNG, TRNG_N, out=POOL, nout=32 + n),
            ins(JMP, to="seeded"),
            dict(ins(COPY, a0=base_off, a1=RND, n0=n), label="det"),
            dict(ins(END), label="seeded", pseudo=True)]


def encrypt(ps, ek_t, rho, r, m, cout, cmp_with=None):
    """K-PKE.Encrypt: t^ unpacked from ek_t (raw 12, checked), rho at rho, r at r, m at m;
    c packed to cout (compared byte by byte with cmp_with when given)"""
    k, eta1, eta2, du, dv = R.PARAMS[ps]
    p = []
    for i in range(k):
        p.append(ins(UNPACK, sd=T_ + i, d=12, md=U_RAW, a0=ek_t + 384 * i))
    for i in range(k):
        p += [hash_(SHAKE256, r, 32, lit=bytes([i])), ins(CBD, sd=Y_ + i, d=eta1), ins(NTT, sa=Y_ + i)]
    for i in range(k):                    # u[i] = sum_j A[j][i] y^[j]; A[j][i] = SampleNTT(rho || i || j)
        for j in range(k):
            p += [hash_(SHAKE128, rho, 32, lit=bytes([i, j])), ins(MACA, sd=U_ + i, sa=Y_ + j, md=int(j == 0))]
    for i in range(k):
        p += [ins(INTT, sa=U_ + i), hash_(SHAKE256, r, 32, lit=bytes([k + i])), ins(CBD, sd=U_ + i, d=eta2, md=1)]
    for j in range(k):
        p.append(ins(MAC, sd=V_, sa=T_ + j, sb=Y_ + j, md=int(j == 0)))
    p += [ins(INTT, sa=V_), hash_(SHAKE256, r, 32, lit=bytes([2 * k])), ins(CBD, sd=V_, d=eta2, md=1),
          ins(UNPACK, sd=V_, d=1, md=U_MSG, a0=m)]
    flags = P_COMP | (P_CMP if cmp_with is not None else 0)
    for i in range(k):
        p.append(ins(PACK, sa=U_ + i, d=du, md=flags, a0=cout + 32 * du * i,
                     a1=(cmp_with + 32 * du * i) if cmp_with is not None else 0))
    p.append(ins(PACK, sa=V_, d=dv, md=flags, a0=cout + 32 * du * k,
                 a1=(cmp_with + 32 * du * k) if cmp_with is not None else 0))
    return p


def keygen(ps):
    k, eta1, _, _, _ = R.PARAMS[ps]
    ekl = 384 * k + 32
    p = seed("keygen", SEED_D, 64)        # d at RND, z at RND + 32
    rho, sigma = G_OUT, G_OUT + 32
    p.append(hash_(SHA3_512, RND, 32, lit=bytes([k]), out=G_OUT, nout=64))
    for i in range(k):
        p += [hash_(SHAKE256, sigma, 32, lit=bytes([i])), ins(CBD, sd=S_ + i, d=eta1), ins(NTT, sa=S_ + i)]
    for i in range(k):                    # t^ starts as e^
        p += [hash_(SHAKE256, sigma, 32, lit=bytes([k + i])), ins(CBD, sd=T_ + i, d=eta1), ins(NTT, sa=T_ + i)]
    for i in range(k):                    # t^[i] += A[i][j] o s^[j]; A[i][j] = SampleNTT(rho || j || i)
        for j in range(k):
            p += [hash_(SHAKE128, rho, 32, lit=bytes([j, i])), ins(MACA, sd=T_ + i, sa=S_ + j, md=0)]
    for i in range(k):                    # ek -> OUT and into dk
        p.append(ins(PACK, sa=T_ + i, d=12, md=P_DUAL, a0=OUT + 384 * i, a1=KEY + 384 * k + 384 * i))
    p += [ins(COPY, a0=rho, a1=OUT + 384 * k, n0=32), ins(COPY, a0=rho, a1=KEY + 768 * k, n0=32)]
    for i in range(k):
        p.append(ins(PACK, sa=S_ + i, d=12, md=0, a0=KEY + 384 * i))
    p += [hash_(SHA3_256, OUT, ekl, out=KEY + 768 * k + 32, nout=32),
          ins(COPY, a0=RND + 32, a1=KEY + 768 * k + 64, n0=32),
          ins(END, n0=ekl)]
    return p


def encaps(ps, from_key=False):
    k = R.PARAMS[ps][0]
    ekl, _, cl = R.sizes(ps)
    eb = (KEY + 384 * k) if from_key else IN
    p = seed("encaps", SEED_M, 32)        # m at RND
    m = RND
    # check ek's coefficients first (the encapsulation key check), then H(ek), then (K, r) = G(m || H(ek))
    for i in range(k):
        p.append(ins(UNPACK, sd=T_ + i, d=12, md=U_RAW, a0=eb + 384 * i))
    p.append(ins(CHK, md=F_MOD, lit=ST_EK_BAD))
    p += [hash_(SHA3_256, eb, ekl, out=H_EK, nout=32),
          hash_(SHA3_512, m, 32, H_EK, 32, out=G_OUT, nout=64)]
    p += encrypt(ps, eb, eb + 384 * k, G_OUT + 32, m, OUT)
    p += [ins(COPY, a0=G_OUT, a1=OUT + cl, n0=32), ins(END, n0=cl + 32)]
    return p


def decaps(ps, c_in_out=False):
    k, _, _, du, dv = R.PARAMS[ps]
    _, _, cl = R.sizes(ps)
    cb = OUT if c_in_out else IN
    h = KEY + 768 * k + 32
    z = KEY + 768 * k + 64
    p = []
    for i in range(k):
        p.append(ins(UNPACK, sd=U_ + i, d=du, md=U_DEC, a0=cb + 32 * du * i))
    p.append(ins(UNPACK, sd=V_, d=dv, md=U_DEC, a0=cb + 32 * du * k))
    for i in range(k):
        p += [ins(UNPACK, sd=S_ + i, d=12, md=U_RAW, a0=KEY + 384 * i), ins(NTT, sa=U_ + i)]
    for i in range(k):
        p.append(ins(MAC, sd=W_, sa=S_ + i, sb=U_ + i, md=int(i == 0)))
    p += [ins(INTT, sa=W_), ins(SUB, sd=W_, sa=V_, sb=W_),
          ins(PACK, sa=W_, d=1, md=P_COMP, a0=MP),
          hash_(SHA3_512, MP, 32, h, 32, out=G_OUT, nout=64),          # (K', r') = G(m' || h)
          hash_(SHAKE256, z, 32, cb, cl, out=KBAR, nout=32)]           # K-bar = J(z || c)
    p += encrypt(ps, KEY + 384 * k, KEY + 768 * k, G_OUT + 32, MP, CP, cmp_with=cb)
    # K' if c' == c else K-bar: both read, whatever the comparison said (no early exit)
    p.append(ins(SEL, a0=G_OUT, a1=KBAR, a2=OUT, n0=32))
    if c_in_out:                          # the bench: the K it got from encaps (after c) must match
        p += [ins(CMP, a0=OUT, a1=OUT + cl, n0=32), ins(CHK, md=F_DIFF, lit=ST_MISMATCH)]
    p.append(ins(END, n0=32))
    return p


def loaddk(ps):
    k = R.PARAMS[ps][0]
    _, dkl, _ = R.sizes(ps)
    return [hash_(SHA3_256, IN + 384 * k, 384 * k + 32, out=HCHK, nout=32),
            ins(CMP, a0=HCHK, a1=IN + 768 * k + 32, n0=32),
            ins(CHK, md=F_DIFF, lit=ST_DK_BAD),
            ins(COPY, a0=IN, a1=KEY, n0=dkl),
            ins(END, n0=0)]


BUILDERS = [keygen, encaps, lambda ps: encaps(ps, True), decaps, lambda ps: decaps(ps, True), loaddk]


def assemble():
    """-> (list of instruction dicts, entry[set index][job]) with labels resolved"""
    rom = []
    entry = []
    for ps in SETS:
        row = []
        for b in BUILDERS:
            body = b(ps)
            base = len(rom)
            labels = {}
            out = []
            for i in body:
                if "label" in i:
                    labels[i["label"]] = base + len(out)
                if not i.get("pseudo"):
                    out.append(i)
            for i in out:
                if "to" in i:
                    i["a0"] = labels[i.pop("to")]
                i.pop("label", None)
            row.append(base)
            rom += out
        entry.append(row)
    return rom, entry


def listing():
    rom, entry = assemble()
    L = []
    for n, i in enumerate(rom):
        f = " ".join("%s=%x" % (k, v) for k, v in i.items() if v and k != "op")
        L.append("%4d %-6s %s" % (n, OPNAMES[i["op"]], f))
    return entry, L


if __name__ == "__main__":
    e, L = listing()
    print(e)
    print("\n".join(L))
    print(len(L), "instructions")

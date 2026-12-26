"""The boot ROM's C verifier (fw/hss_verify.h + fw/sb_hash.h, software SHA-256) on the PC, against
RFC 8554's test cases and the Python reference (sboot/host/hsslms.py) on our own signatures and
~800 altered ones: every signature the Python verifier accepts, the C one accepts, and every one it
refuses, C refuses (python3 -m pytest -q sboot/dv/test_hss_c.py).
Each message is also verified at byte offsets 1-3 (the streaming hash's unaligned paths)."""
import os
import random
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "host"))
import hsslms as H  # noqa: E402
from test_vectors import rfc  # noqa: E402

EXE = os.path.join(HERE, "build", "hss_host")


def build():
    src = [os.path.join(HERE, "hss_host.c"), os.path.join(ROOT, "..", "fw", "hss_verify.h"),
           os.path.join(ROOT, "..", "fw", "sb_hash.h")]
    if os.path.exists(EXE) and all(os.path.getmtime(EXE) > os.path.getmtime(s) for s in src):
        return
    os.makedirs(os.path.dirname(EXE), exist_ok=True)
    subprocess.run(["gcc", "-O2", "-Wall", "-Wextra", "-Wno-unused-function", "-fsanitize=address,undefined",
                    "-o", EXE, src[0]], check=True)


def run(cases):
    build()
    inp = "".join("%s %s %s\n" % (p.hex(), m.hex() or "-", s.hex() or "-") for p, m, s in cases)
    out = subprocess.run([EXE], input=inp, capture_output=True, text=True, check=True).stdout.split("\n")
    return [(int(l.split()[0]), bytes.fromhex(l.split()[1])) for l in out if l]


def test_rfc_cases():
    v = rfc()
    res = run([(v["tc1_pub"], v["tc1_msg"], v["tc1_sig"]), (v["tc2_pub"], v["tc2_msg"], v["tc2_sig"])])
    assert [r for r, _ in res] == [0, 0]


def mutants(pub, msg, sig, rnd, n):
    out = [(pub, msg, sig[:-1]), (pub, msg, sig + b"\0"), (pub, msg, sig[:4]), (pub, msg, b""),
           (pub, msg[:-1], sig), (pub, msg + b"\0", sig), (pub[:-1], msg, sig), (pub, b"", sig)]
    for _ in range(n):
        kind = rnd.randrange(4)
        if kind == 0:
            b = bytearray(sig)
            b[rnd.randrange(len(b))] ^= 1 << rnd.randrange(8)
            out.append((pub, msg, bytes(b)))
        elif kind == 1:
            b = bytearray(msg)
            b[rnd.randrange(len(b))] ^= 1 << rnd.randrange(8)
            out.append((pub, bytes(b), sig))
        elif kind == 2:
            b = bytearray(pub)
            b[rnd.randrange(len(b))] ^= 1 << rnd.randrange(8)
            out.append((bytes(b), msg, sig))
        else:   # a type or count field set to something else
            b = bytearray(sig)
            pos = rnd.choice([0, 4, 8, 11, 1100 % len(b)])
            b[pos:pos + 4] = rnd.randrange(1 << 32).to_bytes(4, "big")
            out.append((pub, msg, bytes(b)))
    return out


def test_against_python_reference():
    rnd = random.Random(4949)
    keys = [H.HssKey([(H.LMS[5], H.LMOTS[4])], b"\x01" * 32, b"\x02" * 16),
            H.HssKey([(H.LMS[5], H.LMOTS[3]), (H.LMS[5], H.LMOTS[4])], b"\x03" * 32, b"\x04" * 16)]
    v = rfc()
    cases = []
    for k in keys:
        for idx in (0, 7, 31):
            msg = rnd.randbytes(rnd.randrange(1, 300))
            cases.append((k.pub, msg, k.sign(msg, index=idx)))
    cases.append((v["tc1_pub"], v["tc1_msg"], v["tc1_sig"]))
    cases.append((v["tc2_pub"], v["tc2_msg"], v["tc2_sig"]))
    good = list(cases)
    for p, m, s in good:
        cases += mutants(p, m, s, rnd, 100)
    # an unsupported but valid parameter set (W2): Python accepts, the ROM refuses as PARAMS
    k2 = H.HssKey([(H.LMS[5], H.LMOTS[2])], b"\x05" * 32, b"\x06" * 16)
    cases.append((k2.pub, b"w2", k2.sign(b"w2", index=0)))
    res = run(cases)
    n_good = 0
    for (p, m, s), (r, q) in zip(cases[:-1], res[:-1]):
        assert r != 99, "result depends on the message's alignment"
        ref = H.hss_verify(p, m, s)
        assert (r == 0) == ref, (r, ref)
        if ref:
            n_good += 1
            # Q: the bottom level's message digest
            L = int.from_bytes(p[:4], "big")
            off = 4
            for _ in range(L - 1):
                off += H.lms_sig_len(s, off) + 56
            qq = int.from_bytes(s[off:off + 4], "big")
            low_pub = p[4:] if L == 1 else s[off - 56:off]
            assert q == H.lmots_message_digest(int.from_bytes(s[off + 4:off + 8], "big"), low_pub[8:24], qq,
                                               s[off + 8:off + 40], m)
    assert n_good >= len(good)
    assert res[-1][0] == 2
    assert len(cases) > 800

"""Checks sboot/host/hsslms.py against published test vectors (python3 -m pytest -q sboot/host).

  RFC 8554 Appendix F  Test Case 1 (HSS, 2 levels, LMS_SHA256_M32_H5 / LMOTS_SHA256_N32_W8) and
                       Test Case 2 (H10/W4 over H5/W8, with its private key: our key generation
                       must make the same public key and the same signature)
  NIST ACVP LMS        keyGen (SEED + I -> public key), sigGen (signatures that must verify),
                       sigVer (good and altered signatures, expected pass/fail); SP 800-208 SHA-256/192
                       types, so they test the n = 24 code paths
  (the SHA-256 vectors are for the hardware: sboot/dv/test_sha.py)
"""
import json
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
VEC = os.path.join(os.path.dirname(HERE), "vectors")
sys.path.insert(0, HERE)
import hsslms as H  # noqa: E402


def rfc():
    d = {}
    for line in open(os.path.join(VEC, "rfc8554_appendix_f.txt")):
        k, v = line.split()
        d[k] = bytes.fromhex(v)
    return d


def acvp():
    return json.load(open(os.path.join(VEC, "acvp_lms.json")))


def test_rfc_tc1_verifies():
    v = rfc()
    assert H.hss_verify(v["tc1_pub"], v["tc1_msg"], v["tc1_sig"])


def test_rfc_tc2_verifies():
    v = rfc()
    assert H.hss_verify(v["tc2_pub"], v["tc2_msg"], v["tc2_sig"])


def test_rfc_altered_fail():
    v = rfc()
    for tc in ("tc1", "tc2"):
        pub, msg, sig = v[tc + "_pub"], v[tc + "_msg"], v[tc + "_sig"]
        assert not H.hss_verify(pub, msg + b"x", sig)
        assert not H.hss_verify(pub, msg[:-1], sig)
        assert not H.hss_verify(pub, msg, sig[:-1])
        assert not H.hss_verify(pub, msg, sig + b"\0")
        for pos in (3, 10, 100, len(sig) // 2, len(sig) - 1):
            bad = bytearray(sig)
            bad[pos] ^= 0x01
            assert not H.hss_verify(pub, msg, bytes(bad)), (tc, pos)
        badpub = bytearray(pub)
        badpub[-1] ^= 0x80
        assert not H.hss_verify(bytes(badpub), msg, sig)


def test_rfc_tc2_keygen_and_sign():
    """Test Case 2 gives both trees' SEED and I: rebuild the keys, then the signature byte for byte
    (the RFC's C values are its own, so they are taken from the published signature)."""
    v = rfc()
    priv, pub, msg, sig = v["tc2_priv"], v["tc2_pub"], v["tc2_msg"], v["tc2_sig"]
    seed0, I0, seed1, I1 = priv[0:32], priv[32:48], priv[48:80], priv[80:96]
    top = H.LmsKey(H.LMS[6], H.LMOTS[3], I0, seed0)
    assert H.u32(2) + top.pub == pub
    low = H.LmsKey(H.LMS[5], H.LMOTS[4], I1, seed1)
    # the published signature: Nspk, sig[0] (top, q=3), pub[1], sig[1] (bottom, q=4)
    n0 = H.lms_sig_len(sig, 4)
    q0 = struct.unpack(">I", sig[4:8])[0]
    C0 = sig[12:44]
    pub1 = sig[4 + n0:4 + n0 + 56]
    assert pub1 == low.pub
    rest = sig[4 + n0 + 56:]
    q1 = struct.unpack(">I", rest[0:4])[0]
    C1 = rest[8:40]
    mine = H.u32(1) + top.sign(q0, low.pub, C0) + low.pub + low.sign(q1, msg, C1)
    assert mine == sig


def test_acvp_keygen():
    for g in acvp()["LMS-keyGen-1.0"]:
        lms, ots = H.lms_by_name(g["lmsMode"]), H.lmots_by_name(g["lmOtsMode"])
        for t in g["tests"]:
            k = H.LmsKey(lms, ots, bytes.fromhex(t["i"]), bytes.fromhex(t["seed"]))
            assert k.pub == bytes.fromhex(t["publicKey"]), t["tcId"]


def test_acvp_sigver():
    n = 0
    for g in acvp()["LMS-sigVer-1.0"]:
        pub = bytes.fromhex(g["publicKey"])
        for t in g["tests"]:
            ok = H.lms_verify(pub, bytes.fromhex(t["message"]), bytes.fromhex(t["signature"]))
            assert ok == t["testPassed"], (g["tgId"], t["tcId"], t.get("reason"))
            n += 1
    assert n == 8


def test_acvp_siggen_verify():
    for g in acvp()["LMS-sigGen-1.0"]:
        pub = bytes.fromhex(g["publicKey"])
        for t in g["tests"]:
            assert H.lms_verify(pub, bytes.fromhex(t["message"]), bytes.fromhex(t["signature"])), t["tcId"]


def test_own_hss_roundtrip():
    """Our signer, two levels of small trees: every signature verifies, the key counts up, and a
    signature doesn't verify for another message or under another key."""
    k = H.HssKey([(H.LMS[5], H.LMOTS[3]), (H.LMS[5], H.LMOTS[4])], b"\x11" * 32, b"\x22" * 16)
    other = H.HssKey([(H.LMS[5], H.LMOTS[3]), (H.LMS[5], H.LMOTS[4])], b"\x33" * 32, b"\x22" * 16)
    for idx in (0, 1, 31, 32, 1023):
        s = k.sign(b"image %d" % idx, index=idx)
        assert len(s) == k.sig_len()
        assert H.hss_verify(k.pub, b"image %d" % idx, s)
        assert not H.hss_verify(k.pub, b"image %d!" % idx, s)
        assert not H.hss_verify(other.pub, b"image %d" % idx, s)
    assert k.capacity == 1024

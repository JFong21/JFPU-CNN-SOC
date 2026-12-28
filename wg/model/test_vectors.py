"""The Python reference (wgref.py) against the published test vectors and against independent
libraries. The RTL tests (wg/dv) then check the hardware against wgref.py and these same files.

    python3 -m pytest -q wg/model/test_vectors.py
"""
import hashlib
import os
import random
import re

import pytest

import wgref as W

HERE = os.path.dirname(os.path.abspath(__file__))
VEC = os.path.join(HERE, 'vectors')


def records(name):
    """Parse a cryptography_vectors file: blank-line separated `KEY = value` records."""
    out, cur = [], {}
    for line in open(os.path.join(VEC, name)):
        line = line.strip()
        if line.startswith('#') or line.startswith('['):
            continue
        if not line:
            if cur:
                out.append(cur)
                cur = {}
            continue
        k, v = (s.strip() for s in line.split('=', 1))
        cur[k.upper()] = v
    if cur:
        out.append(cur)
    return out


def val(v):
    if v.startswith('"'):
        return v.strip('"').encode()
    return bytes.fromhex(v)


def h(s):
    return bytes.fromhex(re.sub(r'[\s:]', '', s))


# ------------------------------------------------------------------ RFC 8439 section 2 examples
KEY_00_1F = bytes(range(32))
KEY_80_9F = bytes(range(0x80, 0xA0))
SUNSCREEN = (b"Ladies and Gentlemen of the class of '99: If I could offer you only one tip for "
             b"the future, sunscreen would be it.")


def test_chacha20_block_2_3_2():
    out = W.chacha20_block(KEY_00_1F, 1, h('000000090000004a00000000'))
    assert out == h('10f1e7e4d13b5915500fdd1fa32071c4c7d1f4c733c068030422aa9ac3d46c4e'
                    'd2826446079faa0914c2d705d98b02a2b5129cd1de164eb9cbd083e8a2503c4e')


def test_chacha20_encrypt_2_4_2():
    ct = W.chacha20_xor(KEY_00_1F, 1, h('000000000000004a00000000'), SUNSCREEN)
    assert ct.hex().startswith('6e2e359a2568f98041ba0728dd0d6981e97e7aec1d4360c20a27afccfd9fae0b')
    assert ct.hex().endswith('874d')


def test_poly1305_2_5_2():
    key = h('85:d6:be:78:57:55:6d:33:7f:44:52:fe:42:d5:06:a8:01:03:80:8a:fb:0d:b2:fd:4a:bf:f6:af:41:49:f5:1b')
    tag = h('a8:06:1d:c1:30:51:36:c6:c2:2b:8b:af:0c:01:27:a9')
    msg = b'Cryptographic Forum Research Group'
    assert W.poly1305_mac(key, msg) == tag
    assert W.poly1305_limbs(key, msg) == tag


def test_poly1305_keygen_2_6_2():
    otk = W.chacha20_block(KEY_80_9F, 0, h('000000000001020304050607'))[:32]
    assert otk == h('8ad5a08b905f81cc815040274ab29471a833b637e3fd0da508dbb8e2fdd1a646')


# ------------------------------------------------------------------ the vector files
@pytest.mark.parametrize('r', records('chacha20_rfc7539.txt'), ids=lambda r: r['COUNT'])
def test_chacha20_file(r):
    ct = W.chacha20_xor(val(r['KEY']), int(r['INITIAL_BLOCK_COUNTER']), val(r['NONCE']),
                        val(r['PLAINTEXT']))
    assert ct == val(r['CIPHERTEXT'])


@pytest.mark.parametrize('r', records('poly1305_rfc7539.txt'), ids=lambda r: r['COUNT'])
def test_poly1305_file(r):
    key, msg = val(r['KEY']), val(r['MSG'])
    assert W.poly1305_mac(key, msg) == val(r['TAG'])
    assert W.poly1305_limbs(key, msg) == val(r['TAG'])


AEAD = records('aead_boringssl.txt')


@pytest.mark.parametrize('r', AEAD, ids=lambda r: r['COUNT'])
def test_aead_boringssl(r):
    key, nonce, pt, ad = val(r['KEY']), val(r['NONCE']), val(r['IN']), val(r['AD'])
    ct = val(r['CT']) + val(r['TAG'])
    if len(nonce) != 12:
        pytest.skip('64-bit nonce variant')
    assert W.aead_encrypt(key, nonce, pt, ad) == ct
    assert W.aead_decrypt(key, nonce, ct, ad) == pt
    bad = bytearray(ct)
    bad[-1] ^= 1
    assert W.aead_decrypt(key, nonce, bytes(bad), ad) is None


@pytest.mark.parametrize('r', records('aead_openssl.txt'), ids=lambda r: r['COUNT'])
def test_aead_openssl(r):
    key, iv = val(r['KEY']), val(r['IV'])
    pt, ad, ct, tag = val(r['PLAINTEXT']), val(r['AAD']), val(r['CIPHERTEXT']), val(r['TAG'])
    if len(iv) != 12:
        pytest.skip('other nonce size')
    got = W.aead_decrypt(key, iv, ct + tag, ad)
    if r.get('RESULT') == 'CIPHERFINAL_ERROR':
        assert got is None
    else:
        assert got == pt and W.aead_encrypt(key, iv, pt, ad) == ct + tag


@pytest.mark.parametrize('r', records('x25519_rfc7748.txt'), ids=lambda r: r['COUNT'])
def test_x25519_file(r):
    assert W.x25519(val(r['INPUT_SCALAR']), val(r['INPUT_U'])) == val(r['OUTPUT_U'])


def test_x25519_dh_6_1():
    a = h('77076d0a7318a57d3c16c17251b26645df4c2f87ebc0992ab177fba51db92c2a')
    b = h('5dab087e624a8a4b79e17f8b83800ee66f3bb1292618b6fd1c2f8b27ff88e0eb')
    assert W.x25519_pub(a) == h('8520f0098930a754748b7ddcb43ef75a0dbf3a0d26381af4eba4a98eaa9b4e6a')
    assert W.x25519_pub(b) == h('de9edb7d7b7dc1b4d35b61c2ece435373f8343c85b78674dadfc7e146f882b4f')
    s = h('4a5d9d5ba4ce2de1728e3bf480350f25e07e21c947d19e3376f09b3c1e161742')
    assert W.x25519(a, W.x25519_pub(b)) == s == W.x25519(b, W.x25519_pub(a))


def test_x25519_iterated_5_2():
    k = u = W.X25519_BASE
    for i in range(1000):
        k, u = W.x25519(k, u), k
        if i == 0:
            assert k == h('422c8e7a6227d7bca1350b3e2bb7279f7897b87bb6854b783c60e80311ae3079')
    assert k == h('684cf59ba83309552800ef566f2f4d3c1c3887c49360e3875f2eb94d99532c51')


@pytest.mark.parametrize('r', records('blake2s.txt'), ids=lambda r: r['LEN'])
def test_blake2s_file(r):
    msg = val(r['MSG'])[:int(r['LEN']) // 8]
    assert W.blake2s(msg) == val(r['MD'])


# ------------------------------------------------------------------ against independent libraries
def test_against_libraries():
    from cryptography.hazmat.primitives.ciphers.aead import ChaCha20Poly1305
    from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey, X25519PublicKey
    from cryptography.hazmat.primitives import serialization as S
    rng = random.Random(1)
    raw = dict(encoding=S.Encoding.Raw, format=S.PublicFormat.Raw)
    for n in list(range(0, 70)) + [127, 128, 129, 1420, 1436]:
        key, nonce = rng.randbytes(32), rng.randbytes(12)
        pt, ad = rng.randbytes(n), rng.randbytes(rng.choice([0, 1, 12, 32]))
        assert W.aead_encrypt(key, nonce, pt, ad) == ChaCha20Poly1305(key).encrypt(nonce, pt, ad)
        assert W.blake2s(pt) == hashlib.blake2s(pt).digest()
        k16 = rng.randbytes(32)
        assert W.MAC(k16, pt) == hashlib.blake2s(pt, digest_size=16, key=k16).digest()
    for _ in range(10):
        a, b = rng.randbytes(32), rng.randbytes(32)
        pa = X25519PrivateKey.from_private_bytes(a)
        pb = X25519PublicKey.from_public_bytes(W.x25519_pub(b))
        assert W.x25519_pub(a) == pa.public_key().public_bytes(**raw)
        assert W.x25519(a, W.x25519_pub(b)) == pa.exchange(pb)


def test_hmac_kdf():
    import hmac
    rng = random.Random(2)
    for _ in range(20):
        k, m = rng.randbytes(32), rng.randbytes(rng.randrange(100))
        assert W.HMAC(k, m) == hmac.new(k, m, hashlib.blake2s).digest()


def test_xchacha_hchacha():
    # draft-irtf-cfrg-xchacha-03 2.2.1
    key = bytes(range(32))
    nonce = h('000000090000004a0000000031415927')
    assert W.hchacha20(key, nonce) == h('82413b4227b27bfed30e42508a877d73a0f9e4d58a74a853c12ec41326d3ecdc')


def test_handshake_and_transport():
    rng = random.Random(3)
    si, sr = rng.randbytes(32), rng.randbytes(32)
    pi, pr = W.x25519_pub(si), W.x25519_pub(sr)
    hs = W.Handshake(si, pi, pr)
    m1 = W.create_initiation(hs, 0x11223344, rng.randbytes(32), W.tai64n(1e9))
    assert len(m1) == W.INIT_LEN
    st = W.consume_initiation(sr, pr, m1)
    assert st and st['peer_pub'] == pi and st['timestamp'] == W.tai64n(1e9)
    m2, rs, rr = W.create_response(st, sr, 0x55667788, rng.randbytes(32))
    idx, is_, ir = W.consume_response(hs, m2)
    assert idx == 0x55667788 and is_ == rr and ir == rs
    pkt = rng.randbytes(84)
    msg = W.data_message(0x55667788, 0, is_, pkt)
    assert W.open_data(msg, rr)[2][:84] == pkt
    bad = bytearray(m1)
    bad[50] ^= 1
    assert W.consume_initiation(sr, pr, bytes(bad)) is None   # mac1 fails first


def test_replay_window():
    w = W.ReplayWindow(64)
    seen = set()
    rng = random.Random(4)
    top = 0
    for _ in range(5000):
        c = max(0, top + rng.randrange(-80, 20))
        ok = w.check(c)
        expect = c not in seen and (not seen or c > max(seen) or max(seen) - c < 64)
        assert ok == expect, (c, top)
        if ok:
            w.update(c)
            seen.add(c)
            top = max(top, c)

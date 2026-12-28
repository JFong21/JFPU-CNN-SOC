"""The firmware's software crypto (fw/wg_crypto.h), built for the PC, against the published
vectors and the Python reference (wgref.py).

    python3 -m pytest -q wg/dv/test_fw_crypto.py
"""
import os
import random
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'model'))
import wgref as W                 # noqa: E402
import test_vectors as V          # noqa: E402

EXE = os.path.join(HERE, 'sim_build', 'fw_crypto_host')


@pytest.fixture(scope='module')
def fw():
    os.makedirs(os.path.dirname(EXE), exist_ok=True)
    subprocess.run(['cc', '-O2', '-Wall', '-Wextra', '-Wno-unused-function', '-o', EXE,
                    os.path.join(HERE, 'host', 'fw_crypto_host.c')], check=True)
    p = subprocess.Popen([EXE], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def call(*args):
        p.stdin.write(' '.join(a if isinstance(a, str) else (a.hex() or '-') for a in args) + '\n')
        p.stdin.flush()
        return p.stdout.readline().strip()
    yield call
    p.stdin.close()
    p.wait()


def test_vectors(fw):
    for r in V.records('blake2s.txt'):
        msg = V.val(r['MSG'])[:int(r['LEN']) // 8]
        assert fw('hash', msg) == r['MD'].lower()
    for r in V.records('poly1305_rfc7539.txt'):
        assert fw('poly', V.val(r['KEY']), V.val(r['MSG'])) == r['TAG'].lower()
    n = 0
    for r in V.AEAD:
        key, nonce, pt, ad = V.val(r['KEY']), V.val(r['NONCE']), V.val(r['IN']), V.val(r['AD'])
        if len(nonce) != 12 or len(pt) > 1500:
            continue
        ct = V.val(r['CT']) + V.val(r['TAG'])
        assert fw('sealn', key, nonce, ad, pt) == ct.hex()
        assert fw('openn', key, nonce, ad, ct) == (pt.hex() if pt else '')
        n += 1
    assert n > 50


def test_random_vs_model(fw):
    rng = random.Random(7)
    for _ in range(300):
        k = rng.randbytes(32)
        m = rng.randbytes(rng.randrange(0, 200))
        assert fw('hash', m) == W.HASH(m).hex()
        assert fw('mac', k, m) == W.MAC(k, m).hex()
        assert fw('hmac', k, m) == W.HMAC(k, m).hex()
        assert fw('kdf3', k, m) == ' '.join(x.hex() for x in W.KDF(3, k, m))
        ctr, aad = rng.getrandbits(64), rng.randbytes(rng.choice([0, 32]))
        ct = W.aead_encrypt(k, W.wg_nonce(ctr), m, aad)
        assert fw('seal', k, '%x' % ctr, aad, m) == ct.hex()
        assert fw('open', k, '%x' % ctr, aad, ct) == m.hex()
        bad = bytearray(ct)
        bad[rng.randrange(len(bad))] ^= 1
        assert fw('open', k, '%x' % ctr, aad, bytes(bad)) == 'fail'

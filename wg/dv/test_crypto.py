"""The crypto blocks against the published test vectors and the Python reference (wgref.py).

    make -C wg/dv chacha poly aead
"""
import os
import random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, ReadOnly

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'model'))
import wgref as W                       # noqa: E402
import test_vectors as V                # noqa: E402

SEED = int(os.environ.get('SEED', '1'))


def le(b):
    return int.from_bytes(b, 'little')


async def reset(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units='ns').start())
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 1)


async def wait_done(dut, limit=100000):
    for n in range(limit):
        await RisingEdge(dut.clk)
        await ReadOnly()
        if dut.done.value:
            await RisingEdge(dut.clk)
            return n
    raise AssertionError('no done')


# ------------------------------------------------------------------ chacha20_core
async def cc_block(dut, key, ctr, nonce):
    dut.key.value = le(key)
    dut.counter.value = ctr
    dut.nonce.value = le(nonce)
    dut.start.value = 1
    await RisingEdge(dut.clk)
    dut.start.value = 0
    n = await wait_done(dut)
    return int(dut.ks.value).to_bytes(64, 'little'), n


@cocotb.test()
async def test_chacha_rfc(dut):
    await reset(dut)
    dut.start.value = 0
    ks, n = await cc_block(dut, V.KEY_00_1F, 1, V.h('000000090000004a00000000'))
    assert ks == W.chacha20_block(V.KEY_00_1F, 1, V.h('000000090000004a00000000'))
    assert ks.hex().startswith('10f1e7e4d13b5915'), ks.hex()
    dut._log.info(f'block in {n + 1} clocks after start')
    # Appendix A.2 (as cryptography_vectors lays it out): every block of every message
    for r in V.records('chacha20_rfc7539.txt'):
        key, nonce, ctr0 = V.val(r['KEY']), V.val(r['NONCE']), int(r['INITIAL_BLOCK_COUNTER'])
        pt, ct = V.val(r['PLAINTEXT']), V.val(r['CIPHERTEXT'])
        for i in range(0, len(pt), 64):
            ks, _ = await cc_block(dut, key, ctr0 + i // 64, nonce)
            assert bytes(a ^ b for a, b in zip(pt[i:i + 64], ks)) == ct[i:i + 64]
    rng = random.Random(SEED)
    for _ in range(200):
        key, nonce, ctr = rng.randbytes(32), rng.randbytes(12), rng.getrandbits(32)
        ks, _ = await cc_block(dut, key, ctr, nonce)
        assert ks == W.chacha20_block(key, ctr, nonce)


# ------------------------------------------------------------------ poly1305_core
async def poly(dut, key, msg):
    dut.key.value = le(key)
    dut.init.value = 1
    await RisingEdge(dut.clk)
    dut.init.value = 0
    ref = W.Poly1305Limbs(key)
    for i in range(0, len(msg), 16):
        blk = msg[i:i + 16]
        dut.m.value = le(blk.ljust(16, b'\0'))
        dut.len.value = len(blk)
        dut.blk.value = 1
        await RisingEdge(dut.clk)
        dut.blk.value = 0
        await RisingEdge(dut.clk)
        while dut.busy.value:
            await RisingEdge(dut.clk)
        ref.block(blk.ljust(16, b'\0'), len(blk))
        h = sum(int(dut.h[k].value) << (26 * k) for k in range(5))
        assert h == ref.trace[-1], f'h after block {i // 16}'
    dut.fin.value = 1
    await RisingEdge(dut.clk)
    dut.fin.value = 0
    await wait_done(dut)
    return int(dut.tag.value).to_bytes(16, 'little')


@cocotb.test()
async def test_poly_rfc(dut):
    await reset(dut)
    for s in ('init', 'blk', 'fin'):
        getattr(dut, s).value = 0
    key = V.h('85d6be7857556d337f4452fe42d506a80103808afb0db2fd4abff6af4149f51b')
    assert await poly(dut, key, b'Cryptographic Forum Research Group') == \
        V.h('a8061dc1305136c6c22b8baf0c0127a9')
    for r in V.records('poly1305_rfc7539.txt'):
        assert await poly(dut, V.val(r['KEY']), V.val(r['MSG'])) == V.val(r['TAG']), r['COUNT']
    rng = random.Random(SEED)
    # random keys and messages, and the edge cases: r and h near 2^130, all-ones blocks
    for t in range(150):
        key = rng.randbytes(32) if t % 3 else bytes([0xFF] * 32)
        msg = rng.randbytes(rng.randrange(0, 100)) if t % 5 else bytes([0xFF] * rng.randrange(1, 80))
        assert await poly(dut, key, msg) == W.poly1305_mac(key, msg)


# ------------------------------------------------------------------ wg_aead
async def buf_write(dut, base, data):
    data = data + b'\0' * (-len(data) % 4)
    for i in range(0, len(data), 4):
        dut.t_we.value = 1
        dut.t_addr.value = base + i // 4
        dut.t_wdata.value = le(data[i:i + 4])
        await RisingEdge(dut.clk)
    dut.t_we.value = 0


async def buf_read(dut, base, n):
    out = b''
    for i in range((n + 3) // 4):
        dut.t_addr.value = base + i
        await RisingEdge(dut.clk)
        await ReadOnly()
        out += int(dut.t_rdata.value).to_bytes(4, 'little')
        await RisingEdge(dut.clk)
    return out[:n]


async def aead(dut, enc, key, nonce, text, aad=b'', aad_base=0, dat_base=None):
    if dat_base is None:
        dat_base = aad_base + (len(aad) + 15) // 16 * 4 + 4
    await buf_write(dut, aad_base, aad)
    await buf_write(dut, dat_base, text)
    dut.enc.value = enc
    dut.key.value = le(key)
    dut.nonce.value = le(nonce)
    dut.aad_base.value = aad_base
    dut.aad_len.value = len(aad)
    dut.dat_base.value = dat_base
    dut.dat_len.value = len(text)
    dut.start.value = 1
    await RisingEdge(dut.clk)
    dut.start.value = 0
    n = await wait_done(dut)
    out = await buf_read(dut, dat_base, len(text))
    return out, int(dut.tag.value).to_bytes(16, 'little'), n


@cocotb.test()
async def test_aead_vectors(dut):
    await reset(dut)
    dut.start.value = 0
    dut.t_we.value = 0
    n_ok = 0
    for r in V.AEAD:
        key, nonce, pt, ad = V.val(r['KEY']), V.val(r['NONCE']), V.val(r['IN']), V.val(r['AD'])
        if len(nonce) != 12 or len(pt) > 1400 or len(ad) > 256:
            continue
        ct, tag = V.val(r['CT']), V.val(r['TAG'])
        got, gtag, _ = await aead(dut, 1, key, nonce, pt, ad)
        assert got == ct and gtag == tag, f"encrypt vector {r['COUNT']}"
        got, gtag, _ = await aead(dut, 0, key, nonce, ct, ad)
        assert got == pt and gtag == tag, f"decrypt vector {r['COUNT']}"
        n_ok += 1
    for r in V.records('aead_openssl.txt'):
        key, iv, ad, ct = V.val(r['KEY']), V.val(r['IV']), V.val(r['AAD']), V.val(r['CIPHERTEXT'])
        got, gtag, _ = await aead(dut, 0, key, iv, ct, ad)
        good = gtag == V.val(r['TAG'])
        assert good == (r.get('RESULT') != 'CIPHERFINAL_ERROR')
        if good:
            assert got == V.val(r['PLAINTEXT'])
        n_ok += 1
    dut._log.info(f'{n_ok} published vectors pass')


@cocotb.test()
async def test_aead_wireguard(dut):
    """Transport-data shapes: no AAD, 64-bit counter nonce, lengths 0..1440 step 16 and odd."""
    await reset(dut)
    dut.start.value = 0
    dut.t_we.value = 0
    rng = random.Random(SEED)
    lens = [0, 16, 32, 48, 64, 80, 96, 112, 128, 144, 1424, 1440] + \
           [rng.randrange(1, 300) for _ in range(20)]
    for n in lens:
        key, ctr = rng.randbytes(32), rng.getrandbits(64)
        pt = rng.randbytes(n)
        ref = W.aead_encrypt(key, W.wg_nonce(ctr), pt)
        got, tag, clocks = await aead(dut, 1, key, W.wg_nonce(ctr), pt, dat_base=0)
        assert got + tag == ref, n
        if n == 1440:
            dut._log.info(f'1440 bytes sealed in {clocks} clocks ({1440 / clocks:.2f} B/clock)')

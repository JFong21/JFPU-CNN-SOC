"""x25519_core against RFC 7748 (5.2 vectors, 6.1 key exchange) and against wgref.x25519 on random inputs, including u >= p and the low-order points.

    make -C wg/dv x25519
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
N_RANDOM = int(os.environ.get('N_RANDOM', '12'))


async def x25519(dut, k, u):
    dut.scalar.value = int.from_bytes(k, 'little')
    dut.u.value = int.from_bytes(u, 'little')
    dut.start.value = 1
    await RisingEdge(dut.clk)
    dut.start.value = 0
    n = 0
    while True:
        await RisingEdge(dut.clk)
        await ReadOnly()
        n += 1
        if dut.done.value:
            break
    out = int(dut.out.value).to_bytes(32, 'little')
    await RisingEdge(dut.clk)
    return out, n


@cocotb.test()
async def test_x25519(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units='ns').start())
    dut.rst_n.value = 0
    dut.start.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)
    cycles = set()
    for r in V.records('x25519_rfc7748.txt'):
        out, n = await x25519(dut, V.val(r['INPUT_SCALAR']), V.val(r['INPUT_U']))
        assert out == V.val(r['OUTPUT_U']), r['COUNT']
        cycles.add(n)
    dut._log.info(f'RFC 7748 5.2: 3 vectors, {n} clocks each')
    a = V.h('77076d0a7318a57d3c16c17251b26645df4c2f87ebc0992ab177fba51db92c2a')
    b = V.h('5dab087e624a8a4b79e17f8b83800ee66f3bb1292618b6fd1c2f8b27ff88e0eb')
    pa, n = await x25519(dut, a, W.X25519_BASE)
    pb, n = await x25519(dut, b, W.X25519_BASE)
    assert pa == V.h('8520f0098930a754748b7ddcb43ef75a0dbf3a0d26381af4eba4a98eaa9b4e6a')
    sa, n = await x25519(dut, a, pb)
    sb, n = await x25519(dut, b, pa)
    assert sa == sb == V.h('4a5d9d5ba4ce2de1728e3bf480350f25e07e21c947d19e3376f09b3c1e161742')
    cycles.add(n)
    dut._log.info('RFC 7748 6.1: Alice and Bob agree')
    rng = random.Random(SEED)
    # u values: random, >= p (non-canonical: reduced), top bit set (masked), 0 and 1 (low order)
    P = W.P25519
    us = [rng.randbytes(32) for _ in range(N_RANDOM)]
    us += [(P + 3).to_bytes(32, 'little'), (P).to_bytes(32, 'little'), bytes(32),
           (1).to_bytes(32, 'little'), bytes([0xFF] * 32)]
    for u in us:
        k = rng.randbytes(32)
        out, n = await x25519(dut, k, u)
        assert out == W.x25519(k, u), u.hex()
        cycles.add(n)
    assert len(cycles) == 1, f'time depends on the input: {cycles}'
    dut._log.info(f'{len(us)} random/edge inputs match wgref; every run {n} clocks')

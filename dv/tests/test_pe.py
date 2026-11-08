"""PE: exhaustive int8 x int8, accumulation, bias load, 32-bit wraparound."""
import cocotb
from cocotb.triggers import RisingEdge, FallingEdge

from common import start_clock, s8, s32, seed


async def step(dut):
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)


@cocotb.test()
async def test_exhaustive(dut):
    """every (a, b) pair once; acc must track bias + sum of products exactly"""
    await start_clock(dut, reset=False)
    dut.a_in.value = 0
    dut.b_in.value = 0
    dut.load.value = 1
    dut.bias.value = 12345
    await step(dut)
    dut.load.value = 0
    await step(dut)                               # prod register now holds 0*0
    want = 12345
    prev = (0, 0)
    for a in range(-128, 128):
        for b in range(-128, 128):
            dut.a_in.value = a & 0xFF
            dut.b_in.value = b & 0xFF
            await step(dut)
            assert s8(dut.a_out.value.integer) == a and s8(dut.b_out.value.integer) == b
            want = s32(want + prev[0] * prev[1])
            got = s32(dut.acc.value.integer)
            assert got == want, f'a={prev[0]} b={prev[1]}: acc {got} want {want}'
            prev = (a, b)


@cocotb.test()
async def test_bias_load_and_wrap(dut):
    """load overrides the accumulate in the same cycle; the accumulator wraps at 32 bits"""
    rng = seed()
    await start_clock(dut, reset=False)
    for trial in range(200):
        bias = rng.choice([0x7FFFFFFF, -0x80000000, 0, -1, rng.randrange(-(1 << 31), 1 << 31)])
        dut.load.value = 1
        dut.bias.value = bias & 0xFFFFFFFF
        dut.a_in.value = rng.randrange(256)       # products in flight must not leak into the load
        dut.b_in.value = rng.randrange(256)
        await step(dut)
        assert s32(dut.acc.value.integer) == bias
        dut.load.value = 0
        a, b = rng.randrange(-128, 128), rng.randrange(-128, 128)
        prod_inflight = s8(dut.a_out.value.integer) * s8(dut.b_out.value.integer)
        dut.a_in.value = a & 0xFF
        dut.b_in.value = b & 0xFF
        await step(dut)
        want = s32(bias + prod_inflight)
        assert s32(dut.acc.value.integer) == want
        dut.a_in.value = 0
        dut.b_in.value = 0
        await step(dut)
        want = s32(want + a * b)
        assert s32(dut.acc.value.integer) == want

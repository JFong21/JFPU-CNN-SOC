"""Requant: random acc/M/S plus every edge the spec lists, against intmodel.requant."""
import numpy as np
import cocotb
from cocotb.triggers import RisingEdge, FallingEdge

from common import start_clock, seed, s8
import intmodel as im

LATENCY = 4


def cases(rng):
    edges_acc = [0, 1, -1, 2**31 - 1, -2**31, 127, 128, -128, -129, 2**20, -2**20]
    out = []
    for S in [0, 1, 2, 15, 30, 31]:
        for M in [0, 1, 0x7FFF, 0xFFFF, 43384]:
            for a in edges_acc:
                for relu in (0, 1):
                    out.append((a, M, S, relu))
    # exact .5 ties, positive and negative: acc*M = (2q+1) * 2^(S-1)
    for S in [1, 2, 5, 16, 24]:
        for q in range(-200, 200):
            out.append(((2 * q + 1) << (S - 1), 1, S, rng.randrange(2)))
    # saturation both ends, and just inside
    for S in [8, 20]:
        for y in [126, 127, 128, 129, 1000, -127, -128, -129, -1000]:
            out.append((y << S, 1, S, 0))
            out.append(((y << S) - 1, 1, S, 1))
    for _ in range(20000):
        S = rng.randrange(32)
        out.append((rng.randrange(-2**31, 2**31), rng.randrange(1 << 16), S, rng.randrange(2)))
    return out


@cocotb.test()
async def test_requant(dut):
    rng = seed()
    await start_clock(dut, reset=False)
    todo = cases(rng)
    # group by (M, S, relu) since the config is static per run in the engine; within a
    # group stream one acc per cycle
    todo = [c for c in todo if -2**31 <= c[0] < 2**31]       # acc is int32
    groups = {}
    for a, M, S, relu in todo:
        groups.setdefault((M, S, relu), []).append(a)
    hits = {'sat_hi': 0, 'sat_lo': 0, 'relu0': 0}
    n = 0
    for (M, S, relu), accs in groups.items():
        dut.m.value = M
        dut.s.value = S
        dut.relu.value = relu
        want = im.requant(np.array(accs, dtype=np.int64), M, S, bool(relu)).tolist()
        got = []
        for t in range(len(accs) + LATENCY):
            if t < len(accs):
                dut.acc.value = accs[t] & 0xFFFFFFFF
                dut.in_valid.value = 1
            else:
                dut.in_valid.value = 0
            await RisingEdge(dut.clk)
            await FallingEdge(dut.clk)
            if dut.out_valid.value == 1:
                got.append(s8(dut.y.value.integer))
        assert got == want, (f'M={M} S={S} relu={relu}: first bad at '
                             f'{next(i for i in range(len(want)) if got[i] != want[i])}')
        hits['sat_hi'] += want.count(127)
        hits['sat_lo'] += want.count(-128)
        hits['relu0'] += want.count(0) if relu else 0
        n += len(accs)
    cocotb.log.info(f'{n} requant cases ok, coverage {hits}')
    assert all(hits.values())

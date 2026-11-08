"""8x8 array with skew: random A (8 x K), B (K x 8) must give bias + A @ B exactly."""
import numpy as np
import cocotb
from cocotb.triggers import RisingEdge, FallingEdge

from common import start_clock, seed, pack_bytes, s32

N = 8
LATENCY = 2 * (N - 1) + 2


async def step(dut):
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)


def read_acc(dut):
    v = dut.acc_flat.value.integer
    return np.array([[s32(v >> (32 * (N * i + j))) for j in range(N)] for i in range(N)], dtype=np.int64)


async def run_tile(dut, A, B, bias):
    """A: [8][K] act per row, B: [K][8] weight per column. Returns acc after the tile."""
    K = A.shape[1]
    dut.act.value = 0
    dut.wt.value = 0
    dut.bias_flat.value = sum((int(b) & 0xFFFFFFFF) << (32 * j) for j, b in enumerate(bias))
    dut.load.value = 1
    await step(dut)
    dut.load.value = 0
    for k in range(K):
        dut.act.value = pack_bytes(A[:, k])
        dut.wt.value = pack_bytes(B[k, :])
        await step(dut)
    dut.act.value = 0
    dut.wt.value = 0
    # the last input was presented in cycle t; it is accumulated everywhere from cycle
    # t+LATENCY. Read one cycle before that (must still be incomplete, so LATENCY is
    # tight) and at t+LATENCY.
    for _ in range(LATENCY - 2):
        await step(dut)
    early = read_acc(dut)
    await step(dut)
    return early, read_acc(dut)


def expect(A, B, bias):
    acc = A.astype(np.int64) @ B.astype(np.int64) + np.asarray(bias, dtype=np.int64)[None, :]
    return ((acc + (1 << 31)) % (1 << 32)) - (1 << 31)


@cocotb.test()
async def test_random_tiles(dut):
    rng = seed()
    nrng = np.random.default_rng(rng.randrange(1 << 30))
    await start_clock(dut, reset=False)
    Ks = [1, 9, 72, 400] + [rng.randrange(1, 120) for _ in range(12)]
    for K in Ks:
        kind = rng.choice(['rand', 'max', 'min', 'mixed'])
        if kind == 'max':
            A = np.full((N, K), 127); B = np.full((K, N), 127)
        elif kind == 'min':
            A = np.full((N, K), -128); B = np.full((K, N), -128)
        else:
            A = nrng.integers(-128, 128, (N, K)); B = nrng.integers(-128, 128, (K, N))
        bias = nrng.integers(-(1 << 20), 1 << 20, N)
        early, got = await run_tile(dut, A, B, bias)
        want = expect(A, B, bias)
        assert (got == want).all(), f'K={K} {kind}: mismatch at {np.argwhere(got != want)[:4].tolist()}'
        if K > 1 and A[N - 1, K - 1] * B[K - 1, N - 1] != 0:
            assert early[N - 1, N - 1] != want[N - 1, N - 1], 'LATENCY is not tight'
        cocotb.log.info(f'K={K} {kind} ok')


@cocotb.test()
async def test_back_to_back(dut):
    """tiles one after another with only the LATENCY gap between them, like the engine"""
    rng = seed()
    nrng = np.random.default_rng(rng.randrange(1 << 30))
    await start_clock(dut, reset=False)
    for _ in range(20):
        K = rng.randrange(1, 30)
        A = nrng.integers(-128, 128, (N, K)); B = nrng.integers(-128, 128, (K, N))
        bias = nrng.integers(-1000, 1000, N)
        _, got = await run_tile(dut, A, B, bias)
        assert (got == expect(A, B, bias)).all()

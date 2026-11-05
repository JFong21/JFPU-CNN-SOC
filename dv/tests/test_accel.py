"""accel_top driven by a Wishbone BFM, no CPU.

  test_layers         load weights/bias/image over the bus, run conv1, conv2, fc on
                      the real network; every output byte-exact vs the golden dumps
  test_random_shapes  random legal shapes, data, M/S/RELU and buffer directions; the
                      output vs intmodel, the AGU's read stream vs the spec 6.3 loop
                      nest, and every writeback's address and mask
  test_errors         rejected descriptors set ERR with DONE and write nothing
  test_status         DONE clears on START, SOFT_RST stops a run
"""
import os
import numpy as np
import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, ReadOnly

from common import start_clock, seed, s32
from wb_bfm import WbMaster
import intmodel as im
from netdef import layout, pack_weights

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
CSR, ACT = 0x11000000, [0x12000000, 0x13000000]
WBUF, BIAS = 0x14000000, 0x16000000


def desc_regs(H, W, C, KH, KW, Cout, in_buf, out_buf, raw, w_base, b_base, M, S, relu):
    return {0x10: H | W << 8 | C << 16, 0x14: KH | KW << 4 | Cout << 8,
            0x18: in_buf | out_buf << 1 | raw << 2, 0x1C: w_base, 0x20: b_base,
            0x24: M, 0x28: S | relu << 8}


async def run(bus, dut, regs, max_cycles=200000):
    for off, v in regs.items():
        await bus.write(CSR + off, v)
    await bus.write(CSR + 0x00, 1)
    st = await bus.read(CSR + 0x04)
    assert st & 1 and not st & 2, f'STATUS right after START = {st:#x}'
    for _ in range(max_cycles):
        st = await bus.read(CSR + 0x04)
        if st & 2:
            return st, await bus.read(CSR + 0x08)
    raise AssertionError('accelerator never finished')


async def load_weights(bus, words64, base=0):
    for i, w in enumerate(words64):
        await bus.write(WBUF + 8 * (base + i), w & 0xFFFFFFFF)
        await bus.write(WBUF + 8 * (base + i) + 4, w >> 32)


async def load_bias(bus, vals, base=0):
    for i, v in enumerate(vals):
        await bus.write(BIAS + 4 * (base + i), int(v) & 0xFFFFFFFF)


def as_bytes(t):
    return np.asarray(t, dtype=np.int8).astype(np.uint8).tobytes()


@cocotb.test()
async def test_layers(dut):
    await start_clock(dut)
    bus = WbMaster(dut)
    params = im.load_params(os.path.join(ROOT, 'ml', 'build', 'qparams.npz')) \
        if os.path.exists(os.path.join(ROOT, 'ml', 'build', 'qparams.npz')) else None
    g = np.load(os.path.join(ROOT, 'golden', 'golden.npz'))
    # weights and bias from the exported hex, over the bus
    wh = [int(l, 16) for l in open(os.path.join(ROOT, 'mem', 'weights.hex'))]
    bh = [int(l, 16) for l in open(os.path.join(ROOT, 'mem', 'bias.hex'))]
    await load_weights(bus, wh)
    await load_bias(bus, bh)
    lay = layout()
    qp = np.load(os.path.join(ROOT, 'ml', 'build', 'qparams.npz'))
    n_img = int(os.environ.get('N_IMAGES') or 3)
    for i in range(n_img):
        src = g[f'img{i}_input']
        for L in lay:
            n = L['name']
            await bus.write_bytes(ACT[0], as_bytes(src))
            regs = desc_regs(L['H'], L['W'], L['C'], L['KH'], L['KW'], L['Cout'], 0, 1, int(L['raw']),
                             L['W_BASE'], L['B_BASE'], int(qp.get(n + '_M', 0)), int(qp.get(n + '_S', 0)),
                             int(L['relu']))
            st, cyc = await run(bus, dut, regs)
            assert not st & 4, f'{n}: ERR'
            if L['raw']:
                got = [s32(await bus.read(CSR + 0x40 + 4 * f)) for f in range(L['Cout'])]
                assert got == g[f'img{i}_scores'].tolist(), f'img {i} {n}: scores {got}'
            else:
                want = as_bytes(g[f'img{i}_{n}'])
                got = await bus.read_bytes(ACT[1], len(want))
                assert got == want, f'img {i} {n}: first bad byte {next(k for k in range(len(want)) if got[k] != want[k])}'
                src = g[f'img{i}_{n}_pool']
            dut._log.info(f'img {i} {n}: exact, {cyc} cycles')


class Monitor:
    """Records the engine's read stream and its writebacks."""
    def __init__(self, dut):
        self.dut = dut
        self.reads, self.writes = [], []
        self.on = True
        cocotb.start_soon(self._run())

    async def _run(self):
        e = self.dut.u_engine
        while self.on:
            await RisingEdge(self.dut.clk)
            await ReadOnly()
            if e.act_rd_en.value == 1:
                self.reads.append((e.act_rd_addr.value.integer, e.wt_rd_addr.value.integer))
            if e.act_wr_en.value == 1:
                self.writes.append((e.act_wr_addr.value.integer, e.act_wr_mask.value.integer))


def agu_expect(H, W, C, KH, KW, Cout, w_base):
    """Spec 6.3's loop nest: the (act addr, weight addr) stream and the writes."""
    Ho, Wo = H - KH + 1, W - KW + 1
    K = C * KH * KW
    n_nt = (Cout + 7) // 8
    reads, writes = [], []
    for nt in range(n_nt):
        for y in range(Ho):
            for x0 in range(0, Wo, 8):
                vr = min(8, Wo - x0)
                vc = min(8, Cout - nt * 8)
                k = 0
                for c in range(C):
                    for r in range(KH):
                        for s in range(KW):
                            reads.append(((c * H * W + (y + r) * W + x0 + s) & 0x1FFF, w_base + nt * K + k))
                            k += 1
                for f in range(vc):
                    writes.append((((nt * 8 + f) * Ho * Wo + y * Wo + x0) & 0x1FFF, (1 << vr) - 1))
    return reads, writes


def random_shape(rng, raw):
    while True:
        if raw:
            KH, KW = rng.randrange(1, 8), rng.randrange(1, 8)
            H, W, C = KH, KW, rng.randrange(1, 20)
            Cout = rng.randrange(1, 17)
        else:
            KH, KW = rng.randrange(1, 6), rng.randrange(1, 6)
            H, W = rng.randrange(KH, 30), rng.randrange(KW, 30)
            C, Cout = rng.randrange(1, 9), rng.randrange(1, 25)
        K = C * KH * KW
        n_nt = (Cout + 7) // 8
        Ho, Wo = H - KH + 1, W - KW + 1
        if H * W * C > 8192 or Ho * Wo * Cout > 8192 or n_nt * K > 1024:
            continue
        w_base = rng.randrange(0, 1024 - n_nt * K + 1)
        b_base = rng.randrange(0, 64 - n_nt * 8 + 1)
        return H, W, C, KH, KW, Cout, w_base, b_base


@cocotb.test()
async def test_random_shapes(dut):
    rng = seed()
    nrng = np.random.default_rng(rng.randrange(1 << 30))
    await start_clock(dut)
    bus = WbMaster(dut)
    cov = {'width': set(), 'dir': set(), 'mode': set(), 'sat_hi': 0, 'sat_lo': 0}
    n = int(os.environ.get('N_SHAPES') or 40)
    # force the partial widths 1..8 to show up early, then go random
    for t in range(n):
        raw = rng.random() < 0.25
        H, W, C, KH, KW, Cout, w_base, b_base = random_shape(rng, raw)
        if not raw and t < 8:
            W = KW + t + rng.choice([0, 8])          # Wo % 8 == t+1 (mod 8)
            if H * W * C > 8192 or (H - KH + 1) * (W - KW + 1) * Cout > 8192:
                H, W, C, KH, KW, Cout, w_base, b_base = random_shape(rng, raw)
        in_buf = rng.randrange(2)
        out_buf = 1 - in_buf
        M, S, relu = rng.randrange(1, 1 << 16), rng.randrange(0, 32), rng.randrange(2)
        if rng.random() < 0.5:
            S = rng.randrange(14, 24)                 # keep outputs in an interesting range
        w = nrng.integers(-128, 128, (Cout, C, KH, KW)).astype(np.int8)
        b = nrng.integers(-5000, 5000, Cout)
        x = nrng.integers(-128, 128, (C, H, W)).astype(np.int8)
        n_pad = (Cout + 7) // 8 * 8
        await load_weights(bus, pack_weights(w, n_pad), w_base)
        await load_bias(bus, list(b) + [0] * (n_pad - Cout), b_base)
        await bus.write_bytes(ACT[in_buf], as_bytes(x))
        mon = Monitor(dut)
        st, cyc = await run(bus, dut, desc_regs(H, W, C, KH, KW, Cout, in_buf, out_buf, int(raw),
                                                w_base, b_base, M, S, relu))
        mon.on = False
        assert not st & 4, 'unexpected ERR'
        acc = im.conv_acc(x, w, b)
        er, ew = agu_expect(H, W, C, KH, KW, Cout, w_base)
        assert mon.reads == er, f'AGU read stream differs at {next(i for i in range(min(len(er), len(mon.reads))) if er[i] != mon.reads[i]) if mon.reads[:len(er)] != er[:len(mon.reads)] else "length"}'
        shape = f'{H}x{W}x{C} k{KH}x{KW} cout {Cout} {"raw" if raw else "requant"} buf{in_buf}->{out_buf}'
        if raw:
            assert mon.writes == []
            got = [s32(await bus.read(CSR + 0x40 + 4 * f)) for f in range(Cout)]
            assert got == acc.reshape(-1).tolist(), f'{shape}: scores'
        else:
            assert mon.writes == ew, f'{shape}: writeback stream'
            y = im.requant(acc, M, S, bool(relu))
            want = as_bytes(y)
            got = await bus.read_bytes(ACT[out_buf], len(want))
            assert got == want, f'{shape}: output'
            Wo = W - KW + 1
            for x0 in range(0, Wo, 8):
                cov['width'].add(min(8, Wo - x0))
            cov['dir'].add(in_buf)
            cov['sat_hi'] += int((y == 127).sum())
            cov['sat_lo'] += int((y == (0 if relu else -128)).sum() if not relu else 0) + int((y == -128).sum())
        cov['mode'].add(raw)
        dut._log.info(f'{shape} M={M} S={S} relu={relu}: exact, {cyc} cycles')
    dut._log.info(f'coverage: widths {sorted(cov["width"])} dirs {cov["dir"]} modes {cov["mode"]} '
                  f'sat_hi {cov["sat_hi"]} sat_lo {cov["sat_lo"]}')
    assert cov['width'] == set(range(1, 9)) and cov['dir'] == {0, 1} and cov['mode'] == {0, 1}
    assert cov['sat_hi'] and cov['sat_lo']


@cocotb.test()
async def test_errors(dut):
    await start_clock(dut)
    bus = WbMaster(dut)
    await bus.write_bytes(ACT[1], b'\x55' * 64)
    bad = [
        desc_regs(28, 28, 1, 3, 3, 8, 0, 0, 0, 0, 0, 1, 1, 0),        # IN_BUF == OUT_BUF
        desc_regs(28, 28, 1, 3, 3, 0, 0, 1, 0, 0, 0, 1, 1, 0),        # C_out = 0
        desc_regs(28, 28, 1, 0, 3, 8, 0, 1, 0, 0, 0, 1, 1, 0),        # KH = 0
        desc_regs(2, 28, 1, 3, 3, 8, 0, 1, 0, 0, 0, 1, 1, 0),         # KH > H
        desc_regs(28, 28, 1, 3, 3, 8, 0, 1, 0, 1020, 0, 1, 1, 0),     # weights past 1024
        desc_regs(28, 28, 1, 3, 3, 8, 0, 1, 0, 0, 60, 1, 1, 0),       # bias past 64
        desc_regs(100, 100, 1, 3, 3, 8, 0, 1, 0, 0, 0, 1, 1, 0),      # input > 8 KB
        desc_regs(60, 60, 2, 3, 3, 8, 0, 1, 0, 0, 0, 1, 1, 0),        # output > 8 KB (and input)
        desc_regs(40, 40, 1, 1, 1, 8, 0, 1, 0, 0, 0, 1, 1, 0),        # output 12800 B > 8 KB
        desc_regs(5, 5, 16, 3, 3, 10, 0, 1, 1, 0, 0, 0, 0, 0),        # raw, output not 1x1
        desc_regs(5, 5, 1, 5, 5, 17, 0, 1, 1, 0, 0, 0, 0, 0),         # raw, C_out > 16
    ]
    for i, regs in enumerate(bad):
        st, _ = await run(bus, dut, regs)
        assert st & 6 == 6, f'case {i}: STATUS {st:#x}, want DONE|ERR'
    assert await bus.read_bytes(ACT[1], 64) == b'\x55' * 64
    # a good run clears ERR
    st, _ = await run(bus, dut, desc_regs(3, 3, 1, 3, 3, 1, 0, 1, 1, 0, 0, 0, 0, 0))
    assert st & 4 == 0


@cocotb.test()
async def test_status(dut):
    await start_clock(dut)
    bus = WbMaster(dut)
    regs = desc_regs(28, 28, 8, 3, 3, 8, 0, 1, 0, 0, 0, 1, 10, 1)      # a long run
    for off, v in regs.items():
        await bus.write(CSR + off, v)
    await bus.write(CSR, 1)
    for _ in range(50):
        assert (await bus.read(CSR + 4)) & 3 == 1
    await bus.write(CSR, 2)                                           # SOFT_RST
    await bus.read(CSR + 4)
    assert (await bus.read(CSR + 4)) & 7 == 0
    # a full short run, then START again: DONE must drop right away
    st, _ = await run(bus, dut, desc_regs(3, 3, 1, 3, 3, 1, 0, 1, 1, 0, 0, 0, 0, 0))
    assert st & 2
    await bus.write(CSR, 1)
    assert (await bus.read(CSR + 4)) & 2 == 0

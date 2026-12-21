"""accel_top driven by a Wishbone BFM, no CPU. ml/intmodel.py is the scoreboard.

  test_layers            the real network: conv1, conv2, fc loaded over the bus,
                         every output byte-exact vs the golden dumps
  test_random_shapes     constrained-random legal layers from several profiles (small,
                         deep C_out, big kernels, long reductions, raw), random data,
                         M/S/RELU and buffer directions. Output vs intmodel, the AGU's
                         read stream vs the spec 6.3 loop nest, every writeback's
                         address and mask, and RUN_CYCLES vs the sequencer's cycle formula
  test_boundaries        every size check at exactly its legal limit (8 KB in, 8 KB out,
                         W_BASE+K*n_nt = 1024, B_BASE+8*n_nt = 64, raw C_out = 16)
  test_errors            directed rejections: ERR with DONE, nothing written
  test_random_descriptors random descriptors near every limit with junk in the unused
                         CSR bits: ERR must equal the Python check exactly, a rejected
                         run writes nothing, a legal one is exact
  test_csr_regs          the CSR register model: every offset of the 4 KB window (aliased
                         every 256 B), read-only and unmapped registers, writes while BUSY
                         and START while BUSY are ignored and the run still comes out exact
  test_soft_reset        SOFT_RST landed in every engine state, cycle-precisely, then a
                         fresh layer must be exact
  test_status            DONE clears on START, a double START write, START+SOFT_RST,
                         SOFT_RST clears ERR, back-to-back runs
"""
import os
import numpy as np
import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, ReadOnly
from cocotb.utils import get_sim_time

from common import start_clock, seed, s32
from wb_bfm import WbMaster
from fcov import cov, accel_errors, ERR_CAUSES, ENGINE_STATES, PIPE_STATES, CSR_RW
import intmodel as im
from netdef import layout, pack_weights

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
CSR, ACT = 0x11000000, [0x12000000, 0x13000000]
WBUF, BIAS = 0x14000000, 0x16000000
RW_OFFS = {0x10: 'shape_in', 0x14: 'shape_k', 0x18: 'mode', 0x1C: 'w_base', 0x20: 'b_base',
           0x24: 'req_m', 0x28: 'req_cfg'}
STATE_NAMES = ['IDLE'] + ENGINE_STATES + PIPE_STATES   # accel_engine's state_t order


def desc_regs(H, W, C, KH, KW, Cout, in_buf, out_buf, raw, w_base, b_base, M, S, relu):
    return {0x10: H | W << 8 | C << 16, 0x14: KH | KW << 4 | Cout << 8,
            0x18: in_buf | out_buf << 1 | raw << 2, 0x1C: w_base, 0x20: b_base,
            0x24: M, 0x28: S | relu << 8}


def expected_cycles(H, W, C, KH, KW, Cout):
    """RUN_CYCLES of a legal run: CFG1-3 + CHECK + FLUSH = 10, then per column tile
    9 bias cycles and per output tile LOAD(1) + FEED(K) + WAIT(17) + DRAIN(8)."""
    Ho, Wo = H - KH + 1, W - KW + 1
    tiles = Ho * ((Wo + 7) // 8)
    n_nt = (Cout + 7) // 8
    return 10 + n_nt * (9 + tiles * (C * KH * KW + 26))


async def run(bus, dut, regs, max_cycles=400000):
    for off, v in regs.items():
        await bus.write(CSR + off, v)
    await bus.write(CSR + 0x00, 1)
    st = await bus.read(CSR + 0x04)
    assert st & 1 and not st & 2, f'STATUS right after START = {st:#x}'
    for _ in range(max_cycles):
        st = await bus.read(CSR + 0x04)
        assert st & 3, 'STATUS read neither BUSY nor DONE during a run'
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
    g = np.load(os.path.join(ROOT, 'golden', 'golden.npz'))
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
            assert cyc == expected_cycles(L['H'], L['W'], L['C'], L['KH'], L['KW'], L['Cout'])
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
        e = getattr(self.dut, 'u_accel', self.dut).u_engine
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


def legal(H, W, C, KH, KW, Cout, raw):
    K = C * KH * KW
    n_nt = (Cout + 7) // 8
    Ho, Wo = H - KH + 1, W - KW + 1
    if not (1 <= KH <= 15 and 1 <= KW <= 15 and KH <= H <= 255 and KW <= W <= 255
            and 1 <= C <= 511 and 1 <= Cout <= 64):
        return False
    if H * W * C > 8192 or n_nt * K > 1024:
        return False
    if raw:
        return Ho == 1 and Wo == 1 and Cout <= 16
    return Ho * Wo * Cout <= 8192


PROFILES = ['small', 'small', 'small', 'deep', 'kernel', 'long_k', 'raw', 'thin']


def random_shape(rng, profile):
    """A legal layer from one of the profiles, plus W_BASE / B_BASE."""
    while True:
        raw = profile == 'raw'
        if profile == 'small':
            KH, KW = rng.randrange(1, 6), rng.randrange(1, 6)
            H, W = rng.randrange(KH, 30), rng.randrange(KW, 30)
            C, Cout = rng.randrange(1, 9), rng.randrange(1, 25)
        elif profile == 'deep':                   # up to 8 column tiles
            KH = KW = rng.choice([1, 2, 3])
            H, W = rng.randrange(KH, KH + 6), rng.randrange(KW, KW + 12)
            C, Cout = rng.randrange(1, 4), rng.randrange(25, 65)
        elif profile == 'kernel':                 # 8..15 taps on an axis
            KH, KW = rng.randrange(1, 16), rng.randrange(1, 16)
            if max(KH, KW) < 8:
                KH = rng.randrange(8, 16)
            H, W = rng.randrange(KH, KH + 5), rng.randrange(KW, KW + 12)
            C, Cout = rng.randrange(1, 4), rng.randrange(1, 17)
        elif profile == 'long_k':                 # K >= 256
            KH = KW = rng.choice([3, 5])
            C = rng.randrange(256 // (KH * KW) + 1, 1024 // (KH * KW) + 1)
            H, W = rng.randrange(KH, KH + 3), rng.randrange(KW, KW + 10)
            Cout = rng.randrange(1, 9)
        elif profile == 'thin':                   # one output row / column / pixel
            KH, KW = rng.randrange(1, 8), rng.randrange(1, 8)
            H = KH if rng.random() < 0.6 else rng.randrange(KH, 20)
            W = KW if H != KH else rng.randrange(KW, 40)
            C, Cout = rng.randrange(1, 6), rng.randrange(1, 20)
        else:                                     # raw
            KH, KW = rng.randrange(1, 8), rng.randrange(1, 8)
            H, W, C = KH, KW, rng.randrange(1, 20)
            Cout = rng.randrange(1, 17)
        if not legal(H, W, C, KH, KW, Cout, raw):
            continue
        n_nt = (Cout + 7) // 8
        K = C * KH * KW
        w_base = rng.randrange(0, 1024 - n_nt * K + 1)
        b_base = rng.randrange(0, 64 - n_nt * 8 + 1)
        return dict(H=H, W=W, C=C, KH=KH, KW=KW, Cout=Cout, raw=raw, w_base=w_base, b_base=b_base)


def junk(rng, regs):
    """Random values in the CSR bits the engine never looks at."""
    if rng.random() < 0.5:
        return regs
    m = {0x10: 0xFE000000, 0x14: 0xFFFF0000, 0x18: 0xFFFFFFF8, 0x1C: 0xFFFFFC00,
         0x20: 0xFFFFFFC0, 0x24: 0xFFFF0000, 0x28: 0xFFFFFEE0}
    return {o: v | (rng.randrange(1 << 32) & m[o]) for o, v in regs.items()}


async def run_layer(bus, dut, rng, nrng, L, in_buf=None, M=None, S=None, relu=None, tag=''):
    """Load random data for layer L, run it, check everything, sample coverage."""
    c = cov()
    H, W, C, KH, KW, Cout, raw = L['H'], L['W'], L['C'], L['KH'], L['KW'], L['Cout'], L['raw']
    w_base, b_base = L['w_base'], L['b_base']
    in_buf = rng.randrange(2) if in_buf is None else in_buf
    out_buf = 1 - in_buf
    if M is None:
        M = rng.choice([rng.randrange(1, 1 << 16), 0, 0xFFFF, 1]) if rng.random() < 0.3 \
            else rng.randrange(1, 1 << 16)
    if S is None:
        S = rng.choice([0, 31, rng.randrange(32)]) if rng.random() < 0.3 else rng.randrange(14, 24)
    relu = rng.randrange(2) if relu is None else relu
    w = nrng.integers(-128, 128, (Cout, C, KH, KW)).astype(np.int8)
    b = nrng.integers(-5000, 5000, Cout)
    x = nrng.integers(-128, 128, (C, H, W)).astype(np.int8)
    n_pad = (Cout + 7) // 8 * 8
    await load_weights(bus, pack_weights(w, n_pad), w_base)
    await load_bias(bus, list(b) + [0] * (n_pad - Cout), b_base)
    await bus.write_bytes(ACT[in_buf], as_bytes(x))
    mon = Monitor(dut)
    regs = junk(rng, desc_regs(H, W, C, KH, KW, Cout, in_buf, out_buf, int(raw), w_base, b_base, M, S, relu))
    st, cyc = await run(bus, dut, regs)
    mon.on = False
    shape = f'{tag}{H}x{W}x{C} k{KH}x{KW} cout {Cout} {"raw" if raw else "requant"} buf{in_buf}->{out_buf}'
    assert not st & 4, f'{shape}: unexpected ERR'
    assert cyc == expected_cycles(H, W, C, KH, KW, Cout), f'{shape}: RUN_CYCLES {cyc}'
    c.hit('accel:run_cycles')
    acc = im.conv_acc(x, w, b)
    er, ew = agu_expect(H, W, C, KH, KW, Cout, w_base)
    assert mon.reads == er, f'{shape}: AGU read stream'
    Ho, Wo = H - KH + 1, W - KW + 1
    K, n_nt = C * KH * KW, (Cout + 7) // 8
    if raw:
        assert mon.writes == [], f'{shape}: raw mode wrote the buffer'
        got = [s32(await bus.read(CSR + 0x40 + 4 * f)) for f in range(Cout)]
        assert got == acc.reshape(-1).tolist(), f'{shape}: scores'
        for f in range(Cout):
            c.hit(f'csr:score{f}:r')
        c.hit('accel:mode:raw')
        if in_buf:
            c.hit('accel:raw:buf1')
        if Cout == 16:
            c.hit('accel:raw:cout16')
    else:
        assert mon.writes == ew, f'{shape}: writeback stream'
        y = im.requant(acc, M, S, bool(relu))
        want = as_bytes(y)
        got = await bus.read_bytes(ACT[out_buf], len(want))
        assert got == want, f'{shape} M={M} S={S} relu={relu}: output'
        c.hit('accel:mode:requant')
        c.hit(f'accel:dir:{in_buf}to{out_buf}')
        for x0 in range(0, Wo, 8):
            c.hit(f'accel:width:{min(8, Wo - x0)}')
        if (y == 127).any(): c.hit('accel:sat:hi')
        if not relu and (y == -128).any(): c.hit('accel:sat:lo')
        if relu and (acc < 0).any() and M: c.hit('accel:sat:relu0')
        if Ho == 1 and Wo == 1: c.hit('accel:out:1x1')
        if Ho == 1: c.hit('accel:out:1row')
        if Ho * Wo * Cout == 8192: c.hit('accel:out:max')
        c.hit(f'accel:relu:{relu}')
        if S == 0: c.hit('accel:s:0')
        if S == 31: c.hit('accel:s:31')
        if M == 0: c.hit('accel:m:0')
        if M == 0xFFFF: c.hit('accel:m:max')
    c.hit('accel:nt:' + ('1' if n_nt == 1 else '2' if n_nt == 2 else '3plus'))
    c.hit('accel:cout_partial' if Cout % 8 else 'accel:cout_full')
    if K == 1: c.hit('accel:k:1')
    if K >= 256: c.hit('accel:k:ge256')
    if KH == KW == 1: c.hit('accel:kernel:1x1')
    if KW > KH: c.hit('accel:kernel:wide')
    if KH > KW: c.hit('accel:kernel:tall')
    if max(KH, KW) >= 8: c.hit('accel:kernel:ge8')
    if H * W * C == 8192: c.hit('accel:in:max')
    if w_base + n_nt * K == 1024: c.hit('accel:w_end:max')
    if b_base + n_nt * 8 == 64: c.hit('accel:b_end:max')
    dut._log.info(f'{shape} M={M} S={S} relu={relu}: exact, {cyc} cycles')
    return cyc


@cocotb.test()
async def test_random_shapes(dut):
    rng = seed()
    nrng = np.random.default_rng(rng.randrange(1 << 30))
    await start_clock(dut)
    bus = WbMaster(dut)
    n = int(os.environ.get('N_SHAPES') or 60)
    for t in range(n):
        L = random_shape(rng, PROFILES[t % len(PROFILES)] if t >= 8 else 'small')
        if t < 8:                                 # force partial widths 1..8 up front
            L['W'] = L['KW'] + t + rng.choice([0, 8])
            if not legal(L['H'], L['W'], L['C'], L['KH'], L['KW'], L['Cout'], False) \
                    or L['w_base'] + L['C'] * L['KH'] * L['KW'] * ((L['Cout'] + 7) // 8) > 1024:
                L = random_shape(rng, 'small')
        await run_layer(bus, dut, rng, nrng, L, tag=f'#{t} ')
    cov().save()


@cocotb.test()
async def test_boundaries(dut):
    rng = seed()
    nrng = np.random.default_rng(rng.randrange(1 << 30))
    await start_clock(dut)
    bus = WbMaster(dut)
    cases = [
        dict(H=64, W=128, C=1, KH=1, KW=1, Cout=1, raw=False, w_base=1023, b_base=63 - 7),
        dict(H=32, W=32, C=8, KH=1, KW=1, Cout=8, raw=False, w_base=0, b_base=0),     # 8 KB in, 8 KB out
        dict(H=16, W=16, C=2, KH=1, KW=1, Cout=32, raw=False, w_base=1024 - 8, b_base=32),  # out 8 KB, w_end 1024, b_end 64
        dict(H=5, W=5, C=40, KH=5, KW=5, Cout=1, raw=True, w_base=1024 - 1000, b_base=56),  # K=1000
        dict(H=3, W=3, C=7, KH=3, KW=3, Cout=16, raw=True, w_base=1024 - 126, b_base=48),
        dict(H=15, W=15, C=1, KH=15, KW=15, Cout=16, raw=True, w_base=0, b_base=0),   # 15x15 kernel
        dict(H=1, W=255, C=1, KH=1, KW=1, Cout=8, raw=False, w_base=5, b_base=0),     # W = 255
        dict(H=255, W=1, C=1, KH=1, KW=1, Cout=8, raw=False, w_base=5, b_base=0),     # H = 255
        dict(H=4, W=4, C=64, KH=4, KW=4, Cout=8, raw=True, w_base=0, b_base=0),       # K = 1024
        dict(H=1, W=1, C=511, KH=1, KW=1, Cout=16, raw=True, w_base=0, b_base=0),     # C = 511
        dict(H=90, W=90, C=1, KH=15, KW=15, Cout=1, raw=False, w_base=0, b_base=0),   # a 190k-cycle run
        dict(H=15, W=200, C=1, KH=15, KW=15, Cout=1, raw=False, w_base=0, b_base=0),  # 15 rows of a 200-wide input
    ]
    for i, L in enumerate(cases):
        assert legal(L['H'], L['W'], L['C'], L['KH'], L['KW'], L['Cout'], L['raw']), i
        await run_layer(bus, dut, rng, nrng, L, tag=f'boundary {i}: ')
    cov().save()


async def fill(bus, pat=0x55):
    for b in ACT:
        await bus.write_bytes(b, bytes([pat]) * 64)


async def check_untouched(bus, pat=0x55, scores=None):
    for b in ACT:
        assert await bus.read_bytes(b, 64) == bytes([pat]) * 64, f'buffer {b:#x} written by a rejected run'
    if scores is not None:
        got = [await bus.read(CSR + 0x40 + 4 * f) for f in range(16)]
        assert got == scores, 'SCORE written by a rejected run'


@cocotb.test()
async def test_errors(dut):
    await start_clock(dut)
    bus = WbMaster(dut)
    c = cov()
    await fill(bus)
    bad = [
        desc_regs(28, 28, 1, 3, 3, 8, 0, 0, 0, 0, 0, 1, 1, 0),        # IN_BUF == OUT_BUF
        desc_regs(28, 28, 1, 3, 3, 0, 0, 1, 0, 0, 0, 1, 1, 0),        # C_out = 0
        desc_regs(28, 28, 1, 0, 3, 8, 0, 1, 0, 0, 0, 1, 1, 0),        # KH = 0
        desc_regs(28, 28, 1, 3, 0, 8, 0, 1, 0, 0, 0, 1, 1, 0),        # KW = 0
        desc_regs(28, 28, 0, 3, 3, 8, 0, 1, 0, 0, 0, 1, 1, 0),        # C = 0
        desc_regs(2, 28, 1, 3, 3, 8, 0, 1, 0, 0, 0, 1, 1, 0),         # KH > H
        desc_regs(28, 2, 1, 3, 3, 8, 0, 1, 0, 0, 0, 1, 1, 0),         # KW > W
        desc_regs(28, 28, 1, 3, 3, 8, 0, 1, 0, 1020, 0, 1, 1, 0),     # weights past 1024
        desc_regs(28, 28, 1, 3, 3, 8, 0, 1, 0, 0, 60, 1, 1, 0),       # bias past 64
        desc_regs(100, 100, 1, 3, 3, 8, 0, 1, 0, 0, 0, 1, 1, 0),      # input > 8 KB
        desc_regs(60, 60, 2, 3, 3, 8, 0, 1, 0, 0, 0, 1, 1, 0),        # output > 8 KB (and input)
        desc_regs(40, 40, 1, 1, 1, 8, 0, 1, 0, 0, 0, 1, 1, 0),        # output 12800 B > 8 KB
        desc_regs(5, 5, 16, 3, 3, 10, 0, 1, 1, 0, 0, 0, 0, 0),        # raw, output not 1x1
        desc_regs(5, 5, 1, 5, 5, 17, 0, 1, 1, 0, 0, 0, 0, 0),         # raw, C_out > 16
        desc_regs(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0),          # everything zero
    ]
    scores = [await bus.read(CSR + 0x40 + 4 * f) for f in range(16)]
    for i, regs in enumerate(bad):
        st, cyc = await run(bus, dut, regs)
        assert st & 6 == 6, f'case {i}: STATUS {st:#x}, want DONE|ERR'
        assert cyc == 4, f'case {i}: a rejected run took {cyc} cycles'
        c.hit('csr:status:done_err')
    await check_untouched(bus, scores=scores)
    # a good run clears ERR
    st, _ = await run(bus, dut, desc_regs(3, 3, 1, 3, 3, 1, 0, 1, 1, 0, 0, 0, 0, 0))
    assert st & 4 == 0
    c.hit('accel:after_err')
    c.save()


def perturb(rng, L):
    """A descriptor at or just over one limit, or plain random fields."""
    H, W, C, KH, KW, Cout = L['H'], L['W'], L['C'], L['KH'], L['KW'], L['Cout']
    raw = int(L['raw'])
    in_buf = rng.randrange(2)
    out_buf = 1 - in_buf
    w_base, b_base = L['w_base'], L['b_base']
    K, n_nt = C * KH * KW, (Cout + 7) // 8
    what = rng.choice(['kh', 'kw', 'c', 'cout', 'h', 'w', 'w_end', 'b_end', 'buf', 'in', 'out',
                       'raw', 'random', 'random', 'none'])
    d = rng.choice([0, 1])                       # 0: exactly at the limit, 1: one past it
    if what == 'kh': KH = rng.choice([0, min(15, H + d), 15])
    elif what == 'kw': KW = rng.choice([0, min(15, W + d), 15])
    elif what == 'c': C = rng.choice([0, 511, C])
    elif what == 'cout': Cout = rng.choice([0, 255, 64 + d, 16 + d])
    elif what == 'h': H = rng.choice([0, KH - 1, 255])
    elif what == 'w': W = rng.choice([0, KW - 1, 255])
    elif what == 'w_end': w_base = 1024 - K * n_nt + d
    elif what == 'b_end': b_base = 64 - 8 * n_nt + d
    elif what == 'buf': out_buf = in_buf
    elif what == 'in':
        C = (8192 + d * H * W) // max(1, H * W) if H * W else C
    elif what == 'out':
        Cout = min(255, (8192 // max(1, (H - KH + 1) * (W - KW + 1))) + d)
    elif what == 'raw':
        raw ^= 1
    elif what == 'random':
        H, W, C = rng.randrange(256), rng.randrange(256), rng.randrange(512)
        KH, KW, Cout = rng.randrange(16), rng.randrange(16), rng.randrange(256)
        w_base, b_base, raw = rng.randrange(1024), rng.randrange(64), rng.randrange(2)
    return H, W, C, KH, KW, Cout, in_buf, out_buf, raw, w_base & 0x3FF, b_base & 0x3F


@cocotb.test()
async def test_random_descriptors(dut):
    rng = seed()
    nrng = np.random.default_rng(rng.randrange(1 << 30))
    await start_clock(dut)
    bus = WbMaster(dut)
    c = cov()
    n = int(os.environ.get('N_ERRORS') or 300)
    n_bad = n_good = 0
    await fill(bus)
    scores = [await bus.read(CSR + 0x40 + 4 * f) for f in range(16)]
    # every field at its maximum: the widest intermediate values the CHECK state computes
    st, _ = await run(bus, dut, desc_regs(255, 255, 511, 15, 15, 255, 0, 1, 0, 1023, 63, 1, 1, 0))
    assert st & 6 == 6
    for w in accel_errors(255, 255, 511, 15, 15, 255, 0, 1, 0, 1023, 63):
        c.hit(f'accel:err:{w}')
    for t in range(n):
        L = random_shape(rng, rng.choice(PROFILES))
        H, W, C, KH, KW, Cout, ib, ob, raw, wb, bb = perturb(rng, L)
        why = accel_errors(H, W, C, KH, KW, Cout, ib, ob, raw, wb, bb)
        if not why:
            # legal: only run it in full if it is cheap, otherwise it is just an
            # ERR == 0 check and a SOFT_RST
            if expected_cycles(H, W, C, KH, KW, Cout) < 6000 and H * W * C <= 4096:
                L2 = dict(H=H, W=W, C=C, KH=KH, KW=KW, Cout=Cout, raw=bool(raw), w_base=wb, b_base=bb)
                await run_layer(bus, dut, rng, nrng, L2, in_buf=ib, tag=f'legal #{t}: ')
                await fill(bus)
                scores = [await bus.read(CSR + 0x40 + 4 * f) for f in range(16)]
            else:
                regs = junk(rng, desc_regs(H, W, C, KH, KW, Cout, ib, ob, raw, wb, bb, 1, 1, 0))
                for off, v in regs.items():
                    await bus.write(CSR + off, v)
                await bus.write(CSR, 1)
                for _ in range(8):
                    st = await bus.read(CSR + 4)
                assert st & 5 == 1, f'#{t} legal {(H, W, C, KH, KW, Cout, ib, ob, raw, wb, bb)}: STATUS {st:#x}'
                await bus.write(CSR, 2)
                await bus.read(CSR + 4)
                await bus.read(CSR + 4)
                await fill(bus)
            n_good += 1
            continue
        regs = junk(rng, desc_regs(H, W, C, KH, KW, Cout, ib, ob, raw, wb, bb, 1, 1, 0))
        st, cyc = await run(bus, dut, regs)
        assert st & 6 == 6, f'#{t} {(H, W, C, KH, KW, Cout, ib, ob, raw, wb, bb)} should fail ({why}): STATUS {st:#x}'
        for w in why:
            c.hit(f'accel:err:{w}')
        if len(why) > 1:
            c.hit('accel:err:multi')
        n_bad += 1
    await check_untouched(bus, scores=scores)
    dut._log.info(f'{n_bad} rejected, {n_good} legal descriptors')
    c.save()


@cocotb.test()
async def test_csr_regs(dut):
    rng = seed()
    nrng = np.random.default_rng(rng.randrange(1 << 30))
    await start_clock(dut)
    bus = WbMaster(dut)
    c = cov()
    regs = {o: 0 for o in RW_OFFS}

    async def check_all():
        for o, v in regs.items():
            got = await bus.read(CSR + rng.randrange(0, 0x1000, 0x100) + o)
            assert got == v, f'{RW_OFFS[o]}: {got:#x} want {v:#x}'
            c.hit(f'csr:{RW_OFFS[o]}:r')

    await check_all()                              # reset values
    scores = [await bus.read(CSR + 0x40 + 4 * f) for f in range(16)]
    for _ in range(1500):
        off = rng.randrange(0, 0x100, 4)
        adr = CSR + rng.randrange(0, 0x1000, 0x100) + off
        if off == 0:
            continue                               # CTRL: test_status
        if rng.random() < 0.5:
            v = rng.randrange(1 << 32)
            await bus.write(adr, v)
            if off in regs:
                regs[off] = v
                c.hit(f'csr:{RW_OFFS[off]}:w')
            else:
                c.hit('csr:unmapped:w')            # STATUS, RUN_CYCLES, SCORE: read-only
        else:
            got = await bus.read(adr)
            if off in regs:
                want = regs[off]
                c.hit(f'csr:{RW_OFFS[off]}:r')
            elif off == 0x04:
                want = 0
                c.hit('csr:status:r')
                c.hit('csr:status:idle')
            elif off == 0x08:
                want = 0
                c.hit('csr:run_cycles:r')
            elif 0x40 <= off < 0x80:
                want = scores[(off - 0x40) // 4]
            else:
                want = 0
                c.hit('csr:unmapped:r')
            assert got == want, f'CSR {adr:#x}: {got:#x} want {want:#x}'
    await check_all()
    # a long run; while it is BUSY every config write and START is ignored
    L = dict(H=28, W=28, C=8, KH=3, KW=3, Cout=8, raw=False, w_base=0, b_base=0)
    w = nrng.integers(-128, 128, (8, 8, 3, 3)).astype(np.int8)
    b = nrng.integers(-5000, 5000, 8)
    x = nrng.integers(-128, 128, (8, 28, 28)).astype(np.int8)
    await load_weights(bus, pack_weights(w, 8))
    await load_bias(bus, list(b))
    await bus.write_bytes(ACT[0], as_bytes(x))
    good = desc_regs(28, 28, 8, 3, 3, 8, 0, 1, 0, 0, 0, 20000, 18, 1)
    for o, v in good.items():
        await bus.write(CSR + o, v)
        regs[o] = v
    await bus.write(CSR, 1)
    c.hit('csr:ctrl:start')
    t0 = get_sim_time('ns')
    total = expected_cycles(28, 28, 8, 3, 3, 8)
    last = None
    while True:
        st = await bus.read(CSR + 4)
        if st & 2:
            break
        assert st & 7 == 1, f'STATUS while busy {st:#x} at cycle {(get_sim_time("ns") - t0) / 10} of {total}, last op {last}'
        c.hit('csr:status:busy')
        r = rng.random()
        last = r
        if (get_sim_time('ns') - t0) / 10 > total - 60:
            continue                              # near the end a write could land after DONE
        if r < 0.4:
            o = rng.choice(list(RW_OFFS))
            await bus.write(CSR + o, rng.randrange(1 << 32))
            c.hit(f'csr:{RW_OFFS[o]}:w_busy')
        elif r < 0.5:
            await bus.write(CSR, 1)
            c.hit('csr:start_busy')
        elif r < 0.6:
            await check_all()
    c.hit('csr:status:done')
    await check_all()
    cyc = await bus.read(CSR + 8)
    assert cyc == expected_cycles(28, 28, 8, 3, 3, 8), f'RUN_CYCLES {cyc}: START while BUSY restarted the count'
    want = as_bytes(im.requant(im.conv_acc(x, w, b), 20000, 18, True))
    assert await bus.read_bytes(ACT[1], len(want)) == want, 'output changed by writes while BUSY'
    c.save()


class StateMon:
    """The engine state on every cycle SOFT_RST reaches it, and any buffer or SCORE
    write the engine makes after that cycle (there must be none)."""
    def __init__(self, dut):
        self.dut, self.seen, self.late, self.draining = dut, [], [], []
        cocotb.start_soon(self._run())

    async def _run(self):
        u = self.dut
        aborted = False
        n = 0
        while True:
            await RisingEdge(u.clk)
            await ReadOnly()
            n += 1
            e = getattr(u, 'u_accel', u).u_engine
            if aborted and (e.act_wr_en.value == 1 or e.score_we.value == 1):
                self.late.append(f'cycle {n}: engine wrote after SOFT_RST (state {self.seen[-1]})')
            if getattr(u, 'u_accel', u).soft_rst.value == 1:
                self.seen.append(STATE_NAMES[e.st.value.integer])
                self.draining.append(e.dr_active.value == 1)
                aborted = True
            elif e.busy.value == 1:
                aborted = False


@cocotb.test()
async def test_soft_reset(dut):
    rng = seed()
    nrng = np.random.default_rng(rng.randrange(1 << 30))
    await start_clock(dut)
    bus = WbMaster(dut)
    c = cov()
    mon = StateMon(dut)
    # SOFT_RST while idle
    await bus.write(CSR, 2)
    c.hit('csr:soft_rst_idle')
    c.hit('csr:ctrl:soft_rst')
    assert await bus.read(CSR + 4) == 0
    for t in range(60):
        L = random_shape(rng, 'small' if t % 3 else 'raw')
        L['H'] = min(L['H'], L['KH'] + 3)
        L['W'] = min(L['W'], L['KW'] + 9)
        H, W, C, KH, KW, Cout = L['H'], L['W'], L['C'], L['KH'], L['KW'], L['Cout']
        n_nt = (Cout + 7) // 8
        if L['w_base'] + n_nt * C * KH * KW > 1024:
            L['w_base'] = 0
        total = expected_cycles(H, W, C, KH, KW, Cout)
        regs = desc_regs(H, W, C, KH, KW, Cout, 0, 1, int(L['raw']), L['w_base'], L['b_base'], 1, 0, 0)
        for o, v in regs.items():
            await bus.write(CSR + o, v)
        # delay between the START and the SOFT_RST write: early (CFG/CHECK/BIAS),
        # anywhere, or in the last cycles (DRAIN/FLUSH)
        d = rng.choice([rng.randrange(0, 14), rng.randrange(total), total - rng.randrange(1, 14)])
        if t < 14:
            d = t                                 # every early state, CFG1..BIAS, in turn
        d = max(0, d)
        await bus.write(CSR, 1)
        if d:
            for _ in range(d):
                await RisingEdge(dut.clk)
            await FallingEdge(dut.clk)
        n0 = len(mon.seen)
        await bus.write(CSR, 2)
        await bus.read(CSR + 4)
        st = await bus.read(CSR + 4)
        state = mon.seen[n0] if len(mon.seen) > n0 else '?'
        if state in ENGINE_STATES:
            c.hit(f'csr:soft_rst_in:{state}')
            assert st == 0, f'STATUS after SOFT_RST in {state}: {st:#x}'
        assert not mon.late, mon.late[:3]
        # the next layer must be exact
        for _ in range(8):
            await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        L2 = random_shape(rng, 'small')
        L2['H'] = min(L2['H'], L2['KH'] + 2)
        await run_layer(bus, dut, rng, nrng, L2, tag=f'after SOFT_RST in {state}: ')
        c.hit('accel:after_abort')
    c.save()


@cocotb.test()
async def test_status(dut):
    await start_clock(dut)
    bus = WbMaster(dut)
    c = cov()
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
    small = desc_regs(3, 3, 1, 3, 3, 1, 0, 1, 1, 0, 0, 0, 0, 0)
    st, _ = await run(bus, dut, small)
    assert st & 2
    await bus.write(CSR, 1)
    c.hit('csr:back_to_back_runs')
    assert (await bus.read(CSR + 4)) & 2 == 0
    while not (await bus.read(CSR + 4)) & 2:
        pass
    assert await bus.read(CSR + 8) == expected_cycles(3, 3, 1, 3, 3, 1)
    # CTRL = 0 does nothing
    await bus.write(CSR, 0)
    c.hit('csr:ctrl:zero')
    assert (await bus.read(CSR + 4)) & 7 == 2
    # two START writes on consecutive cycles: one run, counted from the first
    await bus.write(CSR, 1)
    await bus.write(CSR, 1)
    while not (await bus.read(CSR + 4)) & 2:
        pass
    assert await bus.read(CSR + 8) == expected_cycles(3, 3, 1, 3, 3, 1), 'double START miscounted RUN_CYCLES'
    # a config write right behind START (the START still in flight) is ignored
    nrng = np.random.default_rng(7)
    x = nrng.integers(-128, 128, (1, 3, 3)).astype(np.int8)
    w = nrng.integers(-128, 128, (1, 1, 3, 3)).astype(np.int8)
    await bus.write_bytes(ACT[0], as_bytes(x))
    await load_weights(bus, pack_weights(w, 8))
    await load_bias(bus, [0] * 8)
    await bus.write(CSR, 1)
    await bus.write(CSR + 0x10, 7 | 7 << 8 | 1 << 16)            # SHAPE_IN: H = W = 7
    await bus.write(CSR + 0x14, 1 | 1 << 4 | 1 << 8)             # SHAPE_K: 1x1
    while not (await bus.read(CSR + 4)) & 2:
        pass
    assert await bus.read(CSR + 0x10) == small[0x10], 'config write behind START was taken'
    assert await bus.read(CSR + 0x14) == small[0x14]
    assert s32(await bus.read(CSR + 0x40)) == int(im.conv_acc(x, w, np.zeros(1, np.int64)).reshape(-1)[0])
    # START and SOFT_RST in one write: SOFT_RST wins, nothing runs
    await bus.write(CSR, 3)
    c.hit('csr:ctrl:start_and_soft_rst')
    await bus.read(CSR + 4)
    assert (await bus.read(CSR + 4)) & 7 == 0
    # SOFT_RST clears a sticky ERR
    st, _ = await run(bus, dut, desc_regs(3, 3, 1, 0, 3, 1, 0, 1, 1, 0, 0, 0, 0, 0))
    assert st & 6 == 6
    await bus.write(CSR, 2)
    await bus.read(CSR + 4)
    assert (await bus.read(CSR + 4)) & 7 == 0
    c.hit('csr:soft_rst_after_err')
    c.save()

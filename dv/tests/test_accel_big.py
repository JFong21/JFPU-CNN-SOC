"""accel_top in the BIG configuration (the detector build), intmodel.py as the scoreboard.

  test_random   random legal layers with stride and padding, output and RUN_CYCLES exact
  test_limits   each memory at its exact limit, and the detector's own biggest layer
  test_errors   what the new modes reject, including the size limits
  test_det_layers        every detector layer at its own W_BASE / B_BASE
  test_mem_reads_random  one read each, acked on the second cycle, the bus address wandering
                         while it waits and between reads
  test_soft_reset_big    SOFT_RST anywhere in a run, then an exact layer
  test_big_extremes      K at the weight buffer's size, a 255x255 output, Cout 255

ACCEL_DDR=1 runs all of it on dv/tb/accel_ddr_tb.sv: the weights in DDR2 (WMEM=1) behind the
weight ring, the bridge and the MIG model. Then RUN_CYCLES must be the block RAM build's count
plus exactly the cycles WSTALL says the engine waited for weights, the weight window can't be
read back (DDR_RDATA can, see test_wcache), and K is limited by the ring (2048 words).

ACCEL_ZSKIP=1 (a ZSKIP=1 model, the detector build's default): every run picks MODE[5] (zero
skipping) at random and the input's sparsity (dense, sparse, all zero, zero blocks). Outputs
must still be exact, and RUN_CYCLES must be dv/tb/zs_model.py's count: with MODE[5] off that
is the PIPE formula, with it on the count of the cycles the RTL can skip. With DDR2 weights,
weight stalls partly overlap the reader's work, so a monitor records each BIAS's stall (wwait
cycles up to its wtake) and the model replays them: RUN_CYCLES must still match exactly.
"""
import os

import numpy as np
import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, ReadOnly

from common import start_clock, seed
from wb_bfm import WbMaster
import intmodel as im
from netdef import pack_weights
from test_accel import desc_regs, run, load_bias, as_bytes, ACT, WBUF, BIAS, CSR
from fcov import cov
import zs_model

COLS = int(os.environ.get('COLS') or 8)          # must match the -GCOLS the model was built with
WB_DEPTH = 32768 * 8 // COLS
DDR = int(os.environ.get('ACCEL_DDR') or 0)      # dv/tb/accel_ddr_tb.sv: the weights in DDR2
RING = 2048                                       # accel_top WDEPTH
STRIDE = 1 << (COLS - 1).bit_length()             # bytes between weight words on the bus
ZSKIP = int(os.environ.get('ACCEL_ZSKIP') or 0)  # must match the model's -GZSKIP


async def ddr_ready(bus):
    """wait for the MIG model to calibrate (DDR_STAT CALIB) before writing weights"""
    for _ in range(5000):
        st = await bus.read(CSR + 0x80)
        if st & 1:
            assert st >> 31, 'DDR_STAT: PRESENT not set in the DDR2 build'
            return
    raise AssertionError('DDR2 never calibrated')


async def load_weights(bus, words, base=0):
    if DDR:
        await ddr_ready(bus)
    for i, w in enumerate(words):
        for l in range(COLS // 4):
            await bus.write(WBUF + STRIDE * (base + i) + 4 * l, (w >> (32 * l)) & 0xFFFFFFFF)


class Bus(WbMaster):
    """BIG memories register their read data and ack a read on the second cycle (act_buf.sv);
    the core waits for it. Writes and CSR reads are acked on the next cycle."""
    async def read_mem(self, adr):
        return await self._xfer(adr, 0, lat=2)

    async def write(self, adr, data, sel=0xF):
        await self._xfer(adr, 1, data, sel, lat=1)

    async def read_bytes(self, base, n):
        out = bytearray()
        for i in range(0, n, 4):
            out += (await self.read_mem(base + i)).to_bytes(4, 'little')
        return bytes(out[:n])


def regs_for(L, in_buf, out_buf, M, S, relu, zs=0):
    r = desc_regs(L['H'], L['W'], L['C'], L['KH'], L['KW'], L['Cout'], in_buf, out_buf, 0,
                  L['w_base'], L['b_base'], M, S, relu)
    r[0x18] |= L['st2'] << 3 | L['pad'] << 4 | zs << 5
    return r


class StallMon:
    """DDR2 + ZSKIP: each BIAS's weight stall, in order: the engine's wwait cycles up to each
    wtake (the one cycle a BIAS takes its block). zs_model replays them for an exact count."""
    def __init__(self, dut):
        self.e = dut.u_accel.u_engine
        self.clk = dut.clk
        self.stalls, self.n = [], 0
        self.task = cocotb.start_soon(self._run())

    async def _run(self):
        while True:
            await RisingEdge(self.clk)
            await ReadOnly()
            if self.e.wwait.value == 1:
                self.n += 1
            if self.e.wtake.value == 1:
                self.stalls.append(self.n)
                self.n = 0

    def stop(self):
        self.task.kill()
        return self.stalls


def sparse_input(rng, nrng, C, H, W):
    """ZSKIP: random activations with zeros the way a ReLU layer leaves them -> (x, kind)"""
    x = nrng.integers(-128, 128, (C, H, W)).astype(np.int8)
    kind = rng.choice(['dense', 'sparse', 'sparse', 'zero', 'blocks'])
    if kind == 'sparse':
        x[nrng.random(x.shape) < rng.choice([0.5, 0.9, 0.98])] = 0
    elif kind == 'zero':
        x[:] = 0
    elif kind == 'blocks':                       # whole channels, rows and column runs of zeros
        for c in range(C):
            if rng.random() < 0.4:
                x[c] = 0
        for _ in range(rng.randrange(1, 6)):
            x[:, rng.randrange(H)] = 0
            a = rng.randrange(W)
            x[:, :, a:a + rng.randrange(1, 12)] = 0
    return x, kind


def out_shape(L):
    st = 2 if L['st2'] else 1
    return (L['H'] + 2 * L['pad'] - L['KH']) // st + 1, (L['W'] + 2 * L['pad'] - L['KW']) // st + 1


PIPE = int(os.environ.get('ACCEL_PIPE') or 1)    # must match the model's -GPIPE (default BIG)
P_MIN = max(COLS, 4 + 8 - 1)                     # accel_engine's shortest tile period (PIPE)


def cycles(L):
    """PIPE=0: per column tile COLS+1 bias cycles; per output tile LOAD + FEED K + WAIT +
    DRAIN COLS, WAIT = RD_LAT 4 + array latency (7 + COLS-1 + 2) - 1.
    PIPE=1: per column tile COLS+1 bias cycles and one LOAD; per output tile max(K, P_MIN);
    at the end PUSH, the delay line to the drain (RD_LAT 4 + 8 rows) and the last drain"""
    Ho, Wo = out_shape(L)
    K = L['C'] * L['KH'] * L['KW']
    n_nt, tiles = (L['Cout'] + COLS - 1) // COLS, Ho * ((Wo + 7) // 8)
    if PIPE:
        return 11 + n_nt * (COLS + 2 + tiles * max(K, P_MIN)) + 1 + 4 + 8 + COLS
    return 11 + n_nt * (COLS + 1 + tiles * (K + 1 + 4 + 7 + COLS - 1 + 2 - 1 + COLS))


def expect_cycles(L, x, zs):
    """RUN_CYCLES without weight stalls: the PIPE / PIPE=0 formula, or with a ZSKIP model
    the zero-skip cycle model (which is the formula when zs is 0)"""
    if not ZSKIP:
        return cycles(L)
    return zs_model.zs_run_cycles(x, L, COLS, bool(zs))


def zs_bins(L, x, zs, kind):
    """the fcov bins of one exact ZSKIP run"""
    b = [f'zs:mode:{"on" if zs else "off"}', f'zs:input:{kind}']
    if zs:
        sl = zs_model.slots(x, L, COLS, True)
        tiles, cur = [], None
        for first, _, end, n in sl:
            if end:
                break
            if first:
                cur = [n]
                tiles.append(cur)
            else:
                cur.append(n)
        if any(sum(t) == 0 for t in tiles): b.append('zs:tile:all_zero')
        if any(t[0] == 0 and sum(t) > 0 for t in tiles): b.append('zs:tile:first_slot_zero')
        if any(n in (1, 2) for t in tiles for n in t) and L['KW'] > 1: b.append('zs:slot:part')
        if L['st2'] and L['KW'] == 3: b.append('zs:stride2:two_reads')
        if L['KW'] > 3: b.append('zs:kw:gt3')
        if (L['Cout'] + COLS - 1) // COLS > 1: b.append('zs:nt:change')
        if expect_cycles(L, x, 1) < cycles(L): b.append('zs:fewer_cycles')
    return b


async def run_one(bus, dut, rng, nrng, L, tag='', zs=None, x=None):
    H, W, C, KH, KW, Cout = L['H'], L['W'], L['C'], L['KH'], L['KW'], L['Cout']
    in_buf = rng.randrange(2)
    M, S, relu = rng.randrange(1, 1 << 16), rng.randrange(10, 24), rng.randrange(2)
    w = nrng.integers(-128, 128, (Cout, C, KH, KW)).astype(np.int8)
    b = nrng.integers(-5000, 5000, Cout)
    if ZSKIP:
        if x is None:
            x, kind = sparse_input(rng, nrng, C, H, W)
        else:
            kind = 'golden'
        zs = rng.randrange(2) if zs is None else zs
    else:
        x, kind, zs = nrng.integers(-128, 128, (C, H, W)).astype(np.int8), 'dense', 0
    n_pad = (Cout + COLS - 1) // COLS * COLS
    await load_weights(bus, pack_weights(w, n_pad, COLS), L['w_base'])
    await load_bias(bus, list(b) + [0] * (n_pad - Cout), L['b_base'])
    await bus.write_bytes(ACT[in_buf], as_bytes(x))
    smon = StallMon(dut) if DDR and ZSKIP else None
    st, cyc = await run(bus, dut, regs_for(L, in_buf, 1 - in_buf, M, S, relu, zs), max_cycles=2000000)
    stalls = smon.stop() if smon else None
    assert not st & 4, f'{tag}{L}: unexpected ERR'
    ws = await bus.read(CSR + 0x88) if DDR else 0
    if DDR:     # no weight write was dropped on its way to DDR2
        assert not (await bus.read(CSR + 0x80)) & 8, f'{tag}{L}: DDR_STAT.OVF'
    want_cyc = expect_cycles(L, x, zs)
    if smon:
        # zero skipping and weight stalls overlap: while BIAS waits for its block the row reader
        # keeps going, and slots it drops take no FIFO room, so it can get further ahead than the
        # FIFO's 8 entries. The model replays each BIAS's stall (as the monitor saw it) and must
        # match exactly, with or without skipping
        assert sum(stalls) == ws, f'{tag}{L}: monitor saw {sum(stalls)} stall cycles, WSTALL {ws}'
        n_nt = (L['Cout'] + COLS - 1) // COLS
        assert len(stalls) == n_nt, f'{tag}{L}: {len(stalls)} weight blocks taken, want {n_nt}'
        exact = zs_model.zs_run_cycles(x, L, COLS, bool(zs), stalls)
        assert cyc == exact, \
            f'{tag}{L} zs={zs} {kind}: RUN_CYCLES {cyc}, want {exact} (stalls {stalls}, no-stall {want_cyc})'
        if zs and cyc < want_cyc + ws:
            cov().hit('zs:ddr:stall_overlap')
    else:
        assert cyc == want_cyc + ws, f'{tag}{L} zs={zs} {kind}: RUN_CYCLES {cyc}, want {want_cyc} + {ws} stalled'
    if DDR:
        # each column tile at most waits for its own block: the DDR latency plus K words
        n_nt = (L['Cout'] + COLS - 1) // COLS
        K = L['C'] * L['KH'] * L['KW']
        assert ws <= n_nt * (400 + 3 * K), f'{tag}{L}: {ws} cycles waiting for weights'
        cov().hit('ddr:big:stall_exact')
    acc = im.conv_acc(x, w, b, 2 if L['st2'] else 1, L['pad'])
    want = as_bytes(im.requant(acc, M, S, bool(relu)))
    got = await bus.read_bytes(ACT[1 - in_buf], len(want))
    bad = next((k for k in range(len(want)) if got[k] != want[k]), None)
    assert bad is None, f'{tag}{L} M={M} S={S} zs={zs} {kind}: first bad byte {bad} of {len(want)}'
    dut._log.info(f'{tag}{L}: exact, {cyc} cycles' + (f' (zs={zs}, {kind}, PIPE {cycles(L)})' if ZSKIP else ''))
    if ZSKIP:
        for bn in zs_bins(L, x, zs, kind):
            cov().hit(bn)


def random_layer(rng):
    pad = rng.randrange(2)
    KH, KW = (3, 3) if pad else (rng.randrange(1, 6), rng.randrange(1, 6))
    H, W = rng.randrange(max(1, KH - 2 * pad), 40), rng.randrange(max(1, KW - 2 * pad), 45)
    C, Cout = rng.randrange(1, 13), rng.randrange(1, 40)
    n_nt = (Cout + COLS - 1) // COLS
    K = C * KH * KW
    return dict(H=H, W=W, C=C, KH=KH, KW=KW, Cout=Cout, st2=rng.randrange(2), pad=pad,
                w_base=rng.randrange(0, WB_DEPTH - n_nt * K + 1), b_base=rng.randrange(0, 512 - n_nt * COLS + 1))


@cocotb.test()
async def test_random(dut):
    rng = seed()
    nrng = np.random.default_rng(rng.randrange(1 << 30))
    await start_clock(dut)
    bus = Bus(dut)
    for t in range(int(os.environ.get('N_SHAPES') or 40)):
        L = random_layer(rng)
        if t < 8:                                 # every partial tile width, with stride and padding
            L.update(st2=1, pad=1, KH=3, KW=3, W=2 * (t + 9) - 1 - rng.randrange(2), H=rng.randrange(1, 9), C=2, Cout=4,
                     w_base=0, b_base=0)
        await run_cov(bus, dut, rng, nrng, L, f'#{t} ')
    if DDR:
        cov().hit('ddr:big:random')
        cov().save()


@cocotb.test()
async def test_limits(dut):
    rng = seed()
    nrng = np.random.default_rng(rng.randrange(1 << 30))
    await start_clock(dut)
    bus = Bus(dut)
    cases = [
        dict(H=120, W=160, C=3, KH=3, KW=3, Cout=12, st2=1, pad=1, w_base=WB_DEPTH - 27 * ((12 + COLS - 1) // COLS),
             b_base=512 - (12 + COLS - 1) // COLS * COLS),                                                  # detector c1, at the ends of both memories
        dict(H=128, W=128, C=4, KH=1, KW=1, Cout=4, st2=0, pad=0, w_base=0, b_base=0),                    # 64 KB in, 64 KB out
        dict(H=1, W=1, C=3, KH=3, KW=3, Cout=1, st2=1, pad=1, w_base=0, b_base=0),                        # all padding but one pixel
        dict(H=255, W=4, C=1, KH=3, KW=3, Cout=1, st2=0, pad=1, w_base=0, b_base=0),                      # H = 255 with padding
        dict(H=3, W=255, C=1, KH=3, KW=3, Cout=1, st2=1, pad=0, w_base=0, b_base=0),                      # W = 255 with stride
    ]
    for i, L in enumerate(cases):
        await run_cov(bus, dut, rng, nrng, L, f'limit {i}: ')


@cocotb.test()
async def test_mem_reads(dut):
    """one read each, alternating memories and buffers: each returns its own word"""
    await start_clock(dut)
    bus = Bus(dut)
    if DDR:
        await ddr_ready(bus)
    await bus.write(WBUF + STRIDE * 100, 0x11223344)
    await bus.write(WBUF + STRIDE * 100 + 4, 0x55667788)
    await bus.write(BIAS + 4 * 500, 0x0BADCAFE)
    await bus.write(ACT[0] + 65532, 0xA5A5A5A5)
    await bus.write(ACT[1] + 12, 0x01020304)
    # DDR2: the window reads 0, the word comes back through DDR_RADDR / DDR_RDATA
    assert await bus.read_mem(WBUF + STRIDE * 100) == (0 if DDR else 0x11223344)
    assert await bus.read_mem(WBUF + STRIDE * 100 + 4) == (0 if DDR else 0x55667788)
    if DDR:
        await bus.write(CSR + 0x84, 100)
        for _ in range(1000):
            if await bus.read(CSR + 0x80) & 4:
                break
        assert await bus.read(CSR + 0x90) == 0x11223344
        assert await bus.read(CSR + 0x94) == 0x55667788
        cov().hit('ddr:rb:after_write')
        cov().save()
    assert await bus.read_mem(BIAS + 4 * 500) == 0x0BADCAFE
    assert await bus.read_mem(ACT[0] + 65532) == 0xA5A5A5A5
    assert await bus.read_mem(ACT[1] + 12) == 0x01020304


@cocotb.test()
async def test_errors(dut):
    await start_clock(dut)
    bus = Bus(dut)
    base = dict(H=10, W=10, C=1, KH=3, KW=3, Cout=8, st2=0, pad=1, w_base=0, b_base=0)
    bad = [
        dict(base, KH=1, KW=1),                    # padding with anything but 3x3
        dict(base, KH=3, KW=5),
        dict(base, pad=0, H=2),                    # kernel over the input, no padding
        dict(base, H=256 - 1, W=255, C=2),         # input over 64 KB
        dict(base, H=128, W=128, KH=1, KW=1, pad=0, Cout=5),  # output over 64 KB
        dict(base, w_base=WB_DEPTH - 8),           # weights past the end
        dict(base, b_base=512 - 7),                # bias past the end
    ]
    names = ['pad_not_3x3', 'pad_not_3x3', 'kh_gt_h', 'in_big', 'out_big', 'w_end', 'b_end']
    if DDR:
        bad.append(dict(base, C=RING // 9 + 1, H=4, W=4))   # K over the weight ring
        names.append('k_ring')
    for i, L in enumerate(bad):
        st, _ = await run(bus, dut, regs_for(L, 0, 1, 1, 1, 0))
        assert st & 6 == 6, f'case {i} {L}: STATUS {st:#x}'
        cov().hit('ddr:big:k_ring_err' if names[i] == 'k_ring' else 'big:err:' + names[i])
    cov().save()


@cocotb.test()
async def test_mem_reads_gap(dut):
    """a read of another word, then a cycle in which the address bus moves, as on the real core
    (its MMIO address is whatever the instruction in MEM computed, load or not), then the read:
    it must return its own word, whatever was on the bus before it"""
    from cocotb.triggers import RisingEdge, FallingEdge, ReadOnly
    await start_clock(dut)
    bus = Bus(dut)
    words = {} if DDR else {WBUF + 8 * 7 + 4: 0x55667788, WBUF + 8 * 7: 0x11223344}
    words.update({
             ACT[0] + 4 * 3: 0x0C0B0A09, ACT[0] + 4 * 0: 0x03020100,
             ACT[1] + 4 * 1: 0x07060504, ACT[1] + 4 * 2: 0x0B0A0908})
    for a, v in words.items():
        await bus.write(a, v)
    others = list(words)
    for a, v in words.items():
        for k, junk in enumerate((0x00000000, 0x0000000C, 0x00000004, 0xFFFFFFF8)):
            await bus.read_mem(others[(others.index(a) + 1 + k) % len(others)])
            dut.adr.value = junk                    # an ALU result, no strobe
            await RisingEdge(dut.clk)
            await FallingEdge(dut.clk)
            got = await bus.read_mem(a)
            assert got == v, f'{a:#x} after bus address {junk:#x} in between: {got:#x}, want {v:#x}'


# ---- detector layers, SOFT_RST, functional coverage (fcov group big) ---------------------------

def big_bins(L):
    """the fcov bins one exact run of layer L covers"""
    Ho, Wo = out_shape(L)
    cols = globals().get('COLS', 8)
    n_nt = (L['Cout'] + cols - 1) // cols
    b = [f'big:mode:st{L["st2"]}_pad{L["pad"]}', f'big:width:{(Wo - 1) % 8 + 1}']
    if L['C'] * L['H'] * L['W'] == 65536: b.append('big:in:max')
    if Ho * Wo * L['Cout'] == 65536: b.append('big:out:max')
    if L['w_base'] + n_nt * L['C'] * L['KH'] * L['KW'] == globals().get('WB_DEPTH', 32768): b.append('big:w_end:max')
    if L['b_base'] + n_nt * cols == 512: b.append('big:b_end:max')
    if L['pad'] and L['H'] == 1 and L['W'] == 1: b.append('big:pad:1x1_in')
    if L['H'] == 255: b.append('big:h:255')
    if L['W'] == 255: b.append('big:w:255')
    if n_nt >= 3: b.append('big:nt:3plus')
    if PIPE: b.append('big:pad' if L['C'] * L['KH'] * L['KW'] < P_MIN else 'big:no_pad')
    return b


async def run_cov(bus, dut, rng, nrng, L, tag='', zs=None, x=None):
    await run_one(bus, dut, rng, nrng, L, tag, zs, x)
    for b in big_bins(L):
        cov().hit(b)
    cov().save()


@cocotb.test()
async def test_det_layers(dut):
    """every layer of the detector, at its own W_BASE / B_BASE, back to back. ZSKIP: with
    zero skipping on, each fed the real activations of the golden frame (golden/det_golden.npz),
    so RUN_CYCLES is checked on the detector's own zeros"""
    import det_netdef as nd
    rng = seed()
    nrng = np.random.default_rng(rng.randrange(1 << 30))
    await start_clock(dut)
    bus = Bus(dut)
    gold = np.load(os.path.join(os.path.dirname(im.__file__), '..', 'golden', 'det_golden.npz')) if ZSKIP else None
    prev = 'frame'
    for D in nd.layout():
        L = dict(H=D['H'], W=D['W'], C=D['C'], KH=3, KW=3, Cout=D['Cout'], st2=int(D['stride'] == 2),
                 pad=1, w_base=D['W_BASE'], b_base=D['B_BASE'])
        if ZSKIP:
            await run_cov(bus, dut, rng, nrng, L, f'{D["name"]}: ', zs=1, x=gold[prev])
            prev = D['name']
        else:
            await run_cov(bus, dut, rng, nrng, L, f'{D["name"]}: ')
        cov().hit(f'big:layer:{D["name"]}')
    cov().hit('big:back_to_back')
    if ZSKIP:
        cov().hit('zs:det_layers')
    if DDR:
        cov().hit('ddr:big:layers')
    cov().save()


@cocotb.test()
async def test_mem_reads_random(dut):
    """reads in random order with the bus address wandering while each waits for its ack and
    between them (the core's address changes every cycle): every memory, both weight halves.
    Each read comes right after a read of some other word, which a slave that answered one
    read late would return instead"""
    rng = seed()
    await start_clock(dut)
    bus = Bus(dut)
    wb_words = globals().get('WB_DEPTH', 32768) * globals().get('STRIDE', 8) // 4
    pick = [('act0', lambda: ACT[0] + 4 * rng.randrange(16384)),
            ('act1', lambda: ACT[1] + 4 * rng.randrange(16384)),
            ('wbuf', lambda: WBUF + 4 * rng.randrange(wb_words)),
            ('bias', lambda: BIAS + 4 * rng.randrange(512))]
    if DDR:
        pick = [p for p in pick if p[0] != 'wbuf']     # write-only in the DDR2 build
    want = {}
    for _ in range(400):
        name, f = rng.choice(pick)
        a = f()
        v = rng.randrange(1 << 32)
        await bus.write(a, v)
        want[a] = (name, v)
    for a in rng.sample(sorted(want), len(want)):
        name, v = want[a]
        await bus.read_mem(rng.choice(sorted(want)))
        for _ in range(rng.randrange(0, 4)):        # idle cycles, a random address on the bus
            dut.adr.value = rng.randrange(1 << 32)
            await FallingEdge(dut.clk)
        got = await bus.read_mem(a)
        assert got == v, f'{name} {a:#x}: read {got:#x}, wrote {v:#x}'
        cov().hit(f'big:mem:{name}')
    cov().hit('big:mem:adr_between_reads')
    cov().save()


@cocotb.test()
async def test_soft_reset_big(dut):
    """SOFT_RST anywhere in a BIG run (its longer read and write pipelines): nothing is written
    after it, and the next layer is exact"""
    from test_accel import StateMon
    rng = seed()
    nrng = np.random.default_rng(rng.randrange(1 << 30))
    await start_clock(dut)
    bus = Bus(dut)
    mon = StateMon(dut)
    # PIPE: every other SOFT_RST lands in the last 40 cycles of the run, where PUSH, FLUSH
    # and the last drain (running by itself after the FSM moved on) are. Then a sweep over
    # every cycle of the start and the end of one small layer, for the one-cycle states
    sweep = dict(H=5, W=9, C=1, KH=3, KW=3, Cout=4, st2=0, pad=1, w_base=0, b_base=0)
    n_sw = cycles(sweep)
    offs = list(range(0, 30)) + list(range(n_sw - 36, n_sw)) if PIPE else []
    for t in range((48 if PIPE else 12) + len(offs)):
        if t >= len(offs):
            L = dict(H=rng.randrange(3, 12), W=rng.randrange(3, 30), C=rng.randrange(1, 4), KH=3, KW=3,
                     Cout=rng.randrange(1, 20), st2=rng.randrange(2), pad=rng.randrange(2), w_base=0, b_base=0)
        else:
            L = sweep
        # ZSKIP: every third one skips zeros, on sparse input so the FIFO holds a mix of kept
        # and dropped slots when SOFT_RST lands (all zeros would make every tile one cycle)
        zs = int(ZSKIP and t >= len(offs) and t % 3 == 2)
        if zs:
            x0, _ = sparse_input(rng, nrng, L['C'], L['H'], L['W'])
        else:
            x0 = np.zeros((L['C'], L['H'], L['W']), np.int8)
        await bus.write_bytes(ACT[0], as_bytes(x0))
        for o, v in regs_for(L, 0, 1, 1, 0, 0, zs).items():
            await bus.write(CSR + o, v)
        await bus.write(CSR, 1)
        n = expect_cycles(L, x0, zs)
        if t < len(offs):
            wait = offs[t]
        else:
            wait = rng.randrange(max(0, n - 40), n) if PIPE and t % 2 else rng.randrange(n)
        for _ in range(wait):
            await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        await bus.write(CSR, 2)
        await bus.read(CSR + 4)                   # BUSY drops one cycle after the CTRL write
        assert await bus.read(CSR + 4) == 0
        for _ in range(12):
            await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        assert not mon.late, mon.late[:3]
        if PIPE and mon.seen and mon.seen[-1] in ('BIAS', 'LOAD', 'FEED', 'PAD', 'PUSH', 'FLUSH'):
            cov().hit(f'big:soft_rst_in:{mon.seen[-1]}')
        if PIPE and mon.seen:
            if mon.draining[-1]:
                cov().hit('big:soft_rst:draining')
        if zs and mon.seen and mon.seen[-1] in ('BIAS', 'FEED', 'PUSH', 'FLUSH'):
            cov().hit(f'zs:soft_rst_in:{mon.seen[-1]}')
        await run_cov(bus, dut, rng, nrng, L, f'after SOFT_RST #{t}: ')
    cov().hit('big:soft_rst_mid_run')
    if DDR:
        cov().hit('ddr:big:soft_rst')
    cov().save()


@cocotb.test()
async def test_big_extremes(dut):
    """the counters only the BIG memories can stretch: K up to the weight buffer, a 255x255
    output (offsets past 2^15, the drain address past 2^18), Cout 255 (32 column tiles)"""
    rng = seed()
    nrng = np.random.default_rng(rng.randrange(1 << 30))
    await start_clock(dut)
    bus = Bus(dut)
    C = min(145, (RING if DDR else globals().get('WB_DEPTH', 32768)) // 225)
    cases = [('big:k:max', dict(H=15, W=15, C=C, KH=15, KW=15, Cout=8, st2=0, pad=0, w_base=0, b_base=0)),
             ('big:out:255x255', dict(H=255, W=255, C=1, KH=1, KW=1, Cout=1, st2=0, pad=0, w_base=0, b_base=0)),
             ('big:cout:255', dict(H=1, W=1, C=1, KH=1, KW=1, Cout=255, st2=0, pad=0, w_base=0, b_base=0))]
    for b, L in cases:
        await run_cov(bus, dut, rng, nrng, L, b + ': ')
        cov().hit(b)
    cov().save()

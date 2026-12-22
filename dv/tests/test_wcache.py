"""The weight ring (rtl/accel/wcache.sv) with ddr_bridge and the MIG model behind it
(dv/tb/wcache_tb.sv). Python plays the engine: it asks for a block, waits for the grant, takes
it, and reads it back at random while the filler keeps running ahead; every word read must be
the DDR2 word it stands for. The model starts out holding a pattern (word w = pattern(w)), and
drops app_rdy / app_wdf_rdy at random.

  test_stream        the detector's own block sequence, twice (frame after frame): one miss a
                     frame, everything else already there; every word fetched once a frame
  test_random_blocks blocks anywhere: behind the window, in reach, past it, wrapping the ring,
                     as long as the ring, at the end of the weight space
  test_writes        write combining (full lines, byte lanes, word changes, idle flush), readback,
                     a ring that sees the new weights, readback restarted, overflow before
                     calibration and its clear
  test_reset_inflight  rst_n while reads are in flight: nothing stale lands afterwards
"""
import os

import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, ReadOnly

from common import start_clock, seed
from fcov import cov

DEPTH = 256                      # wcache_tb DEPTH
SPACE = 1 << 14                  # weight words (AW = 14)
M32 = 0xFFFFFFFF
MEM = {}                         # every word written so far: the model keeps them across tests


def pattern(w):
    """mig_ui_model PATTERN: {w ^ 5A5A5A5A, ~w, w * 2654435761, w}, low word first"""
    return (w & M32) | ((w * 2654435761) & M32) << 32 | (~w & M32) << 64 | ((w ^ 0x5A5A5A5A) & M32) << 96


class Engine:
    """The engine's side of the ring, driven on falling edges."""

    def __init__(self, dut, mem):
        self.d, self.mem = dut, mem
        d = dut
        for s in ('req', 'take', 'rd_en', 'bw_en', 'rb_start', 'ovf_clr'):
            getattr(d, s).value = 0
        d.mig_rst_n.value = 1
        d.req_base.value = 0
        d.req_len.value = 0
        d.rd_addr.value = 0
        self.window_end = None           # the end of the last block taken (where a stream goes on)

    async def tick(self, n=1):
        for _ in range(n):
            await RisingEdge(self.d.clk)
        await FallingEdge(self.d.clk)

    async def block(self, base, n, rng, min_hold=17):
        """ask for [base, base + n), take it, check reads of it; return the cycles waited past
        min_hold (the BIAS cycles the real engine spends anyway)"""
        d = self.d
        filling = int(d.filling.value)
        d.req.value = 1
        d.req_base.value = base
        d.req_len.value = n
        waited = 0
        await self.tick(min_hold)
        while not int(d.gnt.value):
            await self.tick()
            waited += 1
            assert waited < 20000, f'block {base}+{n}: no grant'
        ga = int(d.gnt_addr.value)
        assert ga == base % DEPTH, f'block {base}: grant at {ga}, want {base % DEPTH}'
        d.take.value = 1
        await self.tick()
        d.take.value = 0
        d.req.value = 0
        if filling:
            cov().hit('ddr:req:during_fill')
        if base % DEPTH + n > DEPTH:
            cov().hit('ddr:req:wraps')
        if n == DEPTH:
            cov().hit('ddr:req:len_max')
        cov().hit('ddr:req:hit_waited' if waited else 'ddr:req:hit_ready')
        # the tile loop: random reads of the block, while the filler runs on
        ks = list(range(n)) + [rng.randrange(n) for _ in range(rng.randrange(n))]
        for k in ks:
            await self.read_check(base, ga, k)
            if rng.random() < 0.05:
                await self.tick(rng.randrange(1, 30))
        self.window_end = base + n
        return waited

    async def read_check(self, base, ga, k):
        d = self.d
        d.rd_en.value = 1
        d.rd_addr.value = (ga + k) % DEPTH
        await self.tick()
        d.rd_en.value = 0
        got = int(d.rd_data.value)
        want = self.mem(base + k)
        assert got == want, f'word {base + k} (block {base}, k {k}): {got:#034x}, want {want:#034x}'


async def setup(dut):
    await start_clock(dut)
    eng = Engine(dut, lambda w: MEM.get(w, pattern(w)))
    return eng, MEM


async def wait_calib(eng):
    for _ in range(2000):
        if int(eng.d.calib.value):
            return
        await eng.tick()
    raise AssertionError('no calibration')


def det_blocks():
    import det_netdef as nd
    out = []
    for L in nd.layout():
        for nt in range(L['N_pad'] // nd.COLS):
            out.append((L['W_BASE'] + nt * L['K'], L['K']))
    return out


@cocotb.test()
async def test_stream(dut):
    """frame after frame of the detector's blocks: after each frame's first miss, never a wait
    beyond the latency the BIAS cycles hide... except where a block is longer than the ring can
    run ahead: DEPTH here is 256, so the detector's blocks (up to 864) are scaled down until two
    fit the ring, as two of the real ones fit the real 2048-word ring: K -> K mod 120 + 8"""
    rng = seed()
    eng, _ = await setup(dut)
    blocks, base = [], 0
    for _, k in det_blocks():
        k = k % 120 + 8
        blocks.append((base, k))
        base += k
    end = base
    for frame in range(2):
        f0 = int(dut.fill_words.value)
        waits = []
        for i, (b, k) in enumerate(blocks):
            w = await eng.block(b, k, rng)
            waits.append(w)
            # a few thousand cycles of compute per block, as in the real layers
            await eng.tick(rng.randrange(200, 1500))
        late = [(i, w) for i, w in enumerate(waits[1:], 1) if w]
        assert not late, f'frame {frame}: blocks that waited after the first: {late[:5]}'
        cov().hit('ddr:req:miss_start' if frame == 0 else 'ddr:req:miss_back')
        fetched = int(dut.fill_words.value) - f0
        # every word once (the filler runs ahead to the end of the window, at most a ring more)
        assert end <= fetched <= end + DEPTH, f'frame {frame}: fetched {fetched} words for {end}'
        dut._log.info(f'frame {frame}: {len(blocks)} blocks, first waited {waits[0]}, fetched {fetched}')
    assert int(dut.n_row_miss.value) > 0 and int(dut.n_refresh.value) > 0
    cov().hit('ddr:link:row_miss')
    cov().hit('ddr:link:refresh')
    cov().save()


@cocotb.test()
async def test_random_blocks(dut):
    rng = seed()
    eng, _ = await setup(dut)
    stalls = {'cmd': 0, 'wdf': 0}

    async def watch():
        while True:
            await RisingEdge(dut.clk)
            if int(dut.cmd_stalled.value):
                stalls['cmd'] += 1
    cocotb.start_soon(watch())
    # before calibration: the request waits for it
    await eng.block(100, 40, rng, min_hold=1)
    cov().hit('ddr:link:before_calib')
    for t in range(int(os.environ.get('N_ITEMS') or 120)):
        kind = rng.choice(['next', 'next', 'back', 'reach', 'far', 'wrap', 'max', 'end', 'any'])
        e = eng.window_end or 0
        if kind == 'next':
            n = rng.randrange(1, DEPTH // 2)
            b = e
        elif kind == 'back':
            n = rng.randrange(1, DEPTH)
            b = rng.randrange(0, max(1, e - n))
            cov().hit('ddr:req:miss_back')
        elif kind == 'reach':                   # ahead of the window, but inside the ring's reach
            n = rng.randrange(1, DEPTH // 4)
            b = e + rng.randrange(0, DEPTH // 2)
            cov().hit('ddr:req:ahead_in_reach')
        elif kind == 'far':
            n = rng.randrange(1, DEPTH)
            b = e + DEPTH + rng.randrange(0, 2000)
            cov().hit('ddr:req:miss_far')
        elif kind == 'wrap':
            n = rng.randrange(DEPTH // 2, DEPTH)
            b = rng.randrange(0, SPACE - n) // DEPTH * DEPTH + DEPTH - rng.randrange(1, n)
        elif kind == 'max':
            n = DEPTH
            b = rng.randrange(0, SPACE - n)
        elif kind == 'end':                     # the last words of the weight space
            n = rng.randrange(1, DEPTH)
            b = SPACE - n - rng.randrange(0, 3)
            cov().hit('ddr:link:space_end')
        else:
            n = rng.randrange(1, DEPTH + 1)
            b = rng.randrange(0, SPACE - n + 1)
        b = max(0, min(b, SPACE - n))
        await eng.block(b, n, rng, min_hold=rng.choice([1, 2, 17]))
        await eng.tick(rng.randrange(0, 400))
    assert stalls['cmd'] > 0, 'the model never stalled a command'
    cov().hit('ddr:link:stall_cmd')
    cov().save()


async def bus_write(eng, word, lane, data, sel=0xF):
    d = eng.d
    d.bw_en.value = 1
    d.bw_word.value = word
    d.bw_lane.value = lane
    d.bw_data.value = data
    d.bw_sel.value = sel
    await eng.tick()
    d.bw_en.value = 0


async def readback(eng, word, restart_first=None):
    d = eng.d
    if restart_first is not None:               # a readback abandoned for another
        d.rb_start.value = 1
        d.rb_addr.value = restart_first
        await eng.tick()
        d.rb_start.value = 0
        await eng.tick(eng.rng.randrange(0, 40))
    d.rb_start.value = 1
    d.rb_addr.value = word
    await eng.tick()
    d.rb_start.value = 0
    for _ in range(3000):
        if int(d.rb_valid.value):
            return int(d.rb_data.value)
        await eng.tick()
    raise AssertionError(f'readback of {word} never came')


def merge(old, lane, data, sel):
    for byte in range(4):
        if sel >> byte & 1:
            sh = 32 * lane + 8 * byte
            old = old & ~(0xFF << sh) | ((data >> (8 * byte)) & 0xFF) << sh
    return old


@cocotb.test()
async def test_writes(dut):
    rng = seed()
    eng, mem = await setup(dut)
    eng.rng = rng
    # before calibration nothing leaves the bridge: 16 commands fill its FIFO, then a line
    # waits, and the next word change has nowhere to go -> OVF
    for w in range(40):
        await bus_write(eng, 5000 + w, 0, w)
        mem[5000 + w] = merge(mem.get(5000 + w, pattern(5000 + w)), 0, w, 0xF)
        if int(dut.ovf.value):
            break
    assert int(dut.ovf.value), 'no OVF with DDR2 not calibrated'
    cov().hit('ddr:wr:ovf')
    await wait_calib(eng)
    for _ in range(200):
        if int(dut.wr_idle.value):
            break
        await eng.tick()
    dut.ovf_clr.value = 1
    await eng.tick()
    dut.ovf_clr.value = 0
    assert not int(dut.ovf.value)
    cov().hit('ddr:wr:ovf_clear')
    for w in range(5000, 5040):                 # whichever of those landed: ask DDR2
        mem[w] = await readback(eng, w)
    # a readback straight after a partial write: it must wait for the line still gathering
    for w, lane, sel in ((6000, 1, 0x5), (6001, 3, 0xF), (6002, 0, 0x8)):
        await bus_write(eng, w, lane, 0xCAFEF00D, sel)
        mem[w] = merge(mem.get(w, pattern(w)), lane, 0xCAFEF00D, sel)
        got = await readback(eng, w)
        assert got == mem[w], f'readback right after a write to {w}: {got:#034x}, want {mem[w]:#034x}'

    for t in range(int(os.environ.get('N_ITEMS') or 60)):
        kind = rng.choice(['line', 'partial', 'scatter'])
        base = rng.randrange(0, SPACE - 64)
        if kind == 'line':                      # four lanes of one word, in order: one DDR write
            for w in range(base, base + rng.randrange(1, 6)):
                for lane in range(4):
                    v = rng.randrange(1 << 32)
                    await bus_write(eng, w, lane, v)
                    mem[w] = merge(mem.get(w, pattern(w)), lane, v, 0xF)
            cov().hit('ddr:wr:full_line')
        elif kind == 'partial':                 # byte lanes, then quiet: the idle flush
            w = base
            for _ in range(rng.randrange(1, 4)):
                lane, sel, v = rng.randrange(4), rng.randrange(1, 16), rng.randrange(1 << 32)
                await bus_write(eng, w, lane, v, sel)
                mem[w] = merge(mem.get(w, pattern(w)), lane, v, sel)
            cov().hit('ddr:wr:partial')
            # quiet long enough for the idle flush, or a readback straight away: it must wait
            # for the line still gathering (a readback used to overtake it)
            await eng.tick(rng.choice([0, 1, 12]))
            cov().hit('ddr:wr:idle_flush')
        else:                                   # a different word every other cycle, lanes all over
            for _ in range(rng.randrange(2, 10)):
                w = base + rng.randrange(8)
                lane, v = rng.randrange(4), rng.randrange(1 << 32)
                await bus_write(eng, w, lane, v)
                await eng.tick()                # no faster than the CPU's store loop (one a
                                                # cycle, each a new word, outruns DDR2: OVF)
                mem[w] = merge(mem.get(w, pattern(w)), lane, v, 0xF)
            cov().hit('ddr:wr:word_change')
        assert not int(dut.ovf.value), f'OVF with DDR2 running: item {t} {kind}'
        # readback of a written word and of an untouched one, sometimes restarted
        w = rng.choice(sorted(mem))
        got = await readback(eng, w, restart_first=rng.randrange(SPACE) if rng.random() < 0.3 else None)
        assert got == mem[w], f'readback {w}: {got:#034x}, want {mem[w]:#034x}'
        cov().hit('ddr:rb:read')
        cov().hit('ddr:rb:after_write')
        if rng.random() < 0.3:
            cov().hit('ddr:rb:restart')
        # the ring sees the new weights: a block over what was written
        if rng.random() < 0.5:
            b = max(0, min(w - rng.randrange(0, 20), SPACE - 64))
            await eng.block(b, rng.randrange(21, 64), rng)
            cov().hit('ddr:wr:invalidates')
            cov().hit('ddr:wr:then_fill_sees_it')
            # readback while the filler runs on
            if int(dut.filling.value):
                w2 = rng.randrange(SPACE)
                got = await readback(eng, w2)
                assert got == mem.get(w2, pattern(w2))
                cov().hit('ddr:rb:while_filling')
    assert int(dut.n_writes.value) > 0
    cov().save()


@cocotb.test()
async def test_wdf_stall(dut):
    """a weight upload at full speed: consecutive words, four lanes each, one bus write a cycle,
    with the model stalling the write data now and then (words all over DDR2 at this rate would
    open a new row every time and outrun it: OVF)"""
    rng = seed()
    eng, mem = await setup(dut)
    eng.rng = rng
    await wait_calib(eng)
    # the filler is running ahead (up to 32 reads queued at the port) when the upload starts:
    # the write queue holds the lines until the reads ahead of them are gone
    await eng.block(rng.randrange(SPACE - DEPTH), 8, rng)
    seen = 0
    base = rng.randrange(SPACE - 400)
    for t in range(400):
        w = base + t
        for lane in range(4):
            v = rng.randrange(1 << 32)
            await bus_write(eng, w, lane, v)
            mem[w] = merge(mem.get(w, pattern(w)), lane, v, 0xF)
            seen += int(dut.wdf_stalled.value)
    for _ in range(100):
        await eng.tick()
        seen += int(dut.wdf_stalled.value)
    assert not int(dut.ovf.value), 'OVF'
    for w in rng.sample(sorted(mem), 20):
        assert await readback(eng, w) == mem[w]
    assert seen, 'the model never stalled write data'
    cov().hit('ddr:link:stall_wdf')
    cov().save()


@cocotb.test()
async def test_reset_inflight(dut):
    """resets in the middle of a fill (DDR latency 60 cycles, so reads are always out): a long
    SoC reset, a one-cycle rst_n pulse, a reset of the MIG itself. The bridge drops what the MIG
    still returns, and the ring then fills from scratch with the right words"""
    rng = seed()
    eng, _ = await setup(dut)
    eng.rng = rng
    await wait_calib(eng)
    for t in range(9):
        b = rng.randrange(0, SPACE - DEPTH)
        await eng.block(b, rng.randrange(1, 32), rng)
        # the filler is now running ahead: reset it in the middle
        for _ in range(rng.randrange(0, 30)):
            await eng.tick()
        kind = ['soc', 'pulse', 'mig'][t % 3]
        if kind == 'mig':
            dut.mig_rst_n.value = 0
            await eng.tick(rng.randrange(1, 20))
            dut.mig_rst_n.value = 1
            await wait_calib(eng)
            cov().hit('ddr:link:before_calib')
        else:
            dut.rst_n.value = 0
            await eng.tick(1 if kind == 'pulse' else rng.randrange(2, 5))
            dut.rst_n.value = 1
            await eng.tick(rng.randrange(1, 200))
        b = rng.randrange(0, SPACE - DEPTH)
        await eng.block(b, rng.randrange(1, DEPTH), rng)

    # a reset in the middle of an upload: each word holds its old or its new value, never a mix
    # of another word's, and the link works afterwards
    await wait_calib(eng)
    base = rng.randrange(SPACE - 64)
    new = {}
    for t in range(40):
        w = base + t
        for lane in range(4):
            v = rng.randrange(1 << 32)
            await bus_write(eng, w, lane, v)
            new[w] = merge(new.get(w, MEM.get(w, pattern(w))), lane, v, 0xF)
        if t == 25:
            dut.rst_n.value = 0
            await eng.tick(2)
            dut.rst_n.value = 1
            await wait_calib(eng)
    for w in range(base, base + 40):
        got = await readback(eng, w)
        old_v = MEM.get(w, pattern(w))
        lanes_ok = all(((got >> (32 * l)) & 0xFFFFFFFF) in ((old_v >> (32 * l)) & 0xFFFFFFFF,
                                                           (new[w] >> (32 * l)) & 0xFFFFFFFF)
                       for l in range(4))
        assert lanes_ok, f'word {w} after a reset mid-upload: {got:#034x}'
        MEM[w] = got
    cov().hit('ddr:link:reset_inflight')
    cov().save()


@cocotb.test()
async def test_restart_storm(dut):
    """many restarts while reads are still out (DDR latency 60): misses, bus writes and new
    readbacks every few cycles. Every dropped read must stay dropped however many restarts
    happen before it returns (a 3-bit generation tag used to wrap after 8)"""
    rng = seed()
    eng, mem = await setup(dut)
    eng.rng = rng
    await wait_calib(eng)
    d = dut
    for t in range(8):
        for _ in range(rng.randrange(8, 20)):
            kind = rng.choice(['miss', 'write', 'rb'])
            if kind == 'miss':                      # ask for a far block for a cycle or two
                d.req.value = 1
                d.req_base.value = rng.randrange(0, SPACE - DEPTH)
                d.req_len.value = rng.randrange(1, 64)
                await eng.tick(rng.randrange(1, 3))
                d.req.value = 0
            elif kind == 'write':
                w = rng.randrange(SPACE)
                lane, v = rng.randrange(4), rng.randrange(1 << 32)
                await bus_write(eng, w, lane, v)
                mem[w] = merge(mem.get(w, pattern(w)), lane, v, 0xF)
            else:
                d.rb_start.value = 1
                d.rb_addr.value = rng.randrange(SPACE)
                await eng.tick()
                d.rb_start.value = 0
            await eng.tick(rng.randrange(0, 3))
        cov().hit('ddr:req:miss_far')
        w = rng.choice(sorted(mem)) if mem and rng.random() < 0.5 else rng.randrange(SPACE)
        got = await readback(eng, w)
        assert got == mem.get(w, pattern(w)), f'storm {t}: readback {w}'
        await eng.block(rng.randrange(0, SPACE - DEPTH), rng.randrange(1, 256), rng)
    cov().save()

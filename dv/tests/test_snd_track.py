"""rtl/snd_track.sv: the sound tracker's registers, its direction finding against the
beamformer's bit-exact model (beamformer/model/bfmodel.py), and the pan servo's pulses.

  test_registers   reset values; every RW register written with random data and byte
                   selects and read back; read-only registers ignore writes; the unused
                   offsets read 0
  test_direction   a simulated room (beamformer/model/acoustics.py): a source at +30 deg, a
                   louder one at -45, a quieter one at +60. After every block, DOA, DOA_POW
                   and all 37 beam powers (through POW_IDX/POW) must equal the model's, the
                   block count must step by one, and PEAK must hold the loudest block since
                   it was last cleared (a write of the sequence number just read; a stale
                   one doesn't clear), including a clear in the same clock as a block ends.
                   The servo moves during one block (the loud -45 one): DOA flags it as
                   moved and PEAK skips it
  test_servo       pulse widths and period in clocks; off until CTRL[0], then on a period
                   boundary; the slew limit stepping up and down; the end-stop clamp (and
                   lo > hi); step 0 jumping; the moving and period bits; turning off mid-pulse
                   finishes that pulse and sends no more

dv/Makefile builds snd_track_tb with BLOCK_LOG2=8 (256-sample blocks) and a 10 MHz servo
timebase with a 3 ms period, so a servo period is 30,000 clocks.
"""
import os
import sys

import cocotb
import numpy as np
from cocotb.triggers import RisingEdge, FallingEdge, ReadOnly, Timer

from common import seed
from fcov import cov

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'beamformer', 'model'))
import bfmodel as M          # noqa: E402
import acoustics as A        # noqa: E402

BLOCK_LOG2 = 8
US = 10                      # clocks per microsecond in this build
PERIOD = 3000 * US           # clocks per servo period
FPB = M.CIC_R * M.FIR_DEC    # PDM frames per audio sample

CTRL, DOA, DOA_POW, PEAK, PEAK_POW, POW_IDX, POW = 0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18
TGT, CUR, STEP, LIM = 0x20, 0x24, 0x28, 0x2C


def merge(old, d, sel):
    for i in range(4):
        if sel >> i & 1:
            old = (old & ~(0xFF << 8 * i)) | (d & (0xFF << 8 * i))
    return old & 0xFFFFFFFF


class Bus:
    def __init__(self, dut):
        self.dut = dut
        dut.stb.value = 0
        dut.we.value = 0
        dut.adr.value = 0
        dut.dat_w.value = 0
        dut.sel.value = 0

    async def access(self, adr, we, d=0, sel=0xF):
        dut = self.dut
        await FallingEdge(dut.clk)
        dut.stb.value = 1
        dut.we.value = we
        dut.adr.value = 0x18000000 | adr
        dut.dat_w.value = d
        dut.sel.value = sel
        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        dut.stb.value = 0
        dut.we.value = 0
        assert dut.ack.value == 1, f'no ack at {adr:#x}'
        return dut.dat_r.value.integer

    async def read(self, adr):
        return await self.access(adr, 0)

    async def write(self, adr, d, sel=0xF):
        await self.access(adr, 1, d, sel)


async def reset(dut, mics=False):
    dut.rst_n.value = 0
    dut.pdm_go.value = 0
    bus = Bus(dut)
    for _ in range(5):
        await RisingEdge(dut.clk)
    dut.pdm_go.value = int(mics)  # the mics start with the reset release, as in bf_tb
    dut.rst_n.value = 1
    return bus


@cocotb.test()
async def test_registers(dut):
    rng = seed()
    c = cov()
    bus = await reset(dut)
    want = {CTRL: 0, POW_IDX: 0, TGT: 1500, STEP: 20, LIM: 2400 << 16 | 600}
    for a, v in want.items():
        assert await bus.read(a) == v, f'reset {a:#x}'
    assert await bus.read(PEAK) == 0
    assert (await bus.read(CUR)) & 0xFFF == 1500
    mask = {CTRL: 0x1, POW_IDX: 0x3F, TGT: 0xFFF, STEP: 0xFFF, LIM: 0x0FFF0FFF}
    for _ in range(300):
        a = rng.choice(list(mask))
        d = rng.randrange(1 << 32)
        sel = rng.randrange(16)
        await bus.write(a, d, sel)
        want[a] = merge(want[a], d, sel) & mask[a]
        got = await bus.read(a)
        assert got == want[a], f'{a:#x}: read {got:#x} want {want[a]:#x}'
        c.hit(f'snd:reg:{a:02x}')
    # read-only registers ignore writes; nothing else in the window decodes
    for a in (DOA, DOA_POW, PEAK_POW, POW, CUR):
        before = await bus.read(a)
        await bus.write(a, 0xFFFFFFFF)
        after = await bus.read(a)
        if a == CUR:
            before &= ~(1 << 17)
            after &= ~(1 << 17)       # the period bit runs on its own
        assert before == after, f'{a:#x} changed on a write'
    for a in [0x1C] + list(range(0x30, 0x100, 4)):
        await bus.write(a, 0xFFFFFFFF)
        assert await bus.read(a) == 0, f'{a:#x} should read 0'
    c.hit('snd:unmapped')
    # POW_IDX above the last beam reads 0
    await bus.write(POW_IDX, 37)
    assert await bus.read(POW) == 0
    await bus.write(POW_IDX, 63)
    assert await bus.read(POW) == 0
    c.save()


async def wait_block(dut, bus, last_n, limit_us=60000):
    """Poll DOA until its block count moves; returns (count, beam, moved)."""
    for _ in range(limit_us // 20):
        v = await bus.read(DOA)
        if (v >> 8) & 0xFF != last_n:
            return (v >> 8) & 0xFF, v & 0x3F, v >> 16 & 1
        await Timer(20, units='us')
    raise AssertionError('no new block')


def direction_scene():
    """PDM bits: +30 deg, then a louder source at -45, then a quieter voice at +60, two
    blocks each, and a short tail so the last block finishes."""
    seg = FPB * (2 << BLOCK_LOG2)
    scene = [([(A.noise_band(500, 4000, seed=3), 30)], 1.0),
             ([(A.noise_band(500, 4000, seed=4), -45)], 2.0),
             ([(A.voice(seed=5), 60)], 0.5)]
    return np.vstack([A.scene(src, n=seg, seed=20 + i, scale=0.3 * amp)
                      for i, (src, amp) in enumerate(scene)]
                     + [A.scene([(A.tone(1000), 0)], n=FPB * 300)])


def packed(bits):
    return (bits.astype(np.int64) << np.arange(M.NMIC)).sum(axis=1)


@cocotb.test()
async def test_direction(dut):
    c = cov()
    bits = direction_scene()
    ref = M.run_chain(bits, block_log2=BLOCK_LOG2)
    nb = len(ref['doa'])
    assert nb >= 6
    ref['doa_pow'] = [int(ref['powers'][k][d]) for k, d in enumerate(ref['doa'])]
    # the file was written by the Makefile's +PDM before the run; check it is this scene
    pdm = os.environ['SND_PDM']
    with open(pdm) as f:
        assert [int(l, 16) for l in f if l.strip()] == list(packed(bits)), 'stale PDM file'
    bus = await reset(dut, mics=True)
    n = 0
    peak = None
    seq = 0                       # PEAK's sequence number: steps each time it takes a block
    for k in range(nb):
        n2, beam, moved = await wait_block(dut, bus, n)
        assert moved == (k == 2), f'block {k}: moved {moved}'   # the servo jumps during block 2
        assert n2 == (n + 1) & 0xFF, f'block count {n} -> {n2}'
        n = n2
        assert beam == ref['doa'][k], f'block {k}: DOA {beam} model {ref["doa"][k]}'
        assert await bus.read(DOA_POW) == ref['doa_pow'][k]
        for b in range(M.NBEAM):
            await bus.write(POW_IDX, b)
            assert await bus.read(POW) == ref['powers'][k][b], f'block {k} beam {b}'
        if not moved and (peak is None or ref['doa_pow'][k] > peak[1]):
            peak = (ref['doa'][k], ref['doa_pow'][k])
            seq = (seq + 1) & 0xFF
        p = await bus.read(PEAK)
        assert p == (1 << 31 | seq << 8 | peak[0]), f'block {k}: PEAK {p:#x} want {peak} seq {seq}'
        assert await bus.read(PEAK_POW) == peak[1]     # the power of the PEAK just read
        c.hit('snd:block')
        if k == 1:
            # one servo step (STEP 0: a jump) during block 2: that block mustn't reach PEAK
            await bus.write(STEP, 0)
            await bus.write(CTRL, 1)
            await bus.write(TGT, 1600)
            c.hit('snd:moved_block')
        if k == 3:
            # clear: invalid until the next block, which then stands alone
            await bus.write(PEAK, (seq - 1) << 8 & 0xFF00)          # a stale number: no clear
            assert await bus.read(PEAK) >> 31, 'cleared with a stale sequence number'
            c.hit('snd:peak_stale_clear')
            await bus.write(PEAK, p)                                # what was read: clears
            assert not await bus.read(PEAK) >> 31, 'PEAK still valid after a clear'
            peak = None
            c.hit('snd:peak_clear')
        if k == 4:
            # a clear in the very clock the next block ends: that block is kept (as the only one)
            await RisingEdge(dut.dut.block_done)    # blk_d follows one clock later
            await RisingEdge(dut.clk)
            await FallingEdge(dut.clk)
            dut.stb.value = 1
            dut.we.value = 1
            dut.adr.value = 0x18000000 | PEAK
            dut.dat_w.value = p                       # the current sequence number
            dut.sel.value = 0xF
            await ReadOnly()
            assert dut.dut.blk_d.value == 1, 'clear not in the block-end clock'
            await RisingEdge(dut.clk)
            await FallingEdge(dut.clk)
            dut.stb.value = 0
            dut.we.value = 0
            peak = None
            c.hit('snd:peak_clear_same_clock')
    # the angles themselves: +30, then -45 (louder), then +60
    angs = [M.beam_angles()[d] for d in ref['doa']]
    assert angs[1] == 30 and angs[3] == -45 and angs[5] == 60, angs
    c.save()


async def pulse(dut):
    """The next whole pulse: (width, period) in clocks."""
    n = int(dut.n_pulse.value)
    while int(dut.n_pulse.value) == n:
        await FallingEdge(dut.servo)
        await RisingEdge(dut.clk)        # the monitor counts it one clock later
        await ReadOnly()
    await FallingEdge(dut.clk)
    return int(dut.last_width.value), int(dut.last_period.value)


@cocotb.test()
async def test_servo(dut):
    c = cov()
    bus = await reset(dut)
    # off: no pulses for three periods
    await Timer(3 * PERIOD * 10, units='ns')
    assert int(dut.n_pulse.value) == 0
    # on: the first pulse starts at a period boundary, 1500 us
    await bus.write(CTRL, 1)
    w, _ = await pulse(dut)
    assert w == 1500 * US
    w, p = await pulse(dut)
    assert (w, p) == (1500 * US, PERIOD)
    c.hit('snd:servo:on')
    # slew up by 20 us a period to 1700, then down to 1630 with step 50
    await bus.write(TGT, 1700)
    seen = []
    while True:
        w, _ = await pulse(dut)
        seen.append(w // US)
        cur = await bus.read(CUR)
        assert cur & 0xFFF == w // US, (cur, w)
        if w // US == 1700:
            assert not (cur >> 16) & 1, 'still moving at the target'
            break
        assert (cur >> 16) & 1, 'moving bit low on the way'
        assert len(seen) < 20
    assert seen == list(range(1520, 1701, 20)), seen
    c.hit('snd:servo:slew_up')
    await bus.write(STEP, 50)
    await bus.write(TGT, 1630)
    seen = [(await pulse(dut))[0] // US for _ in range(3)]
    assert seen[-1] == 1630 and 1650 in seen, seen
    c.hit('snd:servo:slew_down')
    # step 0 jumps; the clamp keeps the target inside [lo, hi]
    await bus.write(STEP, 0)
    await bus.write(TGT, 4000)
    for _ in range(2):
        w, _ = await pulse(dut)
    assert w == 2400 * US
    await bus.write(TGT, 0)
    for _ in range(2):
        w, _ = await pulse(dut)
    assert w == 600 * US
    await bus.write(LIM, 2000 << 16 | 1000)
    for _ in range(2):
        w, _ = await pulse(dut)
    assert w == 1000 * US
    c.hit('snd:servo:clamp')
    await bus.write(LIM, 900 << 16 | 1800)       # lo > hi: hi wins
    for _ in range(2):
        w, _ = await pulse(dut)
    assert w == 900 * US
    c.hit('snd:servo:lo_gt_hi')
    # the period bit toggles once per period
    t0 = (await bus.read(CUR)) >> 17 & 1
    await Timer(PERIOD * 10, units='ns')
    assert (await bus.read(CUR)) >> 17 & 1 != t0
    # off in the middle of a pulse: it still ends at full width, and no more follow
    await bus.write(LIM, 2400 << 16 | 600)
    await bus.write(TGT, 2000)
    for _ in range(2):
        await pulse(dut)
    await RisingEdge(dut.servo)
    await Timer(500 * US * 10, units='ns')
    n = int(dut.n_pulse.value)
    await bus.write(CTRL, 0)
    await FallingEdge(dut.servo)
    await RisingEdge(dut.clk)
    assert int(dut.last_width.value) == 2000 * US
    await Timer(3 * PERIOD * 10, units='ns')
    assert int(dut.n_pulse.value) == n + 1
    c.hit('snd:servo:off_mid_pulse')
    c.save()


if __name__ == '__main__':
    # dv/Makefile: python3 tests/test_snd_track.py --pdm build/snd/pdm.hex
    out = sys.argv[sys.argv.index('--pdm') + 1]
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w') as f:
        f.write('\n'.join('%02x' % v for v in packed(direction_scene())) + '\n')

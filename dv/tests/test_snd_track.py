"""rtl/snd_track.sv: the sound tracker's registers, its direction finding against the
beamformer's bit-exact model (beamformer/model/bfmodel.py), and the pan servo's pulses.

  test_registers   reset values; every RW register written with random data and byte
                   selects and read back; read-only registers ignore writes; the unused
                   offsets read 0
  test_direction   a simulated room (beamformer/model/acoustics.py): a source at +30 deg, a
                   louder one at -45, a quieter one at +75 (beam 33). After every block, DOA, DOA_POW
                   and all 37 beam powers (through POW_IDX/POW) must equal the model's, the
                   block count must step by one, and PEAK must hold the loudest block since
                   it was last cleared (a write of the sequence number just read; a stale
                   one doesn't clear), including a clear in the same clock as a block ends,
                   and quieter blocks that leave it alone; then a full-scale block.
                   The servo moves during one block (the loud -45 one): DOA flags it as
                   moved and PEAK skips it
  test_servo       pulse widths and period in clocks; off until CTRL[0], then on a period
                   boundary; the slew limit stepping up and down; the end-stop clamp (and
                   lo > hi); step 0 jumping; the moving and period bits; turning off mid-pulse
                   finishes that pulse and sends no more

  test_stepper     the 360-degree drive's registers: a move (STAT moving, VEL, POS, the
                   STEP/DIR pins against a model motor, DOA's moved bit for a block heard
                   while it turned), homing both ways onto the switch, its polarity bit, a
                   homing that fails, setting POS (also to any 32-bit pattern), a move at
                   full speed (VMAX clamped to the pulse timing), EN following STP_CTRL[0]

dv/Makefile builds snd_track_tb with BLOCK_LOG2=8 (256-sample blocks) and a 10 MHz servo
timebase with a 3 ms period, so a servo period is 30,000 clocks. `make snd` builds the line
array (RING=0, 37 beams); `make snd_ring` the circle (RING=1, 72 beams all the way round,
beamformer/mem/delay_tab_ring.hex) and checks it against the model's ring geometry.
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

RING = os.environ.get('SND_RING', '0') == '1' or '--ring' in sys.argv
if RING:
    M.geometry('ring').__enter__()       # for the whole run: model, acoustics, beam angles
BLOCK_LOG2 = 8
US = 10                      # clocks per microsecond in this build
PERIOD = 3000 * US           # clocks per servo period
FPB = M.CIC_R * M.FIR_DEC    # PDM frames per audio sample

CTRL, DOA, DOA_POW, PEAK, PEAK_POW, POW_IDX, POW = 0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18
TGT, CUR, STEP, LIM = 0x20, 0x24, 0x28, 0x2C
S_CTRL, S_STAT, S_POS, S_TGT, S_VMAX, S_ACC = 0x40, 0x44, 0x48, 0x4C, 0x50, 0x54
S_LO, S_HI, S_VHOME, S_HMAX, S_VEL = 0x58, 0x5C, 0x60, 0x64, 0x68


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
    dut.home_at.value = 1 << 30
    dut.home_w.value = 0
    dut.home_low.value = 1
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
    ident = M.NBEAM << 16 | int(RING) << 8          # CTRL's read-only part
    want = {CTRL: ident, POW_IDX: 0, TGT: 1500, STEP: 20, LIM: 2400 << 16 | 600,
            S_CTRL: 0x8, S_TGT: 0, S_VMAX: 9600, S_ACC: 48, S_LO: -7200 & 0xFFFFFFFF,
            S_HI: 7200, S_VHOME: 1200, S_HMAX: 10560}
    for a, v in want.items():
        assert await bus.read(a) == v, f'reset {a:#x}: {await bus.read(a):#x}'
    assert await bus.read(PEAK) == 0
    assert (await bus.read(CUR)) & 0xFFF == 1500
    assert await bus.read(S_STAT) == 0 and await bus.read(S_POS) == 0
    assert int(dut.stp_en_n.value) == 1
    full = 0xFFFFFFFF
    mask = {CTRL: 0x1, POW_IDX: 0x7F, TGT: 0xFFF, STEP: 0xFFF, LIM: 0x0FFF0FFF,
            S_CTRL: 0x9, S_TGT: full, S_VMAX: 0xFFFFF, S_ACC: 0xFFFF, S_LO: full, S_HI: full,
            S_VHOME: 0xFFFFF, S_HMAX: full}
    fixed = {CTRL: ident}
    for _ in range(300):
        a = rng.choice(list(mask))
        d = rng.randrange(1 << 32)
        sel = rng.randrange(16)
        if a == S_CTRL:
            d &= ~0x6                               # no homing here (test_stepper)
        await bus.write(a, d, sel)
        want[a] = merge(want[a], d, sel) & mask[a] | fixed.get(a, 0)
        got = await bus.read(a)
        assert got == want[a], f'{a:#x}: read {got:#x} want {want[a]:#x}'
        c.hit(f'snd:reg:{a:02x}')
    await bus.write(S_CTRL, 0)                      # stop anything the random values started
    # read-only registers ignore writes; nothing else in the window decodes
    for a in (DOA, DOA_POW, PEAK_POW, POW, CUR, S_STAT, S_VEL):
        before = await bus.read(a)
        await bus.write(a, 0xFFFFFFFF)
        after = await bus.read(a)
        if a == CUR:
            before &= ~(1 << 17)
            after &= ~(1 << 17)       # the period bit runs on its own
        assert before == after, f'{a:#x} changed on a write'
    for a in [0x1C, 0x30, 0x34, 0x38, 0x3C] + list(range(0x6C, 0x100, 4)):
        await bus.write(a, 0xFFFFFFFF)
        assert await bus.read(a) == 0, f'{a:#x} should read 0'
    c.hit('snd:unmapped')
    # POW_IDX above the last beam reads 0
    await bus.write(POW_IDX, M.NBEAM)
    assert await bus.read(POW) == 0
    await bus.write(POW_IDX, 127)
    assert await bus.read(POW) == 0
    c.save()


async def wait_block(dut, bus, last_n, limit_us=60000):
    """Poll DOA until its block count moves; returns (count, beam, moved)."""
    for _ in range(limit_us // 20):
        v = await bus.read(DOA)
        if (v >> 8) & 0xFF != last_n:
            return (v >> 8) & 0xFF, v & 0x7F, v >> 16 & 1
        await Timer(20, units='us')
    raise AssertionError('no new block')


# line: +30, then a louder -45, then a quieter voice at +75. Ring: the same, but from behind
# and the sides: +150, a louder -100, a voice at -30.
ANGS = (150, -100, -30) if RING else (30, -45, 75)


def direction_scene():
    """PDM bits: the three ANGS sources, two blocks each, a quiet stretch and a full-scale
    one, and a short tail so the last block finishes."""
    seg = FPB * (2 << BLOCK_LOG2)
    scene = [([(A.noise_band(500, 4000, seed=3), ANGS[0])], 1.0),
             ([(A.noise_band(500, 4000, seed=4), ANGS[1])], 2.0),
             ([(A.voice(seed=5), ANGS[2])], 0.5)]
    # then two quiet blocks, which must not displace PEAK, and a ~3 kHz square wave on every
    # mic: one block at 60% (PDM density 80/20 %: mean power between 2^28 and 2^29), then one
    # at full scale, the loudest a block gets (mean power above 2^29 on the line array)
    scene.append(([(A.noise_band(500, 4000, seed=6), ANGS[0])], 0.1))
    i = np.arange(seg)
    hi = i // 512 % 2 == 1
    part = np.where(hi, i % 5 != 0, i % 5 == 0)
    sq = np.where(i < seg // 2, part, hi)
    square = sq[:, None].repeat(M.NMIC, 1).astype(np.uint8)
    return np.vstack([A.scene(src, n=seg, seed=20 + i, scale=0.3 * amp)
                      for i, (src, amp) in enumerate(scene)]
                     + [square, A.scene([(A.tone(1000), 0)], n=FPB * 300)])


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
        elif not moved:
            c.hit('snd:peak_kept')                 # a quieter block: PEAK keeps the old one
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
    # the angles themselves, and the full-scale block at the end
    angs = [M.beam_angles()[d] for d in ref['doa']]
    assert (angs[1], angs[3], angs[5]) == ANGS, angs
    # (the line only: the same signal on every mic is a sound from overhead to the ring, which
    # no azimuth beam lines up with; there the square blocks stay near 2^26)
    if not RING:
        assert max(ref['doa_pow']) >= 1 << 29, max(ref['doa_pow'])
    assert c.bins['snd:peak_kept'] >= 1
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
    await bus.write(TGT, 1001)                   # an odd width: the jump lands on it exactly
    for _ in range(2):
        w, _ = await pulse(dut)
    assert w == 1001 * US and (await bus.read(CUR)) & 0xFFF == 1001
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


async def stp_wait(bus, limit_ms=200):
    """Poll STP_STAT every 100 us until it stops moving and isn't homing; returns STAT."""
    for _ in range(limit_ms * 10):
        st = await bus.read(S_STAT)
        if not st & 3:
            return st
        await Timer(100, units='us')
    raise AssertionError('stepper still moving')


@cocotb.test()
async def test_stepper(dut):
    c = cov()
    bus = await reset(dut)
    # the stepper's clock here is 10 MHz by its parameter, but runs at 100: its times are
    # 10x shorter than they say. 5000 "steps/s" with 200 more per "ms": 1200 steps ~ 27 ms
    await bus.write(S_VMAX, 5000)
    await bus.write(S_ACC, 200)
    # off: a target does nothing, EN high
    await bus.write(S_TGT, 300)
    await Timer(2, units='ms')
    assert await bus.read(S_POS) == 0 and int(dut.shaft.value) == 0
    assert int(dut.stp_en_n.value) == 1
    # on: EN low, it moves; DOA flags the blocks it was heard in
    await bus.write(S_CTRL, 0x9)
    assert int(dut.stp_en_n.value) == 0
    await bus.write(S_TGT, 1200)        # ~27 ms of motion: several 5 ms blocks
    await Timer(500, units='us')
    st = await bus.read(S_STAT)
    assert st & 1, f'not moving: {st:#x}'
    n, _, _ = await wait_block(dut, bus, (await bus.read(DOA)) >> 8 & 0xFF)
    n, _, moved = await wait_block(dut, bus, n)
    assert moved, 'a block during the move not flagged'
    assert await bus.read(S_VEL) > 0
    c.hit('snd:stp:moved_block')
    await stp_wait(bus)
    assert await bus.read(S_POS) == 1200 and int(dut.shaft.value) == 1200
    assert await bus.read(S_VEL) == 0
    n = (await bus.read(DOA)) >> 8 & 0xFF          # the block in progress may have heard it
    n, _, _ = await wait_block(dut, bus, n)
    n, _, moved = await wait_block(dut, bus, n)
    assert not moved, 'block flagged after the motor stopped'
    c.hit('snd:stp:move')
    # limits: a target past S_HI stops at S_HI
    await bus.write(S_HI, 1500)
    await bus.write(S_TGT, 99999)
    await stp_wait(bus)
    assert await bus.read(S_POS) == 1500
    c.hit('snd:stp:limit')
    # homing down onto the switch at shaft 700 (+-3): POS = 0 there
    await bus.write(S_TGT, 0)
    dut.home_at.value = 700
    dut.home_w.value = 3
    await bus.write(S_VHOME, 20000)
    await bus.write(S_CTRL, 0x9 | 0x2)        # home, towards -
    st = await stp_wait(bus)
    assert st & 0x1C == 0x14, f'STAT {st:#x}'  # homed, at the switch, not failed
    assert int(dut.shaft.value) == 703 and await bus.read(S_POS) == 0
    c.hit('snd:stp:home_down')
    # leave it and come back up: towards +, the switch's other edge
    await bus.write(S_TGT, -100)
    await stp_wait(bus)
    assert not (await bus.read(S_STAT)) & 0x10
    await bus.write(S_TGT, 0)                   # where to stay once found (as the firmware does)
    await bus.write(S_CTRL, 0x9 | 0x2 | 0x4)
    st = await stp_wait(bus)
    assert st & 0x1C == 0x14 and int(dut.shaft.value) == 697, (hex(st), int(dut.shaft.value))
    c.hit('snd:stp:home_up')
    # the polarity bit: an active-high switch reads "home" only with STP_CTRL[3] = 0
    dut.home_low.value = 0
    await Timer(1, units='us')
    assert not (await bus.read(S_STAT)) & 0x10
    await bus.write(S_CTRL, 0x1)
    await Timer(1, units='us')                  # through the synchroniser
    assert (await bus.read(S_STAT)) & 0x10
    c.hit('snd:stp:polarity')
    # no switch: gives up after S_HMAX steps
    dut.home_at.value = 1 << 30
    await bus.write(S_HMAX, 250)
    sh = int(dut.shaft.value)
    await bus.write(S_CTRL, 0x1 | 0x2)
    st = await stp_wait(bus)
    # failed; pos kept counting, so it drove back to tgt 0 where it started (the step count
    # itself is checked in test_stepper.py)
    assert st & 0x1C == 0x08 and int(dut.shaft.value) == sh, (hex(st), sh, int(dut.shaft.value))
    assert await bus.read(S_POS) == 0
    c.hit('snd:stp:home_fail')
    # set POS (whole word, stopped); then a move is relative to it
    await bus.write(S_TGT, await bus.read(S_POS))
    await bus.write(S_POS, 5000, sel=0x3)       # not a whole word: ignored
    assert await bus.read(S_POS) != 5000
    await bus.write(S_HI, 7200)
    await bus.write(S_POS, 5000)
    await bus.write(S_TGT, 5000)
    assert await bus.read(S_POS) == 5000
    sh = int(dut.shaft.value)
    await bus.write(S_TGT, 5100)
    await stp_wait(bus)
    assert int(dut.shaft.value) == sh + 100
    c.hit('snd:stp:set_pos')
    # POS and TGT take any 32-bit value: with the limits wide open, set both to bit patterns
    # (no motion: the target is where it is). The driver is off meanwhile: with it on, a
    # speed update landing between the TGT and the POS write would start a crawl, and POS
    # can't be set while moving.
    await bus.write(S_LO, 1 << 31)
    await bus.write(S_HI, (1 << 31) - 1)
    await bus.write(S_CTRL, 0)
    sh = int(dut.shaft.value)
    for v in (0xAAAAAAAA, 0x55555555, 0x7FFFFFFF, 0x80000000, 0):
        await bus.write(S_TGT, v)
        await bus.write(S_POS, v)
        assert await bus.read(S_POS) == v and await bus.read(S_TGT) == v
        assert not await bus.read(S_STAT) & 1 and int(dut.shaft.value) == sh
    await bus.write(S_CTRL, 0x1)                # on again (polarity 0, as above; no homing)
    # a fast move: VMAX all ones is clamped to the pulse timing's limit (250k steps/s at this
    # 10 MHz timebase), ACC all ones gets there in a few updates; VEL reads the speed
    await bus.write(S_VMAX, 0xFFFFF)
    await bus.write(S_ACC, 0xFFFF)
    await bus.write(S_TGT, 8000)
    vmax_seen = 0
    for _ in range(400):
        vmax_seen = max(vmax_seen, await bus.read(S_VEL))
        if not await bus.read(S_STAT) & 1:
            break
        await Timer(10, units='us')
    assert vmax_seen == 250_000, vmax_seen
    assert await bus.read(S_POS) == 8000 and int(dut.shaft.value) == sh + 8000
    c.hit('snd:stp:fast')
    await bus.write(S_VMAX, 9600)
    await bus.write(S_ACC, 48)
    # off: EN high again
    await bus.write(S_CTRL, 0)
    assert int(dut.stp_en_n.value) == 1
    # the braking test's products must hold the largest distance (2^32 - 1 steps) at the
    # largest ACC: with EN off nothing moves, but the speed update still evaluates them
    await bus.write(S_ACC, 0xFFFF)
    for p, t in ((0x80000000, 0x7FFFFFFF), (0x7FFFFFFF, 0x80000000), (0, 0x55555555),
                 (0, 0xAAAAAAAA), (0, 0x0F0F0F0F), (0, 0x33333333), (0, 0)):
        await bus.write(S_POS, p)
        await bus.write(S_TGT, t)
        await Timer(300, units='us')
        assert await bus.read(S_POS) == p and await bus.read(S_VEL) == 0
        assert int(dut.shaft.value) == sh + 8000
    await bus.write(S_ACC, 48)
    c.save()


if __name__ == '__main__':
    # dv/Makefile: python3 tests/test_snd_track.py [--ring] --pdm build/snd/pdm.hex
    out = sys.argv[sys.argv.index('--pdm') + 1]
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w') as f:
        f.write('\n'.join('%02x' % v for v in packed(direction_scene())) + '\n')

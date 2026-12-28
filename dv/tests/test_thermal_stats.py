"""rtl/thermal_stats.sv on its own, against sar/lepton.py's tile_stats.

The sar_io test drives thermal_stats through lepton_vospi, which hands over one pixel every
16 SPI clocks, so a pixel's tile, value and the segment events stay still for many clocks.
That hides any misalignment inside thermal_stats' own pixel stage (an address or a segment
event a clock early or late gives the same table). Here the pixels come on every clock, the
last pixel shares its clock with seg_end, the next segment starts as soon as the commit is
done, and gaps are random, so every input has to stay with its own pixel through the stage.

Gap from one seg_end to the next seg_start: 14 clocks here, the fewest that leave the commit
whole (the same before and after the pixel stage), so a seg_start that skipped the stage,
clearing the accumulators a clock early, fails. A seg_end that skipped it would pass: the
last pixel always lands in accumulator 15, the one the commit copies last.

  make -C dv thermal_stats
"""
import os
import random
import sys

import cocotb
import numpy as np
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'sar'))
import lepton as L  # noqa: E402

BAND_LO, BAND_HI, FIRE = L.c_to_tl(30.0), L.c_to_tl(36.0), L.c_to_tl(120.0)
COMMIT = 14              # seg_end to the next seg_start: the shortest gap that leaves the commit whole


def idle(dut):
    dut.px_valid.value = 0
    dut.seg_start.value = 0
    dut.seg_abort.value = 0
    dut.seg_end.value = 0


async def tick(dut):
    await RisingEdge(dut.clk)
    await Timer(1, 'ns')
    idle(dut)


async def segment(dut, frame, seg, num, rng, gaps, abort=False):
    """Stream one segment (rows 30*(seg-1)..+29) and end it with seg_num num."""
    dut.seg_start.value = 1
    await tick(dut)
    rows = frame[30 * (seg - 1):30 * seg]
    n = rows.size
    for i, (r, x) in enumerate(np.ndindex(rows.shape)):
        if gaps and rng.random() < 0.2:
            await ClockCycles(dut.clk, rng.randint(1, 3))
            await Timer(1, 'ns')
        dut.px_valid.value = 1
        dut.px_row.value = r
        dut.px_x.value = x
        dut.px_val.value = int(rows[r, x])
        last = i == n - 1
        if last and abort:
            dut.seg_abort.value = 1
        elif last:
            dut.seg_end.value = 1
            dut.seg_num.value = num
        await tick(dut)
    await ClockCycles(dut.clk, COMMIT + 1)
    await Timer(1, 'ns')


async def read_table(dut):
    words = []
    for i in range(128):
        dut.rd_idx.value = i
        await RisingEdge(dut.clk)
        await Timer(1, 'ns')
        words.append(int(dut.rd_dat.value))
    return words


def scene(rng, seed):
    r = np.random.default_rng(seed)
    f = L.scene(r, people=[(r.integers(0, 160), r.integers(0, 120), 6) for _ in range(4)],
                fires=[(r.integers(0, 160), r.integers(0, 120), 4)])
    # edges: band limits and the fire threshold exactly, hot pixels on tile corners,
    # equal maxima (the first one scanning rows wins)
    for y, x in [(0, 0), (14, 19), (15, 20), (29, 159), (119, 159), (60, 0), (74, 139)]:
        f[y, x] = rng.choice([BAND_LO, BAND_HI, FIRE, FIRE - 1, BAND_LO - 1, BAND_HI + 1, 65535])
    f[45, 40] = f[45, 41] = 65000
    return f


@cocotb.test()
async def test_back_to_back(dut):
    rng = random.Random(int(os.environ.get('SEED') or 1))
    cocotb.start_soon(Clock(dut.clk, 10, 'ns').start())
    idle(dut)
    dut.rd_idx.value = 0
    dut.band_lo.value = BAND_LO
    dut.band_hi.value = BAND_HI
    dut.fire_thr.value = FIRE
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await Timer(1, 'ns')

    for k, gaps in enumerate([False, True, False]):
        f = scene(rng, 100 + k)
        junk = scene(rng, 200 + k)
        seq0 = int(dut.frame_seq.value)
        bad0 = int(dut.bad_segs.value)
        # an aborted copy and a repeat (segment 0) of junk first: neither may touch the table
        await segment(dut, junk, 1, 1, rng, gaps, abort=True)
        await segment(dut, junk, 2, 0, rng, gaps)
        for s in range(1, 5):
            await segment(dut, f, s, s, rng, gaps)
        for _ in range(4):                     # the frame is published a few clocks later
            if int(dut.frame_seq.value) != seq0:
                break
            await ClockCycles(dut.clk, 1)
            await Timer(1, 'ns')
        assert int(dut.frame_seq.value) == (seq0 + 1) & 0xFFFF
        assert int(dut.seg_mask.value) == 0xF
        assert int(dut.bad_segs.value) == bad0 + 2
        tab = await read_table(dut)
        want = L.tile_stats(f, BAND_LO, BAND_HI, FIRE)
        bad = [i for i in range(128) if tab[i] != want[i]]
        assert not bad, f'frame {k} (gaps {gaps}): word {bad[0]}: {tab[bad[0]]:#x} want {want[bad[0]]:#x}'

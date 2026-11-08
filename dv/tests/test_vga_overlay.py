"""vga_overlay: whole frames, clock by clock, against a Python model of the picture.

  test_frame          a random frame RAM image, 4x scaled, every pixel and both syncs exact
  test_rects          random rectangles: borders, fills, overlaps (0 on top), edges of the screen,
                      empty ones (x1 < x0), disabled ones
  test_commit         rectangle writes don't show until COMMIT, then all at once at the blank
  test_modes          VIDEO_ON off (black, syncs running), FRAME_ON off (BG), the colour bars
  test_steal          the frame RAM's writers taking most cycles: still exact; taking all of them:
                      UNDERRUN, and its clear
  test_regs           every register both ways, byte lanes, STATUS fields

The toplevel is dv/tb/vga_overlay_tb.sv, which loads the frame RAM from a file and dumps whole
frames to one, so a frame costs two awaits.
"""
import os
import random

import numpy as np
import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, Edge

from common import seed
from fcov import cov

H_TOT, V_TOT = 800, 525
BUILD = os.path.abspath(os.environ.get('VGA_DIR', 'build/vga'))
FRAME_HEX = os.path.join(BUILD, 'frame.hex')
DUMP_HEX = os.path.join(BUILD, 'dump.hex')
NR = 8


# ---- model ----------------------------------------------------------------------------------
def render(frame, ctrl, bg, rects):
    """frame: 57600 bytes, planar R G B of 160x120. rects: [(pos, cfg)] * 8.
    Returns [525][800] of {vs, hs, r, g, b} as the testbench dumps it."""
    f = np.frombuffer(bytes(frame), dtype=np.uint8).reshape(3, 120, 160) >> 3
    hc = np.arange(H_TOT)[None, :].repeat(V_TOT, 0)
    vc = np.arange(V_TOT)[:, None].repeat(H_TOT, 1)
    vis = (hc < 640) & (vc < 480)
    fx, fy = np.minimum(hc // 4, 159), np.minimum(vc // 4, 119)
    frame_px = (f[0][fy, fx].astype(np.int32) << 8) | (f[1][fy, fx] << 4) | f[2][fy, fx]
    bars = np.array([0xFFF, 0xFF0, 0x0FF, 0x0F0, 0xF0F, 0xF00, 0x00F, 0x000])
    bar_px = bars[np.minimum(hc // 80, 7)]
    if ctrl & 4:
        px = bar_px
    elif ctrl & 2:
        px = frame_px
    else:
        px = np.full_like(hc, bg & 0xFFF)
    px = px.copy()
    for pos, cfg in reversed(rects):
        if not cfg >> 16 & 1:
            continue
        X0, Y0 = (pos & 0xFF) * 4, (pos >> 8 & 0xFF) * 4
        X1, Y1 = (pos >> 16 & 0xFF) * 4 + 3, (pos >> 24 & 0xFF) * 4 + 3
        inside = (hc >= X0) & (hc <= X1) & (vc >= Y0) & (vc <= Y1)
        edge = (hc <= X0 + 1) | (hc + 1 >= X1) | (vc <= Y0 + 1) | (vc + 1 >= Y1)
        m = inside & (edge | bool(cfg >> 17 & 1))
        px[m] = cfg & 0xFFF
    rgb = np.where(vis & bool(ctrl & 1), px, 0)
    hs = ~((hc >= 656) & (hc < 752)) & 1
    vs = ~((vc >= 490) & (vc < 492)) & 1
    return (vs << 13) | (hs << 12) | rgb


# ---- bus and testbench ------------------------------------------------------------------------
async def xfer(dut, adr, we=0, data=0, sel=0xF):
    dut.adr.value = adr
    dut.we.value = we
    dut.dat_w.value = data & 0xFFFFFFFF
    dut.sel.value = sel
    dut.stb.value = 1
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.stb.value = 0
    assert dut.ack.value == 1
    v = dut.dat_r.value.integer
    dut.adr.value = random.randrange(1 << 32)
    return v


async def rd(dut, a):
    return await xfer(dut, a)


async def wr(dut, a, v, sel=0xF):
    await xfer(dut, a, 1, v, sel)


async def setup(dut):
    os.makedirs(BUILD, exist_ok=True)
    dut.rst_n.value = 0
    dut.stb.value = 0
    dut.we.value = 0
    # mem_load and dump_go are toggles that outlive a test: left as they are
    dut.steal.value = 0
    for _ in range(4):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await FallingEdge(dut.clk)


async def load(dut, frame):
    with open(FRAME_HEX, 'w') as fh:
        b = bytes(frame)
        for i in range(0, len(b), 4):
            fh.write(f'{int.from_bytes(b[i:i + 4], "little"):08x}\n')
    dut.mem_load.value = 1 - dut.mem_load.value.integer
    for _ in range(4):
        await RisingEdge(dut.clk)


async def dump(dut):
    dut.dump_go.value = 1 - dut.dump_go.value.integer
    await Edge(dut.dump_done)
    await FallingEdge(dut.clk)
    with open(DUMP_HEX) as fh:
        v = np.array([int(x, 16) for x in fh.read().split()], dtype=np.int64)
    assert len(v) == H_TOT * V_TOT
    return v.reshape(V_TOT, H_TOT)


async def commit(dut):
    await wr(dut, 0x08, 1)
    st = await rd(dut, 0x04)
    assert st & 1, 'COMMIT_PENDING not set'
    while (await rd(dut, 0x04)) & 1:
        for _ in range(500):
            await RisingEdge(dut.clk)


def compare(got, want, what):
    bad = np.argwhere(got != want)
    if len(bad):
        y, x = bad[0]
        raise AssertionError(f'{what}: {len(bad)} pixel clocks differ, first at line {y} clock {x}: '
                             f'got {got[y, x]:04x} want {want[y, x]:04x}')


def rand_frame(rng):
    return bytes(rng.randrange(128) for _ in range(57600))


async def set_rects(dut, rects):
    for i, (pos, cfg) in enumerate(rects):
        await wr(dut, 0x40 + 8 * i, pos)
        await wr(dut, 0x44 + 8 * i, cfg)


def rect(x0, y0, x1, y1, col, en=1, fill=0):
    return (x0 | y0 << 8 | x1 << 16 | y1 << 24, col | en << 16 | fill << 17)


OFF = [(0, 0)] * NR


# ---- tests ------------------------------------------------------------------------------------
@cocotb.test()
async def test_frame(dut):
    rng = seed()
    await setup(dut)
    fr = rand_frame(rng)
    await load(dut, fr)
    await wr(dut, 0x00, 3)
    got = await dump(dut)
    compare(got, render(fr, 3, 0, OFF), 'frame')
    assert (await rd(dut, 0x04)) & 4 == 0, 'UNDERRUN'
    cov().hit('vga:frame')
    cov().hit('vga:timing')
    # a second frame from a different image: the line buffers hold nothing stale
    fr2 = rand_frame(rng)
    await load(dut, fr2)
    await dump(dut)                          # the frame the load landed in is mixed
    compare(await dump(dut), render(fr2, 3, 0, OFF), 'second image')
    cov().hit('vga:frame_change')
    cov().save()


@cocotb.test()
async def test_rects(dut):
    rng = seed()
    await setup(dut)
    fr = rand_frame(rng)
    await load(dut, fr)
    await wr(dut, 0x00, 3)
    fixed = [
        rect(0, 0, 159, 119, 0xF00),              # the whole screen's edge
        rect(10, 10, 10, 10, 0x0F0),              # one frame pixel: 4x4, all border
        rect(50, 40, 49, 60, 0x00F),              # x1 < x0: nothing
        rect(20, 30, 60, 29, 0xFF0),              # y1 < y0: nothing
        rect(30, 30, 80, 70, 0x0FF, fill=1),      # filled, under the next ones
        rect(40, 40, 120, 100, 0xF0F),            # overlaps 4, which is drawn over it (lower index on top)
        rect(158, 118, 255, 255, 0xFFF),          # off the right/bottom: clipped
        rect(5, 100, 140, 101, 0x123, en=0),      # disabled
    ]
    await set_rects(dut, fixed)
    await commit(dut)
    compare(await dump(dut), render(fr, 3, 0, fixed), 'fixed rects')
    for b in ('border', 'single_pixel', 'empty_x', 'empty_y', 'fill', 'overlap', 'clipped', 'disabled',
              'full_screen'):
        cov().hit(f'vga:rect:{b}')
    for i in range(NR):
        cov().hit(f'vga:rect{i}:drawn')
    for _ in range(int(os.environ.get('N_ITEMS') or 3)):
        rs = []
        for _ in range(NR):
            x0, y0 = rng.randrange(170), rng.randrange(130)
            rs.append(rect(x0, y0, min(255, x0 + rng.randrange(-5, 80)) & 0xFF,
                           min(255, y0 + rng.randrange(-5, 60)) & 0xFF,
                           rng.randrange(4096), en=int(rng.random() < 0.85),
                           fill=int(rng.random() < 0.25)))
        await set_rects(dut, rs)
        await commit(dut)
        compare(await dump(dut), render(fr, 3, 0, rs), 'random rects')
    cov().hit('vga:rect:random')
    cov().save()


@cocotb.test()
async def test_commit(dut):
    rng = seed()
    await setup(dut)
    fr = rand_frame(rng)
    await load(dut, fr)
    await wr(dut, 0x00, 3)
    a = [rect(10, 10, 50, 50, 0xF00)] + OFF[1:]
    b = [rect(60, 20, 100, 90, 0x0F0, fill=1)] + OFF[1:]
    await set_rects(dut, a)
    compare(await dump(dut), render(fr, 3, 0, OFF), 'before any commit')
    cov().hit('vga:commit:not_shown_before')
    await commit(dut)
    compare(await dump(dut), render(fr, 3, 0, a), 'commit a')
    await set_rects(dut, b)                     # shadow changes; the drawn set doesn't
    compare(await dump(dut), render(fr, 3, 0, a), 'b written, not committed')
    assert (await rd(dut, 0x40)) == b[0][0], 'shadow reads back'
    await commit(dut)
    compare(await dump(dut), render(fr, 3, 0, b), 'commit b')
    cov().hit('vga:commit:applied')
    # two COMMITs before a blank are one
    await wr(dut, 0x08, 1)
    await wr(dut, 0x08, 0)
    assert (await rd(dut, 0x04)) & 1
    while (await rd(dut, 0x04)) & 1:
        for _ in range(500):
            await RisingEdge(dut.clk)
    cov().hit('vga:commit:double')
    cov().save()


@cocotb.test()
async def test_modes(dut):
    rng = seed()
    await setup(dut)
    fr = rand_frame(rng)
    await load(dut, fr)
    rs = [rect(20, 20, 100, 80, 0xF00)] + OFF[1:]
    await set_rects(dut, rs)
    await commit(dut)
    await wr(dut, 0x0C, 0x5A3)
    for ctrl, name in ((0, 'off'), (1, 'bg'), (5, 'bars'), (7, 'bars_over_frame'), (2, 'frame_no_video'),
                       (3, 'frame')):
        await wr(dut, 0x00, ctrl)
        await dump(dut)                          # the frame the write landed in is mixed
        compare(await dump(dut), render(fr, ctrl, 0x5A3, rs), f'ctrl {ctrl}')
        cov().hit(f'vga:mode:{name}')
    cov().save()


@cocotb.test()
async def test_steal(dut):
    rng = seed()
    await setup(dut)
    fr = rand_frame(rng)
    await load(dut, fr)
    await wr(dut, 0x00, 3)
    dut.steal.value = 230                        # writers take 90% of the cycles
    await dump(dut)
    compare(await dump(dut), render(fr, 3, 0, OFF), 'steal 230')
    assert (await rd(dut, 0x04)) & 4 == 0, 'UNDERRUN at 90% stolen'
    cov().hit('vga:fetch:stolen')
    dut.steal.value = 255                        # one cycle in 256: a row can't be fetched in time
    await dump(dut)
    assert (await rd(dut, 0x04)) & 4, 'UNDERRUN not flagged'
    cov().hit('vga:underrun:set')
    dut.steal.value = 0
    await dump(dut)
    await wr(dut, 0x04, 4)
    assert (await rd(dut, 0x04)) & 4 == 0, 'UNDERRUN not cleared'
    compare(await dump(dut), render(fr, 3, 0, OFF), 'after underrun')
    assert (await rd(dut, 0x04)) & 4 == 0
    cov().hit('vga:underrun:clear')
    cov().save()


@cocotb.test()
async def test_regs(dut):
    rng = seed()
    await setup(dut)
    await wr(dut, 0x00, 0xFFFFFFFF)
    assert await rd(dut, 0x00) == 7
    await wr(dut, 0x00, 0x0, sel=0xE)            # lane 0 off: kept
    assert await rd(dut, 0x00) == 7
    await wr(dut, 0x0C, 0xFFFFFFFF)
    assert await rd(dut, 0x0C) == 0xFFF
    await wr(dut, 0x0C, 0, sel=0x1)
    assert await rd(dut, 0x0C) == 0xF00
    await wr(dut, 0x0C, 0, sel=0x2)
    assert await rd(dut, 0x0C) == 0
    cov().hit('vga:reg:lanes')
    for i in range(NR):
        p, c = rng.randrange(1 << 32), rng.randrange(1 << 32)
        await wr(dut, 0x40 + 8 * i, p)
        await wr(dut, 0x44 + 8 * i, c)
        assert await rd(dut, 0x40 + 8 * i) == p
        assert await rd(dut, 0x44 + 8 * i) == c & 0x30FFF
        await wr(dut, 0x40 + 8 * i, 0, sel=0x5)
        assert await rd(dut, 0x40 + 8 * i) == p & 0xFF00FF00
        await wr(dut, 0x44 + 8 * i, 0xFFFFFFFF, sel=0x4)
        assert await rd(dut, 0x44 + 8 * i) == (c & 0xFFF) | 0x30000
    # every bit of every rectangle both ways, through COMMIT into the set being drawn
    for v in (0xFFFFFFFF, 0, 0xFFFFFFFF, 0):
        for i in range(NR):
            await wr(dut, 0x40 + 8 * i, v)
            await wr(dut, 0x44 + 8 * i, v)
        await commit(dut)
        for i in range(NR):
            assert await rd(dut, 0x40 + 8 * i) == v
            assert await rd(dut, 0x44 + 8 * i) == v & 0x30FFF
    await wr(dut, 0x44, 0xFFFFFFFF, sel=0x3)     # lane 2 off: ENABLE / FILL kept
    assert await rd(dut, 0x44) == 0xFFF
    await wr(dut, 0x04, 0)                       # STATUS without bit 2: UNDERRUN not touched
    cov().hit('vga:reg:rects')
    for a in (0x10, 0x20, 0x3C):
        assert await rd(dut, a) == 0
    await wr(dut, 0x10, 0xFFFFFFFF)              # holes: dropped
    cov().hit('vga:reg:hole')
    st = await rd(dut, 0x04)
    f0 = st >> 16
    seen = set()
    for _ in range(200):                         # vblank is 45 of 525 lines; 20 ms in all
        seen.add((await rd(dut, 0x04)) >> 1 & 1)
        for _ in range(10000):
            await RisingEdge(dut.clk)
    assert seen == {0, 1}
    f1 = (await rd(dut, 0x04)) >> 16
    assert f1 > f0, 'frame counter'
    cov().hit('vga:reg:status')
    cov().save()

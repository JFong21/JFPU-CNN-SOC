"""cam_dvp against a DVP sensor model: RGB565 frames in, the detector's frame RAM bytes out.

  test_qqvga          160x120 RGB565, every byte of the three planes exact, FRAME_READY once
                      per frame, SIZE reads the sensor's frame
  test_qvga_decim     320x240 with DECIM: every other pixel of every other line
  test_swap           SWAP: low byte first
  test_arm            single shot: one frame captured, the sensor's next one isn't
  test_short          too few lines or too short lines: SHORT counts it, no FRAME_READY
  test_oversize       a bigger frame than 160x120 is cropped, and still completes
  test_pclk_rates     PCLK from 12.5 MHz down, at phases unrelated to vclk
  test_fast           PCLK too fast to sample (edges under 3 vclk apart): FAST, and its clear
  test_start_mid_frame RUN turned on in the middle of a frame waits for the next VSYNC
  test_huge_frame     2100-byte lines, 1030 lines: the counters stop at their maximum, and the
                      160x120 corner still lands
  test_short_count    65,600 tiny frames: SHORT counts every one and stops at 0xFFFF
  test_regs           CTRL, the pins it drives, XCLK, SCCB with the pull-up, holes

The toplevel is dv/tb/cam_dvp_tb.sv: a sensor on its own PCLK and a frame RAM model with file
load / dump, so a frame costs a few awaits.
"""
import os
import random

import numpy as np
import cocotb
import cocotb.utils
from cocotb.triggers import RisingEdge, FallingEdge, Edge, Timer, First

from common import seed
from fcov import cov

BUILD = os.path.abspath(os.environ.get('CAM_DIR', 'build/cam'))
IMAGE_HEX = os.path.join(BUILD, 'image.hex')
MEM_HEX = os.path.join(BUILD, 'mem.hex')
W, H = 160, 120
CTRL, ARM, STATUS, SIZE, SCCB, SHORT = 0x00, 0x04, 0x08, 0x0C, 0x10, 0x14
RUN, OWN, DECIM, SWAP, XCLK_ON, RESET_N, PWDN = 1, 2, 4, 8, 16, 0x100, 0x200


# ---- model ------------------------------------------------------------------------------------
def rgb565_image(rng, w, h):
    return np.array([[rng.randrange(1 << 16) for _ in range(w)] for _ in range(h)], dtype=np.int64)


def sensor_bytes(img, swap=False):
    hi, lo = (img >> 8) & 0xFF, img & 0xFF
    pair = np.stack([lo, hi] if swap else [hi, lo], axis=-1)
    return pair.reshape(img.shape[0], -1).astype(np.uint8)        # [lines][2 * w]


def expected(img, decim, before=None):
    """the frame RAM after a capture: 57600 bytes. before: what it held (cropped areas keep it)"""
    out = np.frombuffer(bytes(before) if before is not None else b'\xa5' * 57600,
                        dtype=np.uint8).copy().reshape(3, H, W)
    src = img[::2, ::2] if decim else img
    src = src[:H, :W]
    h, w = src.shape
    r5, g6, b5 = src >> 11 & 31, src >> 5 & 63, src & 31
    out[0, :h, :w] = (r5 << 2) | (r5 >> 3)
    out[1, :h, :w] = (g6 << 1) | (g6 >> 5)
    out[2, :h, :w] = (b5 << 2) | (b5 >> 3)
    return out.reshape(-1)


# ---- bus and testbench ---------------------------------------------------------------------------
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
    dut.adr.value = _junk.randrange(1 << 32)   # don't-care between transfers
    dut.dat_w.value = _junk.randrange(1 << 32)
    return v


_junk = random.Random(7)


async def rd(dut, a):
    return await xfer(dut, a)


async def wr(dut, a, v, sel=0xF):
    await xfer(dut, a, 1, v, sel)


async def setup(dut, half_ps=40000):
    os.makedirs(BUILD, exist_ok=True)
    dut.rst_n.value = 0
    dut.stb.value = 0
    dut.we.value = 0
    dut.sen_on.value = 0
    dut.sen_half_ps.value = half_ps
    dut.siod_pull.value = 1
    sensor_size(dut, 2 * W, H)
    for _ in range(4):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await FallingEdge(dut.clk)
    await clear(dut)


def sensor_size(dut, bpl, lines, hgap=24, vs=3, vfp=4, vbp=3):
    dut.sen_bpl.value = bpl
    dut.sen_lines.value = lines
    dut.sen_hgap.value = hgap
    dut.sen_vs.value = vs
    dut.sen_vfp.value = vfp
    dut.sen_vbp.value = vbp


async def load(dut, b):
    b = bytes(b) + bytes(-len(b) % 4)
    with open(IMAGE_HEX, 'w') as fh:
        for i in range(0, len(b), 4):
            fh.write(f'{int.from_bytes(b[i:i + 4], "little"):08x}\n')
    dut.sen_load.value = 1 - dut.sen_load.value.integer
    for _ in range(3):
        await RisingEdge(dut.clk)


async def clear(dut):
    dut.mem_clear.value = 1 - dut.mem_clear.value.integer
    await Edge(dut.mem_done)
    await FallingEdge(dut.clk)


async def ram(dut):
    dut.mem_dump.value = 1 - dut.mem_dump.value.integer
    await Edge(dut.mem_done)
    await FallingEdge(dut.clk)
    with open(MEM_HEX) as fh:
        words = [int(x, 16) for x in fh.read().split() if not x.startswith('//')]
    return np.frombuffer(b''.join(w.to_bytes(4, 'little') for w in words), dtype=np.uint8)


async def wait_frame(dut, timeout_frames=4):
    """next FRAME_READY (frame_tgl) from the camera, or None after timeout_frames sensor frames"""
    t0, f0 = dut.frame_tgl.value.integer, dut.sen_frames.value.integer
    while dut.frame_tgl.value.integer == t0:
        await First(Edge(dut.frame_tgl), Edge(dut.sen_frames))
        if dut.frame_tgl.value.integer == t0 and dut.sen_frames.value.integer - f0 > timeout_frames:
            return None
    await FallingEdge(dut.clk)
    return dut.frame_id.value.integer


async def sensor_frames(dut, n):
    f0 = dut.sen_frames.value.integer
    while dut.sen_frames.value.integer - f0 < n:
        await Edge(dut.sen_frames)
    await FallingEdge(dut.clk)


def check(got, want, what):
    bad = np.flatnonzero(got != want)
    if len(bad):
        i = bad[0]
        raise AssertionError(f'{what}: {len(bad)} bytes differ, first at {i} (plane {i // 19200}, '
                             f'y {i % 19200 // 160}, x {i % 160}): got {got[i]:02x} want {want[i]:02x}')


async def capture_one(dut, rng, w, h, ctrl, swap=False):
    img = rgb565_image(rng, w, h)
    await load(dut, sensor_bytes(img, swap))
    sensor_size(dut, 2 * w, h)                 # a running sensor takes it at its next frame
    if dut.sen_on.value == 0:
        await Timer(1, units='us')
        await FallingEdge(dut.clk)
        dut.sen_on.value = 1
    await wr(dut, CTRL, ctrl)
    fid = await wait_frame(dut)
    assert fid is not None, 'no frame'
    return img, fid


# ---- tests ------------------------------------------------------------------------------------------
@cocotb.test()
async def test_qqvga(dut):
    rng = seed()
    await setup(dut)
    img, fid = await capture_one(dut, rng, W, H, RUN | OWN | XCLK_ON)
    assert dut.own.value == 1
    check(await ram(dut), expected(img, False), 'qqvga')
    assert fid == 1
    st = await rd(dut, STATUS)
    assert st >> 16 == 1
    # the next sensor frame lands too (RUN), with a new id
    img2 = rgb565_image(rng, W, H)
    await load(dut, sensor_bytes(img2))
    await wait_frame(dut)                      # the frame the load landed in may be mixed
    fid = await wait_frame(dut)
    check(await ram(dut), expected(img2, False), 'qqvga second image')
    sz = await rd(dut, SIZE)
    assert sz & 0xFFFF == 2 * W and sz >> 16 == H, f'SIZE {sz:#x}'
    assert await rd(dut, SHORT) == 0
    assert (await rd(dut, STATUS)) & 4 == 0
    cov().hit('cam:qqvga')
    cov().hit('cam:run:repeat')
    cov().hit('cam:reg:size')
    cov().save()


@cocotb.test()
async def test_qvga_decim(dut):
    rng = seed()
    await setup(dut)
    img, _ = await capture_one(dut, rng, 2 * W, 2 * H, RUN | OWN | DECIM)
    check(await ram(dut), expected(img, True), 'qvga decimated')
    sz = await rd(dut, SIZE)
    assert sz & 0xFFFF == 4 * W and sz >> 16 == 2 * H
    cov().hit('cam:qvga_decim')
    cov().save()


@cocotb.test()
async def test_swap(dut):
    rng = seed()
    await setup(dut)
    img, _ = await capture_one(dut, rng, W, H, RUN | SWAP, swap=True)
    check(await ram(dut), expected(img, False), 'swap')
    cov().hit('cam:swap')
    cov().save()


@cocotb.test()
async def test_arm(dut):
    rng = seed()
    await setup(dut)
    img = rgb565_image(rng, W, H)
    await load(dut, sensor_bytes(img))
    dut.sen_on.value = 1
    await sensor_frames(dut, 2)
    assert await wait_frame(dut, 2) is None, 'captured without RUN or ARM'
    await wr(dut, ARM, 0)
    assert (await rd(dut, STATUS)) & 2, 'ARMED'
    fid = await wait_frame(dut)
    assert fid == 1
    check(await ram(dut), expected(img, False), 'armed frame')
    assert (await rd(dut, STATUS)) & 3 == 0, 'still capturing or armed after the shot'
    img2 = rgb565_image(rng, W, H)
    await load(dut, sensor_bytes(img2))
    assert await wait_frame(dut, 3) is None, 'a second frame after one ARM'
    check(await ram(dut), expected(img, False), 'RAM kept after the shot')
    # ARM again: the new image
    await wr(dut, ARM, 0)
    assert await wait_frame(dut) == 2
    check(await ram(dut), expected(img2, False), 'second shot')
    # ARM with RUN on is harmless
    await wr(dut, CTRL, RUN)
    await wr(dut, ARM, 0)
    assert await wait_frame(dut) == 3
    await wait_frame(dut)
    cov().hit('cam:arm')
    cov().hit('cam:arm:with_run')
    cov().save()


@cocotb.test()
async def test_short(dut):
    rng = seed()
    await setup(dut)
    img = rgb565_image(rng, W, H)
    await load(dut, sensor_bytes(img))
    sensor_size(dut, 2 * W, H - 1)             # a line short
    await Timer(1, units='us')
    await FallingEdge(dut.clk)
    dut.sen_on.value = 1
    await wr(dut, CTRL, RUN)
    assert await wait_frame(dut, 3) is None
    n = await rd(dut, SHORT)
    assert n >= 2, f'SHORT {n}'
    cov().hit('cam:short:lines')
    sensor_size(dut, 2 * W - 2, H)             # every line a pixel short
    await sensor_frames(dut, 1)
    n0 = await rd(dut, SHORT)
    assert await wait_frame(dut, 2) is None
    assert await rd(dut, SHORT) > n0
    sz = await rd(dut, SIZE)
    assert sz & 0xFFFF == 2 * W - 2
    cov().hit('cam:short:bytes')
    sensor_size(dut, 2 * W, H)                 # back to the right size: captures again
    assert await wait_frame(dut) is not None
    cov().save()


@cocotb.test()
async def test_oversize(dut):
    rng = seed()
    await setup(dut)
    img, _ = await capture_one(dut, rng, 200, 150, RUN)
    check(await ram(dut), expected(img, False), 'cropped 200x150')
    cov().hit('cam:oversize')
    await wr(dut, CTRL, 0)
    await clear(dut)
    img, _ = await capture_one(dut, rng, 2 * W + 40, 2 * H + 20, RUN | DECIM)
    check(await ram(dut), expected(img, True), 'cropped decimated')
    cov().hit('cam:oversize_decim')
    cov().save()


@cocotb.test()
async def test_pclk_rates(dut):
    rng = seed()
    await setup(dut)
    for half_ps, name in ((40000, '12m5'), (41667, '12m'), (48611, 'odd'), (83333, '6m')):
        dut.sen_on.value = 0
        dut.sen_half_ps.value = half_ps
        await Timer(1, units='us')
        await clear(dut)
        img, _ = await capture_one(dut, rng, W, H, RUN)
        check(await ram(dut), expected(img, False), f'PCLK half period {half_ps} ps')
        assert (await rd(dut, STATUS)) & 4 == 0
        cov().hit(f'cam:pclk:{name}')
    cov().save()


@cocotb.test()
async def test_fast(dut):
    rng = seed()
    await setup(dut, half_ps=27000)             # 18.5 MHz: edges 2 to 3 vclk apart
    img = rgb565_image(rng, W, H)
    await load(dut, sensor_bytes(img))
    dut.sen_on.value = 1
    await wr(dut, CTRL, RUN)
    await sensor_frames(dut, 2)
    assert (await rd(dut, STATUS)) & 4, 'FAST not set'
    cov().hit('cam:fast:set')
    await wr(dut, CTRL, 0)
    dut.sen_on.value = 0
    dut.sen_half_ps.value = 40000               # PCLK runs on: slow it to a legal rate first
    await Timer(1, units='us')
    await FallingEdge(dut.clk)
    await wr(dut, STATUS, 4, sel=0xE)           # lane 0 off: no clear
    assert (await rd(dut, STATUS)) & 4
    await wr(dut, STATUS, 4)
    assert (await rd(dut, STATUS)) & 4 == 0
    cov().hit('cam:fast:clear')
    cov().save()


@cocotb.test()
async def test_start_mid_frame(dut):
    rng = seed()
    await setup(dut)
    img = rgb565_image(rng, W, H)
    await load(dut, sensor_bytes(img))
    dut.sen_on.value = 1
    await sensor_frames(dut, 1)
    for _ in range(20000):                      # into the active lines
        await RisingEdge(dut.clk)
    await wr(dut, CTRL, RUN)
    assert (await rd(dut, STATUS)) & 1 == 0, 'capturing mid-frame'
    assert await wait_frame(dut) == 1
    assert await rd(dut, SHORT) == 0
    check(await ram(dut), expected(img, False), 'started mid-frame')
    # RUN off mid-frame: the frame being captured still completes
    for _ in range(20000):
        await RisingEdge(dut.clk)
    assert (await rd(dut, STATUS)) & 1
    await wr(dut, CTRL, 0)
    fid = await wait_frame(dut)
    assert fid == 2, f'frame id {fid}'
    assert await wait_frame(dut, 2) is None
    cov().hit('cam:start_mid_frame')
    cov().hit('cam:stop_mid_frame')
    cov().save()


@cocotb.test()
async def test_regs(dut):
    await setup(dut)
    await wr(dut, CTRL, 0xFFFFFFFF)
    assert await rd(dut, CTRL) == 0x31F
    assert (dut.own.value, dut.cam_rst_n.value, dut.cam_pwdn.value) == (1, 1, 1)
    await wr(dut, CTRL, 0, sel=0x1)
    assert await rd(dut, CTRL) == 0x300
    await wr(dut, CTRL, 0, sel=0x2)
    assert await rd(dut, CTRL) == 0
    assert (dut.own.value, dut.cam_rst_n.value, dut.cam_pwdn.value) == (0, 0, 0)
    cov().hit('cam:reg:ctrl')
    # XCLK: off holds low, on is vclk / 2
    for _ in range(20):
        await RisingEdge(dut.clk)
        assert dut.xclk.value == 0
    await wr(dut, CTRL, XCLK_ON)
    await RisingEdge(dut.xclk)
    t0 = cocotb.utils.get_sim_time('ns')
    for _ in range(10):
        await RisingEdge(dut.xclk)
    assert cocotb.utils.get_sim_time('ns') - t0 == 400, 'XCLK is not 25 MHz'
    cov().hit('cam:xclk')
    # SCCB: SIOC follows, SIOD is open drain over the pull-up
    assert await rd(dut, SCCB) == 0b111
    for v in range(4):
        for pull in (0, 1):
            dut.siod_pull.value = pull
            await wr(dut, SCCB, v)
            await RisingEdge(dut.clk)
            await RisingEdge(dut.clk)
            r = await rd(dut, SCCB)
            assert dut.sioc.value == v & 1
            assert dut.siod_oe.value == (not v & 2)
            assert r == v | ((pull and v >> 1 & 1) << 2), f'SCCB {v} pull {pull}: {r:#x}'
    cov().hit('cam:reg:sccb')
    for a in (0x18, 0x1C):
        assert await rd(dut, a) == 0
    await wr(dut, 0x18, 0xFFFFFFFF)
    await wr(dut, SCCB, 0xFF, sel=0xE)          # lane 0 off: kept
    assert await rd(dut, SCCB) & 3 == 3
    cov().hit('cam:reg:hole')
    cov().save()


@cocotb.test()
async def test_huge_frame(dut):
    rng = seed()
    await setup(dut)
    img = rgb565_image(rng, 1050, 120)         # the first 120 lines carry the image
    b = sensor_bytes(img)
    await load(dut, b)
    sensor_size(dut, 2100, 1030, hgap=8, vs=1, vfp=1, vbp=1)
    await Timer(1, units='us')
    await FallingEdge(dut.clk)
    dut.sen_on.value = 1
    await wr(dut, CTRL, RUN)
    assert await wait_frame(dut, 3) is not None
    await wr(dut, CTRL, 0)
    # lines past 120 read sen_mem past the image: junk, but they are dropped anyway
    check(await ram(dut), expected(img, False), '160x120 corner of a huge frame')
    await sensor_frames(dut, 1)
    sz = await rd(dut, SIZE)
    assert sz & 0x7FF == 0x7FF and sz >> 16 == 0x3FF, f'SIZE {sz:#x}'
    cov().hit('cam:saturate:bytes')
    cov().hit('cam:saturate:lines')
    cov().save()


@cocotb.test()
async def test_short_count(dut):
    await setup(dut)
    sensor_size(dut, 2, 1, hgap=2, vs=1, vfp=0, vbp=0)    # 8 PCLKs a frame
    await Timer(1, units='us')
    await FallingEdge(dut.clk)
    dut.sen_on.value = 1
    await wr(dut, CTRL, RUN)
    await Timer(65600 * 640 + 20000, units='ns')
    await FallingEdge(dut.clk)
    assert await rd(dut, SHORT) == 0xFFFF
    assert (await rd(dut, STATUS)) >> 16 == 0
    cov().hit('cam:short:saturate')
    cov().save()


@cocotb.test()
async def test_arm_short(dut):
    """a single shot that lands on short frames keeps trying, takes the first whole one, then stops"""
    rng = seed()
    await setup(dut)
    img = rgb565_image(rng, W, H)
    await load(dut, sensor_bytes(img))
    sensor_size(dut, 2 * W, H - 1)             # a line short
    await Timer(1, units='us')
    await FallingEdge(dut.clk)
    dut.sen_on.value = 1
    await wr(dut, ARM, 0)
    assert await wait_frame(dut, 3) is None
    assert await rd(dut, SHORT) >= 2
    assert (await rd(dut, STATUS)) & 1, 'gave up after a short shot'
    cov().hit('cam:arm:short_retry')
    sensor_size(dut, 2 * W, H)                 # the sensor recovers
    assert await wait_frame(dut) == 1
    check(await ram(dut), expected(img, False), 'retried shot')
    assert (await rd(dut, STATUS)) & 3 == 0, 'still capturing after the whole frame'
    assert await wait_frame(dut, 3) is None, 'a second frame after one ARM'
    # RUN turned off during a short frame: no retry, it stops
    sensor_size(dut, 2 * W, H - 1)
    await wr(dut, CTRL, RUN)
    await sensor_frames(dut, 2)
    await wr(dut, CTRL, 0)
    await sensor_frames(dut, 2)
    assert (await rd(dut, STATUS)) & 1 == 0, 'RUN capture retried like a shot'
    cov().save()

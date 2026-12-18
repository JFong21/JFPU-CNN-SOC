"""video_sys: the camera, the VGA output and Ethernet video on one frame RAM, at the bus level.

  test_decode          the slot's sub-windows: video_eth below 0xE0000, VGA at 0xE0000, camera at
                       0xF0000 (aliased through each 64 KB), video_eth's own hole still reads 0
  test_camera_frame    the camera owns the frame RAM: its frame lands, FRAME_READY and FRAME_ID
                       come from it, the bus reads the right bytes, and the monitor shows them
  test_ownership       OWN off: Ethernet video completes frames and the camera's don't count;
                       OWN on: video packets neither write the RAM nor raise FRAME_READY, and
                       ARP still reaches the RX RAM
  test_display_while_writing   the VGA reads keep up while the camera (and then Ethernet) write
                       every cycle they can: no UNDERRUN, and the picture is the RAM's

The toplevel is dv/tb/video_sys_tb.sv. Helpers come from the three block tests.
"""
import os

import numpy as np
import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, Edge, Timer

from common import seed
from fcov import cov
from test_video_eth import setup as eth_setup, rd, wr, xfer, send, send_frame, video_packet, eth, \
    BASE, REGS, RXRAM, FRAME_BYTES
from test_cam_dvp import rgb565_image, sensor_bytes, expected, sensor_size, check, \
    RUN, OWN, DECIM, XCLK_ON
import test_cam_dvp as camt
import test_vga_overlay as vgat

VGA, CAM = 0x150E0000, 0x150F0000
BUILD = os.path.abspath(os.environ.get('VSYS_DIR', 'build/vsys'))
camt.IMAGE_HEX = os.path.join(BUILD, 'image.hex')
vgat.DUMP_HEX = os.path.join(BUILD, 'dump.hex')


async def setup(dut):
    os.makedirs(BUILD, exist_ok=True)
    dut.sen_on.value = 0
    dut.sen_half_ps.value = 40000
    dut.siod_pull.value = 1
    sensor_size(dut, 320, 120)
    await eth_setup(dut)


async def cam_frame(dut, t0, sen0, frames=4):
    """wait for the camera's frame toggle inside video_sys"""
    tg = dut.u_dut.u_cam.frame_tgl
    while tg.value.integer == t0:
        await Edge(dut.sen_frames)
        assert dut.sen_frames.value.integer - sen0 <= frames, 'no camera frame'
    await FallingEdge(dut.clk)


async def frame_ram(dut):
    out = bytearray()
    await xfer(dut, BASE)
    for i in range(0, FRAME_BYTES, 4):
        out += (await xfer(dut, BASE + i + 4 if i + 4 < FRAME_BYTES else BASE)).to_bytes(4, 'little')
    return np.frombuffer(bytes(out), dtype=np.uint8)


async def start_camera(dut, rng, ctrl):
    img = rgb565_image(rng, 160, 120)
    await camt.load(dut, sensor_bytes(img))
    await Timer(1, units='us')
    await FallingEdge(dut.clk)
    dut.sen_on.value = 1
    t0, s0 = dut.u_dut.u_cam.frame_tgl.value.integer, dut.sen_frames.value.integer
    await xfer(dut, CAM, 1, ctrl)
    return img, t0, s0


@cocotb.test()
async def test_decode(dut):
    await setup(dut)
    await xfer(dut, VGA + 0x0C, 1, 0xABC)
    await xfer(dut, CAM + 0x10, 1, 0x1)
    assert await xfer(dut, VGA + 0x0C) == 0xABC
    assert await xfer(dut, VGA + 0xF00C) == 0xABC, 'VGA aliased through its 64 KB'
    assert await xfer(dut, CAM + 0x10) & 3 == 1
    assert await xfer(dut, CAM + 0xFF10) & 3 == 1, 'camera aliased through its 64 KB'
    assert await xfer(dut, BASE + 0xDFFFC) == 0, 'video_eth hole'
    assert await xfer(dut, REGS) & 1 == 0
    for b in ('vga', 'cam', 'eth_hole', 'alias'):
        cov().hit(f'vsys:decode:{b}')
    cov().save()


@cocotb.test()
async def test_camera_frame(dut):
    rng = seed()
    await setup(dut)
    await xfer(dut, VGA, 1, 3)
    img, t0, s0 = await start_camera(dut, rng, RUN | OWN | XCLK_ON)
    await cam_frame(dut, t0, s0)
    await xfer(dut, CAM, 1, OWN)                   # stop, keep ownership: the RAM holds still
    st = await rd(dut, REGS)
    assert st & 1, 'FRAME_READY from the camera'
    assert await rd(dut, REGS + 4) == dut.u_dut.u_cam.frame_id.value.integer, 'FRAME_ID'
    want = expected(img, False, before=bytes(FRAME_BYTES))
    check(await frame_ram(dut), want, 'frame RAM over the bus')
    await wr(dut, REGS, 1)
    assert (await rd(dut, REGS)) & 1 == 0
    cov().hit('vsys:cam:frame_ready')
    got = await vgat.dump(dut)
    vgat.compare(got, vgat.render(want, 3, 0, vgat.OFF), 'camera frame on the monitor')
    assert (await xfer(dut, VGA + 4)) & 4 == 0, 'UNDERRUN'
    cov().hit('vsys:cam:on_screen')
    cov().save()


@cocotb.test()
async def test_ownership(dut):
    rng = seed()
    await setup(dut)
    px = bytes(rng.randrange(128) for _ in range(FRAME_BYTES))
    # OWN off: Ethernet frames count, the camera running RUN doesn't raise FRAME_READY
    await wr(dut, BASE, 0x5A5A5A5A)                # the RAM outlives a test: mark a word
    img, t0, s0 = await start_camera(dut, rng, RUN)
    await cam_frame(dut, t0, s0)
    assert (await rd(dut, REGS)) & 1 == 0, 'camera frame raised FRAME_READY without OWN'
    assert (await rd(dut, BASE)) == 0x5A5A5A5A, 'camera wrote the RAM without OWN'
    await send_frame(dut, 21, px)
    assert (await rd(dut, REGS)) & 1, 'Ethernet frame'
    assert await rd(dut, REGS + 4) == 21
    await wr(dut, REGS, 1)
    cov().hit('vsys:own:off')
    # OWN on: a video packet over the first bytes doesn't land, a whole frame doesn't complete
    await xfer(dut, CAM, 1, OWN)                   # camera stopped, but it owns the RAM
    while (await xfer(dut, CAM + 8)) & 1:          # the frame in flight still completes
        await Timer(10, units='us')
    await FallingEdge(dut.clk)
    await wr(dut, REGS, 1)
    await wr(dut, BASE, 0x5A5A5A5A)
    before = await frame_ram(dut)
    await send(dut, video_packet(22, 0, bytes(range(100))))
    assert (await rd(dut, BASE)) == 0x5A5A5A5A, 'video packet wrote an owned RAM'
    check(await frame_ram(dut), before, 'owned RAM after a video packet')   # anywhere, not just its bytes
    await send_frame(dut, 23, bytes(FRAME_BYTES))
    assert (await rd(dut, REGS)) & 1 == 0, 'Ethernet FRAME_READY while the camera owns the RAM'
    arp = eth(b'\xff' * 6, b'\x11\x22\x33\x44\x55\x66', b'\x08\x06', bytes(range(28)))
    await send(dut, arp)
    assert (await rd(dut, REGS)) & 2, 'ARP still arrives'
    await wr(dut, REGS, 2)
    cov().hit('vsys:own:on')
    # and the camera's frame does count
    t0, s0 = dut.u_dut.u_cam.frame_tgl.value.integer, dut.sen_frames.value.integer
    await xfer(dut, CAM, 1, RUN | OWN)
    await cam_frame(dut, t0, s0)
    assert (await rd(dut, REGS)) & 1
    cov().hit('vsys:own:cam_counts')
    cov().save()


@cocotb.test()
async def test_display_while_writing(dut):
    rng = seed()
    await setup(dut)
    await xfer(dut, VGA, 1, 3)
    # the camera at its fastest legal PCLK, rewriting the same image: the RAM's contents hold
    # still while it is written every frame, so a frame shown during the writes must be exact
    dut.sen_half_ps.value = 40000
    sensor_size(dut, 320, 120, hgap=4, vs=1, vfp=1, vbp=1)
    img, t0, s0 = await start_camera(dut, rng, RUN | OWN)
    await cam_frame(dut, t0, s0)
    want = expected(img, False, before=bytes(FRAME_BYTES))
    for _ in range(2):
        vgat.compare(await vgat.dump(dut), vgat.render(want, 3, 0, vgat.OFF), 'camera writing')
    assert (await xfer(dut, CAM + 8)) & 1, 'the camera was not writing during the dumps'
    assert (await xfer(dut, VGA + 4)) & 4 == 0, 'UNDERRUN with the camera writing'
    cov().hit('vsys:vga:cam_writing')
    await xfer(dut, CAM, 1, 0)
    while (await xfer(dut, CAM + 8)) & 1:
        await Timer(10, units='us')
    await FallingEdge(dut.clk)
    # Ethernet video: the same frame twice, the monitor read during the second
    px = bytes(rng.randrange(128) for _ in range(FRAME_BYTES))
    await send_frame(dut, 5, px)
    dut.dump_go.value = 1 - dut.dump_go.value.integer
    await RisingEdge(dut.active)                   # the dump has started: send inside it
    await FallingEdge(dut.clk)
    await send_frame(dut, 6, px)                   # ~5 ms of a 16.8 ms frame
    assert dut.active.value == 1
    await Edge(dut.dump_done)
    await FallingEdge(dut.clk)
    with open(vgat.DUMP_HEX) as fh:
        got = np.array([int(x, 16) for x in fh.read().split()], dtype=np.int64).reshape(525, 800)
    vgat.compare(got, vgat.render(px, 3, 0, vgat.OFF), 'Ethernet writing')
    assert (await xfer(dut, VGA + 4)) & 4 == 0, 'UNDERRUN with Ethernet writing'
    cov().hit('vsys:vga:eth_writing')
    cov().save()

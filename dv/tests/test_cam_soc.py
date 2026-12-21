"""The smart camera and the people counter on the detector SoC: the real fw/detect.c on the
RV32I core, a model OV7670 on the camera pins, cocotb as the PC on the RMII pins
(make -C dv cam_soc). Until this test, these firmware flows were only checked on the PC
(fw/test_counter.py, fw/test_boxes.py) and the blocks under them on their own (vga, cam,
video_sys); this is the first run of them together on the SoC.

  test_counter_commands   one boot, then every UDP command of fw/people.h on port 5006: CQ, CL
                          (and the cyan line it draws on the VGA overlay), CR, CH, CP (a 20 ms
                          periodic status, then off), and the errors (unknown command, too short,
                          empty). Every reply is parsed as JSON and checked field by field.
  test_counter_crossing   nine video frames over Ethernet, the golden frame slid left and right
                          across a vertical counting line. Every frame's reply grid is bit-exact
                          against the integer model, every frame's boxes are the rectangles the
                          VGA overlay draws, and the "cross" reports (id, direction, in, out,
                          occupancy, frame) are exactly what host/people_counter.py (the
                          counter's Python twin) makes of the same boxes.
  test_camera_zone        SW1 up: the firmware finds the camera over SCCB (LED10), camera
                          frames flow through the detector with no PC, and the overlay draws the
                          boxes the integer model finds in the camera's picture. BTNR/BTNL step
                          the alarm zone (LED11 and the zone's colour follow where the people
                          are), BTNU steps the counting line presets, the status says "src":"cam".
                          SW1 down stops the camera and clears LED10 and the alarm.
  test_warm_reset         CPU reset (CPU_RESETN) while the accelerator is running a frame: the
                          firmware comes back without re-running the golden test (the power-up
                          result stands on LED15), the counter and overlay are back at their
                          defaults, and the next frame's reply is bit-exact again.

The tests share one simulation and run in this order; each starts where the last one left off.
"""
import json
import os
import struct
import sys

import numpy as np
import cocotb
import cocotb.utils
from cocotb.triggers import FallingEdge, RisingEdge, Timer, ReadOnly

from fcov import cov
from test_video_eth import send, capture, eth
from test_det_soc import check_fcs, ip_sum, PC_MAC, PC_IP, BOARD_IP

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path[:0] = [os.path.join(ROOT, 'ml'), os.path.join(ROOT, 'host')]
import det_export as de        # noqa: E402
import det_netdef as nd        # noqa: E402
import people_counter as pc    # noqa: E402

CNT_PORT = 5006
PC_PORT = 7000
BTN_C, BTN_U, BTN_L, BTN_R, BTN_D = 1, 2, 4, 8, 16
SW_CAM = 1 << 1
LED_CAM, LED_ALARM, LED_OK = 1 << 10, 1 << 11, 1 << 15
COL_BOX, COL_ZONE, COL_ALARM, COL_LINE = 0x0F0, 0xFF0, 0xF00, 0x0FF
RECT_EN = 1 << 12
ZONES = [(0, 0, 0, 0), (0, 0, 52, 119), (53, 0, 106, 119), (107, 0, 159, 119), (0, 0, 159, 119)]
GREY = 57                              # pixel >> 1 of the background slid in at a frame's edge
SLIDE = [-48, -36, -24, -12, 0, 12, 0, -12, -24]    # the golden frame's x offset, frame by frame
LINE = (80, 0, 80, 119)

_q = None
_tables = None


def model():
    global _q, _tables
    if _q is None:
        _q = de.load_q()
        with open(os.path.join(ROOT, 'mem', 'det', 'meta.json')) as f:
            meta = json.load(f)
        _tables = nd.box_tables(meta['s_out'])
    return _q, _tables


def golden():
    return np.load(os.path.join(ROOT, 'golden', 'det_golden.npz'))['frame'].astype(np.int64)


def slide(f, dx):
    g = np.full_like(f, GREY)
    if dx >= 0:
        g[:, :, dx:] = f[:, :, :f.shape[2] - dx]
    else:
        g[:, :, :f.shape[2] + dx] = f[:, :, -dx:]
    return g.astype(np.int8)


def grid_and_boxes(frame):
    q, t = model()
    grid = de.run_int(q, frame)[-1]
    return np.asarray(grid).astype(np.int8), nd.decode_int(grid, t)


def world():
    """640x480 RGB888 for the model OV7670: the golden frame 4x enlarged, so QVGA (the model's
    2x shrink) then DECIM gives it back at 160x120"""
    rgb = np.transpose(golden(), (1, 2, 0)) << 1
    return rgb.repeat(4, 0).repeat(4, 1)


def rgb565(w):
    return (w[..., 0] >> 3) << 11 | (w[..., 1] >> 2) << 5 | (w[..., 2] >> 3)


def cam_frame():
    """what rtl/cam_dvp.sv leaves in the frame RAM for the world above: int8 [3][120][160]"""
    win = rgb565(world())[::4, ::4]
    r5, g6, b5 = win >> 11 & 31, win >> 5 & 63, win & 31
    return np.stack(((r5 << 2) | (r5 >> 3), (g6 << 1) | (g6 >> 5), (b5 << 2) | (b5 >> 3))).astype(np.int8)


def gen(out):
    """the model camera's world (one RGB565 word per line)"""
    os.makedirs(out, exist_ok=True)
    w = rgb565(world()).reshape(-1)
    with open(os.path.join(out, 'world.hex'), 'w') as f:
        f.write('\n'.join(f'{v:04x}' for v in w) + '\n')


# ---- the PC on the wire --------------------------------------------------------------------------

class Pc:
    """Everything the board transmits, parsed, in order; and the PC's side of the protocols."""

    def __init__(self, dut):
        self.dut = dut
        self.got = []            # (kind, info) in arrival order
        self.board_mac = None
        self.watch()

    def watch(self):
        """start the transmit monitor: cocotb ends a test's coroutines with the test, so every
        test starts its own"""
        cocotb.start_soon(self._monitor())

    async def _monitor(self):
        while True:
            b = check_fcs(await capture(self.dut))
            self.got.append(self._parse(b))

    @staticmethod
    def _parse(b):
        et = b[12:14]
        if et == b'\x08\x06':
            op = b[20:22]
            return ('arp_reply' if op == b'\x00\x02' else 'arp_request', b)
        assert et == b'\x08\x00', f'not ARP or IPv4: {b[:16].hex()}'
        ip = b[14:34]
        assert ip[0] == 0x45 and ip[9] == 17 and ip[12:16] == BOARD_IP, ip.hex()
        assert ip_sum(ip) == 0xFFFF, 'IP header checksum'
        sport, dport, ulen, _ = struct.unpack('>HHHH', b[34:42])
        assert struct.unpack('>H', ip[2:4])[0] == 20 + ulen
        data = b[42:42 + ulen - 8]
        if sport == CNT_PORT:
            msg = json.loads(data.decode())
            return ('json', {'msg': msg, 'mac': b[:6], 'ip': ip[16:20], 'port': dport})
        assert sport == 5005 and data[:1] == b'R', f'UDP from port {sport}: {data[:8]}'
        grid = np.frombuffer(data[1:1 + nd.GRID_BYTES], dtype=np.int8).reshape(nd.GRID_C, nd.GRID_H, nd.GRID_W)
        return ('reply', {'grid': grid, 'mac': b[:6], 'port': dport})

    async def wait(self, n_before, pred, ms=60, what='a frame'):
        """the first frame after index n_before that pred accepts"""
        for _ in range(ms * 10):
            for g in self.got[n_before:]:
                if pred(g):
                    return g
            await Timer(100, 'us')
        raise AssertionError(f'no {what} in {ms} ms; got {[g[0] for g in self.got[n_before:]]}')

    async def arp(self):
        arp = bytes([0, 1, 8, 0, 6, 4, 0, 1]) + PC_MAC + PC_IP + bytes(6) + BOARD_IP
        n = len(self.got)
        await send(self.dut, eth(b'\xff' * 6, PC_MAC, b'\x08\x06', arp))
        g = await self.wait(n, lambda g: g[0] == 'arp_reply', what='ARP reply')
        self.board_mac = g[1][22:28]

    def udp(self, sport, dport, payload, ip=PC_IP, mac=PC_MAC):
        udp = struct.pack('>HHHH', sport, dport, 8 + len(payload), 0) + payload
        h = bytes([0x45, 0]) + struct.pack('>H', 20 + len(udp)) + bytes(4) + bytes([64, 17]) + bytes(2) + ip + BOARD_IP
        return eth(self.board_mac, mac, b'\x08\x00', h + udp)

    async def command(self, payload, sport=PC_PORT):
        """a command on port 5006 -> the JSON reply sent back to us"""
        n = len(self.got)
        await send(self.dut, self.udp(sport, CNT_PORT, payload))
        g = await self.wait(n, lambda g: g[0] == 'json' and g[1]['port'] == sport and
                            ('re' in g[1]['msg'] or g[1]['msg']['t'] == 'error'), what=f'reply to {payload!r}')
        assert g[1]['mac'] == PC_MAC and g[1]['ip'] == PC_IP
        return g[1]['msg']

    async def frame(self, frame, frame_id):
        """a video frame in UDP packets to port 5005 -> the board's reply"""
        raw = frame.astype(np.uint8).tobytes()
        n = len(self.got)
        for off in range(0, len(raw), 1400):
            app = b'VF' + struct.pack('<HI', frame_id, off) + raw[off:off + 1400]
            await send(self.dut, self.udp(6000, 5005, app))
        g = await self.wait(n, lambda g: g[0] == 'reply', ms=80, what='frame reply')
        return n, g[1]


def bss_end():
    """fw/detect.c's _end (top of .bss), from the ELF if the RISC-V tools are here, else None"""
    import shutil
    import subprocess
    elf = os.path.join(ROOT, 'fw', 'build', 'detect.elf')
    nm = shutil.which('riscv64-unknown-elf-nm')
    if not nm or not os.path.exists(elf):
        return None
    for ln in subprocess.run([nm, elf], capture_output=True, text=True).stdout.splitlines():
        f = ln.split()
        if len(f) == 3 and f[2] == '_end':
            return int(f[0], 16)
    return None


def check_stack(dut):
    """the stack never grew down into .bss (it did, before boxes.h kept its candidates as cell
    numbers: the people counter's line and totals were overwritten every frame with a person)"""
    end = bss_end()
    sp = int(dut.sp_min.value)
    if end is None:
        dut._log.warning(f'no detect.elf / riscv64-unknown-elf-nm: stack low-water mark {sp:#x} not checked')
        return
    dut._log.info(f'stack low-water mark {sp:#x}, .bss ends at {end:#x}: {sp - end} bytes to spare')
    assert sp >= end, f'the stack reached {sp:#x}, below the end of .bss {end:#x}'


def check_msg(m, **want):
    assert m['v'] == 1 and m['dev'] == 'jfcam-5501', m
    for k, v in want.items():
        assert m[k] == v, f'{k}: {m[k]!r}, want {v!r} in {m}'


async def vga_frame(dut, n=1):
    """wait for n whole VGA frames to start after now: what the overlay shows has been committed"""
    f0 = int(dut.vga_frames.value)
    for _ in range(400 * (n + 1)):
        await Timer(50, 'us')
        if int(dut.vga_frames.value) >= f0 + n + 1:
            return
    raise AssertionError('the VGA output stopped')


def rects(dut):
    pos, cfg = dut.rect_pos.value.integer, dut.rect_cfg.value.integer
    out = []
    for i in range(8):
        p = pos >> (32 * i) & 0xFFFFFFFF
        c = cfg >> (14 * i) & 0x3FFF
        out.append(((p & 255, p >> 8 & 255, p >> 16 & 255, p >> 24), c))
    return out


def check_boxes(dut, boxes, track=-1):
    """rects 0..5: the people (x1, y1 inclusive), the rest off"""
    r = rects(dut)
    for i in range(6):
        if i < len(boxes):
            _, x0, y0, x1, y1 = boxes[i]
            want = (x0, y0, x1 - 1 if x1 > x0 else x1, y1 - 1 if y1 > y0 else y1)
            assert r[i] == (want, RECT_EN | COL_BOX), f'rect {i}: {r[i]}, want {want}'
        else:
            assert r[i][1] & RECT_EN == 0, f'rect {i} should be off: {r[i]}'


async def press(dut, b):
    dut.btn.value = b
    await Timer(2, 'us')
    dut.btn.value = 0
    await Timer(2, 'us')


async def boot(dut, cold=True):
    if cold:
        dut.sw.value = 0
        dut.btn.value = 0
        dut.rmii_crs_dv.value = 0
        dut.rmii_rxd.value = 0
    dut.rst_n.value = 0
    for _ in range(10):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    for _ in range(40000):
        await Timer(2, 'us')
        if dut.phy_rst_n.value == 1:
            break
    assert dut.phy_rst_n.value == 1, 'firmware never finished booting'
    assert dut.leds.value.integer & 0xC000 == LED_OK, f'self-test LEDs {dut.leds.value.integer:#x}'


_pc = None


async def the_pc(dut):
    """the one simulation's PC, after the cold boot (the first test to run makes it)"""
    global _pc
    if _pc is None:
        await boot(dut)
        _pc = Pc(dut)
        await _pc.arp()
        cov().hit('det:boot')
        cov().hit('det:arp')
    else:
        _pc.watch()
    return _pc


@cocotb.test()
async def test_counter_commands(dut):
    c = cov()
    p = await the_pc(dut)
    m = await p.command(b'CQ')
    check_msg(m, t='status', re='CQ', seq=0, frames=0, people=0, tracks=0, src='none',
              line=[0, 0, 0, 0], zone=0, alarm=False, selftest=True)
    assert m['in'] == 0 and m['out'] == 0 and m['occ'] == 0, m
    c.hit('cam_soc:cmd:status')
    # errors: unknown, too short, empty; each is answered to its sender and keeps seq
    check_msg(await p.command(b'CX'), t='error', code=1)
    check_msg(await p.command(b'Q'), t='error', code=1)
    check_msg(await p.command(b'C'), t='error', code=2)
    check_msg(await p.command(b''), t='error', code=2)
    check_msg(await p.command(b'CL\x01\x02'), t='error', code=2)
    check_msg(await p.command(b'CH\x01'), t='error', code=2)
    check_msg(await p.command(b'CP\x01\x00'), t='error', code=2)
    c.hit('cam_soc:cmd:errors')
    # the counting line, and the overlay's cyan line rectangle (rect 6)
    m = await p.command(b'CL' + bytes(LINE))
    check_msg(m, t='status', re='CL', line=list(LINE), seq=0)
    await vga_frame(dut)
    assert rects(dut)[6] == ((80, 0, 80, 119), RECT_EN | COL_LINE), rects(dut)[6]
    # a diagonal line counts but can't be drawn: rect 6 off; then back to the vertical one
    check_msg(await p.command(b'CL' + bytes((0, 0, 159, 119))), line=[0, 0, 159, 119])
    await vga_frame(dut)
    assert rects(dut)[6][1] & RECT_EN == 0, rects(dut)[6]
    check_msg(await p.command(b'CL' + bytes(LINE)), line=list(LINE))
    c.hit('cam_soc:cmd:line')
    check_msg(await p.command(b'CR'), re='CR', **{'in': 0, 'out': 0})
    # a 20 ms periodic status to the report host (we are 192.168.7.1: the default), seq counts
    # reports only; then the period is turned off
    n = len(p.got)
    check_msg(await p.command(b'CP' + struct.pack('<I', 20)), re='CP')
    reps = []
    for _ in range(600):
        await Timer(100, 'us')
        reps = [g[1] for g in p.got[n:] if g[0] == 'json' and 're' not in g[1]['msg']]
        if len(reps) >= 2:
            break
    assert len(reps) >= 2, f'periodic status: {len(reps)} in 60 ms'
    for k, r in enumerate(reps[:2]):
        assert r['port'] == CNT_PORT and r['mac'] == PC_MAC and r['ip'] == PC_IP, r
        check_msg(r['msg'], t='status', seq=k)
    c.hit('cam_soc:cmd:period')
    check_msg(await p.command(b'CP' + bytes(4)), re='CP')
    n = len(p.got)
    await Timer(30, 'ms')
    assert not [g for g in p.got[n:] if g[0] == 'json'], 'a status after CP 0'
    # CH: the sender becomes the report host, at the port given; then back to port 5006
    m = await p.command(b'CH' + struct.pack('<H', 7001), sport=7002)
    check_msg(m, re='CH')
    n = len(p.got)
    check_msg(await p.command(b'CP' + struct.pack('<I', 10)), re='CP')
    r = await p.wait(n, lambda g: g[0] == 'json' and 're' not in g[1]['msg'], what='status to the new host')
    assert r[1]['port'] == 7001, r[1]
    check_msg(await p.command(b'CP' + bytes(4)), re='CP')
    check_msg(await p.command(b'CH' + bytes(2), sport=CNT_PORT), re='CH')
    await Timer(1, 'ms')
    c.hit('cam_soc:cmd:host')
    check_stack(dut)
    c.save()


@cocotb.test()
async def test_counter_crossing(dut):
    c = cov()
    p = await the_pc(dut)
    check_msg(await p.command(b'CL' + bytes(LINE)), line=list(LINE))
    check_msg(await p.command(b'CR'), **{'in': 0, 'out': 0})
    base = (await p.command(b'CQ'))['frames']
    twin = pc.Counter()
    twin.set_line(*LINE)
    f0 = golden()
    seq = None
    crossings = 0
    for k, dx in enumerate(SLIDE):
        frame = slide(f0, dx)
        grid, boxes = grid_and_boxes(frame)
        events = twin.update(boxes)
        n, rep = await p.frame(frame, 100 + k)
        assert (rep['grid'] == grid).all(), f'frame {k}: {(rep["grid"] != grid).sum()} grid bytes differ'
        assert rep['port'] == 6000
        # the crossings go out before the reply (overlay() runs before reply_frame())
        got = [g[1]['msg'] for g in p.got[n:] if g[0] == 'json' and g[1]['msg']['t'] == 'cross']
        assert len(got) == len(events), f'frame {k} (dx {dx}): crossings {got}, want {events}'
        for m, (tid, d) in zip(got, events):
            check_msg(m, frame=base + k + 1, id=tid, dir=d)
            if seq is not None:
                assert m['seq'] == seq + 1, m
            seq = m['seq']
            crossings += 1
        assert all(m['in'] == twin.n_in and m['out'] == twin.n_out and m['occ'] == twin.occupancy() for m in got[-1:])
        await vga_frame(dut)
        check_boxes(dut, boxes)
        dut._log.info(f'frame {k} dx {dx:+d}: {len(boxes)} boxes, crossings {events}')
    assert twin.n_in >= 1 and twin.n_out >= 1 and crossings == twin.n_in + twin.n_out
    m = await p.command(b'CQ')
    check_msg(m, src='eth', frames=base + len(SLIDE), people=len(boxes), tracks=twin.tracks(),
              **{'in': twin.n_in, 'out': twin.n_out, 'occ': twin.occupancy()})
    c.hit('cam_soc:eth:boxes')
    c.hit('cam_soc:cross:in')
    c.hit('cam_soc:cross:out')
    # BTND zeroes the totals
    await press(dut, BTN_D)
    await Timer(200, 'us')
    check_msg(await p.command(b'CQ'), **{'in': 0, 'out': 0, 'occ': 0})
    c.hit('cam_soc:btn:zero')
    check_stack(dut)
    c.save()


@cocotb.test()
async def test_camera_zone(dut):
    c = cov()
    p = await the_pc(dut)
    check_msg(await p.command(b'CL' + bytes(4)), line=[0, 0, 0, 0])
    _, boxes = grid_and_boxes(cam_frame())
    assert len(boxes) >= 2, boxes
    cx = [(b[1] + b[3]) >> 1 for b in boxes]
    cy = [(b[2] + b[4]) >> 1 for b in boxes]

    def zone_hit(z):
        x0, y0, x1, y1 = ZONES[z]
        return z != 0 and any(x0 <= x <= x1 and y0 <= y <= y1 for x, y in zip(cx, cy))

    frames0 = int(dut.cam_frames.value)
    dut.sw.value = SW_CAM
    for _ in range(2000):                      # the SCCB probe and setup (~40 register writes,
        await Timer(100, 'us')                 # bit-banged), then LED10
        if dut.leds.value.integer & LED_CAM:
            break
    assert dut.leds.value.integer & LED_CAM, f'LED10 never came on; SCCB writes {int(dut.cam_writes.value)}'
    assert dut.cam_ctrl.value.integer & 0x6 == 0x6, f'camera not set up (OWN, DECIM): {dut.cam_ctrl.value}'
    c.hit('cam_soc:cam:start')
    # camera frames through the detector: wait for two, the overlay must show the model's boxes
    m0 = (await p.command(b'CQ'))['frames']
    for _ in range(1500):
        await Timer(100, 'us')
        if int(dut.cam_frames.value) >= frames0 + 3:
            break
    await vga_frame(dut, 2)
    m = await p.command(b'CQ')
    assert m['frames'] >= m0 + 1, (m0, m)
    check_msg(m, src='cam', people=len(boxes))
    check_boxes(dut, boxes)
    c.hit('cam_soc:cam:boxes')
    # the zone: BTNR steps 0 -> 1 -> 2 -> 3 -> 4 -> 0, BTNL back. After each step wait for a
    # camera frame (the alarm is worked out per frame) and look at LED11 and rect 7
    zone = 0
    seen = set()
    for b in [BTN_R] * 5 + [BTN_L] * 2:
        await press(dut, b)
        zone = (zone + 1) % 5 if b == BTN_R else (zone - 1) % 5
        n = len(p.got)
        f = (await p.command(b'CQ'))['frames']
        for _ in range(800):
            m = await p.command(b'CQ')
            if m['frames'] >= f + 2:
                break
            await Timer(1, 'ms')
        al = zone_hit(zone)
        check_msg(m, zone=zone, alarm=al)
        await vga_frame(dut)
        assert bool(dut.leds.value.integer & LED_ALARM) == al, f'zone {zone}: LED11 {dut.leds.value}'
        r7 = rects(dut)[7]
        if zone:
            assert r7 == (ZONES[zone], RECT_EN | (COL_ALARM if al else COL_ZONE)), (zone, r7)
        else:
            assert r7[1] & RECT_EN == 0, r7
        seen.add((zone, al))
        dut._log.info(f'zone {zone}: alarm {al}')
    assert (3, True) in seen or (4, True) in seen, seen
    assert any(not a for z, a in seen if z), seen
    c.hit('cam_soc:zone:alarm')
    c.hit('cam_soc:zone:quiet')
    c.hit('cam_soc:zone:none')
    # BTNU steps the counting line presets: vertical through the middle, horizontal, none
    for want, rect in (((80, 0, 80, 119), (80, 0, 80, 119)), ((0, 60, 159, 60), (0, 60, 159, 60)),
                       ((0, 0, 0, 0), None)):
        await press(dut, BTN_U)
        await Timer(200, 'us')
        check_msg(await p.command(b'CQ'), line=list(want))
        await vga_frame(dut)
        r6 = rects(dut)[6]
        if rect:
            assert r6 == (rect, RECT_EN | COL_LINE), r6
        else:
            assert r6[1] & RECT_EN == 0, r6
    c.hit('cam_soc:btn:line')
    # SW1 down: the camera stops after its frame, LED10 and the alarm go off
    while zone != 4:                             # leave the alarm on first, to see it cleared
        await press(dut, BTN_R)
        zone = (zone + 1) % 5
    f = (await p.command(b'CQ'))['frames']           # a zone change clears the alarm until
    for _ in range(800):                              # the next camera frames are judged
        m = await p.command(b'CQ')
        if m['frames'] >= f + 2:
            break
        await Timer(1, 'ms')
    check_msg(m, zone=4, alarm=zone_hit(4))
    assert zone_hit(4), 'the test scene must set off zone 4'
    await vga_frame(dut)
    assert dut.leds.value.integer & LED_ALARM
    dut.sw.value = 0
    await Timer(2, 'ms')
    assert dut.leds.value.integer & (LED_CAM | LED_ALARM) == 0, f'LEDs {dut.leds.value.integer:#x}'
    assert dut.cam_ctrl.value.integer & 0x6 == 0, f'camera still owns the frame RAM: {dut.cam_ctrl.value}'
    f = int(dut.cam_frames.value)
    # the Ethernet works again as the frame source
    _, rep = await p.frame(slide(golden(), 0), 300)
    assert (rep['grid'] == grid_and_boxes(slide(golden(), 0))[0]).all()
    check_msg(await p.command(b'CQ'), src='eth')
    c.hit('cam_soc:cam:stop')
    # put the zone back to none for the next test
    await press(dut, BTN_R)
    check_stack(dut)
    c.save()


@cocotb.test()
async def test_warm_reset(dut):
    c = cov()
    p = await the_pc(dut)
    if dut.sw.value.integer:                   # Ethernet frames, whatever the last test left:
        dut.sw.value = 0                       # the camera lets go of the frame RAM after the
        await Timer(40, 'ms')                  # frame in flight
    check_msg(await p.command(b'CL' + bytes(LINE)), line=list(LINE))
    check_msg(await p.command(b'CP' + struct.pack('<I', 1000)), re='CP')
    frame = slide(golden(), -12)
    grid, boxes = grid_and_boxes(frame)
    # a frame, and the CPU reset while the accelerator runs it
    raw = frame.astype(np.uint8).tobytes()
    for off in range(0, len(raw), 1400):
        app = b'VF' + struct.pack('<HI', 500, off) + raw[off:off + 1400]
        await send(dut, p.udp(6000, 5005, app))
    for _ in range(200000):
        await RisingEdge(dut.clk)
        if dut.accel_busy.value == 1:
            break
    assert dut.accel_busy.value == 1, 'the frame never reached the accelerator'
    for _ in range(3000):                       # well into the first layers
        await RisingEdge(dut.clk)
    assert dut.accel_busy.value == 1
    t0 = cocotb.utils.get_sim_time('us')
    n = len(p.got)
    await boot(dut, cold=False)
    took = cocotb.utils.get_sim_time('us') - t0
    # a warm boot doesn't run the golden test (the frame RAM holds a video frame now): it is up
    # after the ~10 ms PHY reset loop, where a cold boot also spends ~14.3 ms on the inference
    assert took < 20000, f'warm boot took {took} us'
    assert not [g for g in p.got[n:] if g[0] == 'reply'], 'a reply to the frame cut by the reset'
    c.hit('cam_soc:reset:mid_run')
    # everything people.h and smartcam.h keep is back at its default
    m = await p.command(b'CQ')
    check_msg(m, re='CQ', seq=0, frames=0, people=0, tracks=0, src='none', line=[0, 0, 0, 0], zone=0,
              alarm=False, selftest=True, **{'in': 0, 'out': 0})
    assert all(cfg & RECT_EN == 0 for _, cfg in rects(dut)), rects(dut)
    # the accelerator is fine after the reset: the same frame again, bit-exact
    _, rep = await p.frame(frame, 501)
    assert (rep['grid'] == grid).all(), f'{(rep["grid"] != grid).sum()} grid bytes differ after the reset'
    await vga_frame(dut)
    check_boxes(dut, boxes)
    check_msg(await p.command(b'CQ'), frames=1, src='eth', people=len(boxes))
    c.hit('cam_soc:reset:recovers')
    check_stack(dut)
    c.save()


if __name__ == '__main__':
    gen(sys.argv[sys.argv.index('--gen') + 1])

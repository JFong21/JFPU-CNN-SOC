"""The detector board top's pins beyond clocking, reset, LEDs, 7-seg, UART and Ethernet
(those are dv/tests/test_board.py): the camera, the VGA port, the mic array, the pan servo and
stepper, the search-and-rescue payload and the alarm (make -C dv board_pins).

board/nexys_a7_det_top.sv runs the real core and fabric with fw/pintest.c, a bus monitor on the
USB UART: the test reads and writes registers through the UART pins, and models sit on the other
pins (dv/tb/board_tb.sv's board_pins_tb). Until this test the blocks behind these pins were only
run at the SoC level (soc_top), so the top's port list, its IOBUF for the SCCB data line, its
PDM clock fan-out and the ALARM wire had never carried a signal in simulation. Checked:

  * alarm: LED11 written through the bus shows on ALARM.
  * camera: XCLK is 25 MHz only while CTRL turns it on; RESET and PWDN follow CTRL; the model
    sensor only sends while it has clock, reset released and power. SCCB both ways through the
    open-drain pad (product id 0x76 0x73, a register written and read back). Then the model's
    QVGA frames of a random picture go in on the pixel pins with DECIM, the VGA port shows the
    frame RAM 4x with two rectangles (a border and a fill), and the picture grabbed off the VGA
    pins equals, pixel for pixel, what the camera picture should give; HS / VS periods and
    widths are 640x480 at 60 Hz.
  * mics: both PDM clock pins at 3.125 MHz; noise on each data pin on its own raises the
    beamformer's power far above silence, so every pin reaches the array.
  * servo: 1000 us then 2000 us pulses at the (shortened) period; off: the pin stays low.
  * stepper: EN follows the driver bit; a move of +N gives N STEP pulses with DIR high, a move
    back gives the rest with DIR low, and the position agrees; the home pin reads back.
  * Lepton: CS goes low after the resync hold, SCK runs, and the tile table built from the bits
    on MISO equals sar/lepton.py's for the frame the model camera sent.
  * MAVLink UART: a byte written goes out on MAV_TX; a byte on MAV_RX is read back.
  * release servo: the safety switch (SW14) reads back; 1000 us hold pulses; arm + fire with SW14
    up gives 2000 us release pulses; disarm closes it again.
  * beacon: the strobe and the siren run while enabled and stop when not.
"""
import os
import sys

import numpy as np
import cocotb
import cocotb.utils
from cocotb.queue import Queue
from cocotb.triggers import RisingEdge, FallingEdge, Timer, First, with_timeout

from fcov import cov

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, ROOT)
from sar import lepton as L          # noqa: E402

UART_NS = 250                        # the top's 4 Mbaud
MAV_NS = 1000                        # MAV_BAUD 1 Mbaud in board_pins_tb
SERVO_PERIOD_US = 3000               # board_pins_tb's SERVO_PERIOD_US
DROP_PERIOD_US = SERVO_PERIOD_US       # soc_fabric gives the release servo the same period

GPIO_LEDS = 0x10000000
CAM = 0x150F0000
CAM_CTRL, CAM_STATUS, CAM_SIZE = CAM + 0x00, CAM + 0x08, CAM + 0x0C
CAM_RUN, CAM_OWN, CAM_DECIM, CAM_XCLK, CAM_RESET_N, CAM_PWDN = 1, 2, 4, 0x10, 0x100, 0x200
VGA = 0x150E0000
VGA_CTRL, VGA_COMMIT, VGA_BG = VGA + 0x00, VGA + 0x08, VGA + 0x0C
SND = 0x18000000
SND_CTRL, SND_DOA, SND_DOA_POW = SND + 0x00, SND + 0x04, SND + 0x08
SERVO_TGT, SERVO_STEP = SND + 0x20, SND + 0x28
STP_CTRL, STP_STAT, STP_POS, STP_TGT = SND + 0x40, SND + 0x44, SND + 0x48, SND + 0x4C
SAR = 0x19000000
TH_CTRL, TH_STAT, TH_TILES = SAR + 0x000, SAR + 0x004, SAR + 0x200
MAV_DATA, MAV_STATUS = SAR + 0x400, SAR + 0x404
DROP_ARM, DROP_FIRE, BEACON = SAR + 0x600, SAR + 0x604, SAR + 0x608
ARM_KEY, FIRE_KEY = 0xA5A55A5A, 0xF1BED20B

# the overlay rectangles: (x0, y0, x1, y1) in frame pixels, colour, fill
RECTS = [((10, 20, 60, 50), 0xF0F, False), ((100, 70, 120, 90), 0x00F, True)]


# ---- what the models are given (dv/Makefile: --gen DIR) --------------------------------------------

def world():
    """640x480 RGB565, random: the sensor's QVGA keeps every 2nd pixel and DECIM every 2nd of
    those, so the frame RAM gets world[::4, ::4]"""
    return np.random.default_rng(11).integers(0, 1 << 16, size=(480, 640), dtype=np.int64)


def thermal():
    return L.scene(np.random.default_rng(5), people=[(40, 30, 4), (120, 90, 3)], fires=[(80, 60, 5)])


def gen(out):
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'world.hex'), 'w') as f:
        f.write(''.join(f'{v:04x}\n' for v in world().ravel()))
    pk, sync = L.frame_packets(thermal(), n_discard=2, repeats=0)
    L.stream_hex(pk, os.path.join(out, 'lep.hex'))
    with open(os.path.join(out, 'lep_sync.txt'), 'w') as f:
        f.write(''.join(f'{x}\n' for x in sync))


def expected_vga():
    """640x480 RGB444 the VGA pins should carry: the camera's frame (cam_dvp's 7-bit planes,
    their top 4 bits) 4x, then the rectangles (vga_overlay.sv's rules)"""
    win = world()[::4, ::4]
    r5, g6, b5 = win >> 11 & 31, win >> 5 & 63, win & 31
    r7, g7, b7 = (r5 << 2) | (r5 >> 3), (g6 << 1) | (g6 >> 5), (b5 << 2) | (b5 >> 3)
    px = (r7 >> 3) << 8 | (g7 >> 3) << 4 | (b7 >> 3)
    img = px.repeat(4, 0).repeat(4, 1)
    yy, xx = np.mgrid[0:480, 0:640]
    for (x0, y0, x1, y1), col, fill in reversed(RECTS):     # rectangle 0 on top
        X0, Y0, X1, Y1 = 4 * x0, 4 * y0, 4 * x1 + 3, 4 * y1 + 3
        inside = (xx >= X0) & (xx <= X1) & (yy >= Y0) & (yy <= Y1)
        edge = (xx <= X0 + 1) | (xx + 1 >= X1) | (yy <= Y0 + 1) | (yy + 1 >= Y1)
        img[inside & (fill | edge)] = col
    return img


# ---- serial lines --------------------------------------------------------------------------------

async def rx_task(pin, bit_ns, q):
    """every byte on a UART line, into q"""
    while True:
        await FallingEdge(pin)
        await Timer(bit_ns // 2, 'ns')
        if int(pin.value):
            continue                      # a glitch
        v = 0
        for i in range(8):
            await Timer(bit_ns, 'ns')
            v |= int(pin.value) << i
        await Timer(bit_ns, 'ns')
        assert int(pin.value) == 1, 'stop bit'
        await q.put(v)


async def tx_byte(pin, bit_ns, b):
    for bit in [0] + [(b >> i) & 1 for i in range(8)] + [1]:
        pin.value = bit
        await Timer(bit_ns, 'ns')


class Mon:
    """fw/pintest.c's commands over the USB UART pins"""

    def __init__(self, dut):
        self.dut = dut
        self.q = Queue()
        cocotb.start_soon(rx_task(dut.UART_RXD_OUT, UART_NS, self.q))

    async def _send(self, bs):
        for b in bs:
            await tx_byte(self.dut.UART_TXD_IN, UART_NS, b)

    async def _get(self, n):
        return bytes([await with_timeout(self.q.get(), 2, 'ms') for _ in range(n)])

    async def w(self, a, v):
        await self._send(b'W' + a.to_bytes(4, 'little') + (v & 0xFFFFFFFF).to_bytes(4, 'little'))
        assert await self._get(1) == b'k'

    async def r(self, a):
        await self._send(b'R' + a.to_bytes(4, 'little'))
        return int.from_bytes(await self._get(4), 'little')

    async def sccb_rd(self, reg):
        await self._send(bytes([ord('S'), reg]))
        return (await self._get(1))[0]

    async def sccb_wr(self, reg, val):
        await self._send(bytes([ord('T'), reg, val]))
        assert await self._get(1) == b'k'

    async def poll(self, a, pred, ms, what, every_us=200):
        t_end = cocotb.utils.get_sim_time('us') + ms * 1000
        while True:
            v = await self.r(a)
            if pred(v):
                return v
            assert cocotb.utils.get_sim_time('us') < t_end, f'{what}: last read {v:#x}'
            await Timer(every_us, 'us')


# ---- pin measurements ----------------------------------------------------------------------------

async def count_rises(pin, ns):
    n = 0
    t_end = cocotb.utils.get_sim_time('ns') + ns
    while True:
        left = t_end - cocotb.utils.get_sim_time('ns')
        if left <= 0:
            return n
        r = await First(RisingEdge(pin), Timer(left, 'ns'))
        if isinstance(r, RisingEdge):
            n += 1


async def pulse(pin, limit_us):
    """the next whole high pulse: (width, time from its rise to the next rise), us"""
    async def go():
        await RisingEdge(pin)
        t0 = cocotb.utils.get_sim_time('ns')
        await FallingEdge(pin)
        t1 = cocotb.utils.get_sim_time('ns')
        await RisingEdge(pin)
        t2 = cocotb.utils.get_sim_time('ns')
        return (t1 - t0) / 1000, (t2 - t0) / 1000
    return await with_timeout(go(), limit_us, 'us')


async def stays_low(pin, us):
    assert int(pin.value) == 0
    r = await First(RisingEdge(pin), Timer(us, 'us'))
    assert not isinstance(r, RisingEdge), f'{pin._name} rose'


# ---- the test ----------------------------------------------------------------------------------------

@cocotb.test()
async def test_board_pins(dut):
    c = cov()
    dut.CPU_RESETN.value = 1
    dut.mmcm_unlock.value = 0
    dut.SW.value = 0
    for b in (dut.BTNC, dut.BTNU, dut.BTNL, dut.BTNR, dut.BTND):
        b.value = 0
    dut.UART_TXD_IN.value = 1
    dut.MAV_RX.value = 1
    dut.STP_HOME.value = 1
    dut.pdm_noise.value = 0
    dut.vga_grab.value = 0
    await Timer(5, 'us')
    m = Mon(dut)
    assert await m.r(SAR + 0x1C) == 0x5A520001, 'SAR_ID through the monitor'

    dut._log.info('alarm')
    await alarm(dut, m, c)
    dut._log.info('camera_vga')
    await camera_vga(dut, m, c)
    dut._log.info('mics')
    await mics(dut, m, c)
    dut._log.info('servo')
    await servo(dut, m, c)
    dut._log.info('stepper')
    await stepper(dut, m, c)
    dut._log.info('lepton')
    await lepton(dut, m, c)
    dut._log.info('mavlink')
    await mavlink(dut, m, c)
    dut._log.info('release')
    await release(dut, m, c)
    dut._log.info('beacon')
    await beacon(dut, m, c)
    c.save()


async def alarm(dut, m, c):
    for v in (0x800, 0, 0x800, 0):
        await m.w(GPIO_LEDS, v)
        await Timer(100, 'ns')
        assert int(dut.ALARM.value) == (v >> 11), f'ALARM with LEDs {v:#x}'
        assert int(dut.LED.value) == v
    c.hit('board:pins:alarm')


async def camera_vga(dut, m, c):
    # no clock, reset held, powered: the model sends nothing
    assert await count_rises(dut.CAM_XCLK, 400) == 0, 'XCLK runs with CTRL = 0'
    assert int(dut.CAM_RESET.value) == 0 and int(dut.CAM_PWDN.value) == 0
    await m.w(CAM_CTRL, CAM_XCLK)
    n = await count_rises(dut.CAM_XCLK, 4000)
    assert 99 <= n <= 101, f'XCLK: {n} rising edges in 4 us, want 100 (25 MHz)'
    await m.w(CAM_CTRL, CAM_XCLK | CAM_RESET_N | CAM_PWDN)
    await Timer(1, 'us')
    assert int(dut.CAM_RESET.value) == 1 and int(dut.CAM_PWDN.value) == 1
    f0 = int(dut.cam_frames.value)
    await Timer(20, 'us')
    assert int(dut.cam_frames.value) == f0, 'the model sent with PWDN high'
    c.hit('board:pins:cam_power')
    await m.w(CAM_CTRL, CAM_XCLK | CAM_RESET_N)
    assert int(dut.CAM_PWDN.value) == 0
    # SCCB both ways through the pad
    assert await m.sccb_rd(0x0A) == 0x76, 'OV7670 PID'
    assert await m.sccb_rd(0x0B) == 0x73, 'OV7670 VER'
    c.hit('board:pins:sccb_read')
    w0 = int(dut.cam_writes.value)
    await m.sccb_wr(0x12, 0x14)                # COM7: QVGA, RGB
    assert int(dut.cam_writes.value) == w0 + 1
    assert await m.sccb_rd(0x12) == 0x14
    c.hit('board:pins:sccb_write')

    # frames in on the pixel pins
    await m.w(CAM_CTRL, CAM_RUN | CAM_OWN | CAM_DECIM | CAM_XCLK | CAM_RESET_N)
    # the frame in flight when COM7 was written is still a whole VGA frame (~50 ms), then QVGA
    await m.poll(CAM_STATUS, lambda v: (v >> 16) >= 2, 150, 'two camera frames', every_us=2000)
    size = await m.r(CAM_SIZE)
    assert size == (240 << 16 | 640), f'camera SIZE {size:#x}, want 240 lines of 640 bytes'
    c.hit('board:pins:cam_pixels')

    # the VGA port: the frame RAM 4x with two rectangles
    for i, ((x0, y0, x1, y1), col, fill) in enumerate(RECTS):
        await m.w(VGA + 0x40 + 8 * i, x0 | y0 << 8 | x1 << 16 | y1 << 24)
        await m.w(VGA + 0x44 + 8 * i, col | 1 << 16 | int(fill) << 17)
    await m.w(VGA_BG, 0x123)
    await m.w(VGA_COMMIT, 1)
    await m.w(VGA_CTRL, 3)
    # sync timing on the pins
    hw, hp = await pulse_low(dut.VGA_HS, 100)
    assert abs(hw - 3.84) < 0.02 and abs(hp - 32.0) < 0.02, f'HS low {hw} us every {hp} us'
    vw, vp = await pulse_low(dut.VGA_VS, 40000)
    assert abs(vw - 64.0) < 0.1 and abs(vp - 16800.0) < 1, f'VS low {vw} us every {vp} us'
    c.hit('board:pins:vga_sync')
    dut.vga_grab.value = 1
    await RisingEdge(dut.vga_done)
    dut.vga_grab.value = 0
    path = os.path.join(os.environ['PINS_DIR'], 'vga.hex')
    with open(path) as f:
        got = np.array([int(x, 16) for x in f.read().split()], dtype=np.int64).reshape(480, 640)
    want = expected_vga()
    bad = np.argwhere(got != want)
    assert len(bad) == 0, (f'{len(bad)} VGA pixels differ, first at (x, y) = '
                           f'{tuple(bad[0][::-1])}: got {got[tuple(bad[0])]:#05x} want {want[tuple(bad[0])]:#05x}')
    for bit in range(12):
        assert (got >> bit & 1).any() and not (got >> bit & 1).all(), f'VGA colour bit {bit} stuck'
    c.hit('board:pins:vga_frame')
    c.hit('board:pins:vga_rects')
    await m.w(CAM_CTRL, 0)                     # the model stops with its clock
    await m.w(VGA_CTRL, 0)
    await Timer(1, 'us')
    assert await count_rises(dut.CAM_XCLK, 400) == 0


async def pulse_low(pin, limit_us):
    async def go():
        await FallingEdge(pin)
        t0 = cocotb.utils.get_sim_time('ns')
        await RisingEdge(pin)
        t1 = cocotb.utils.get_sim_time('ns')
        await FallingEdge(pin)
        t2 = cocotb.utils.get_sim_time('ns')
        return (t1 - t0) / 1000, (t2 - t0) / 1000
    return await with_timeout(go(), limit_us, 'us')


async def block_power(m):
    """the beamformer's power after two whole new blocks"""
    s0 = (await m.r(SND_DOA)) >> 8 & 0xFF
    await m.poll(SND_DOA, lambda v: ((v >> 8) - s0) & 0xFF >= 2, 30, 'two audio blocks', every_us=500)
    return await m.r(SND_DOA_POW)


async def mics(dut, m, c):
    for pin in (dut.PDM_CLK0, dut.PDM_CLK1):
        n = await count_rises(pin, 3200)
        assert 9 <= n <= 11, f'{pin._name}: {n} rising edges in 3.2 us, want 10 (3.125 MHz)'
    c.hit('board:pins:pdm_clk')
    quiet = await block_power(m)
    for i in range(4):
        dut.pdm_noise.value = 1 << i
        loud = await block_power(m)
        dut.pdm_noise.value = 0
        assert loud > 16 * max(quiet, 1), f'PDM data pin {i}: power {loud} with noise, {quiet} quiet'
        c.hit(f'board:pins:pdm_dat{i}')
        quiet = await block_power(m)


async def servo(dut, m, c):
    await stays_low(dut.SERVO, 2 * SERVO_PERIOD_US)          # off at reset
    await m.w(SERVO_STEP, 0)                                 # no slew limit
    for tgt in (1000, 2000):
        await m.w(SERVO_TGT, tgt)
        await m.w(SND_CTRL, 1)
        await pulse(dut.SERVO, 3 * SERVO_PERIOD_US)          # the period the write landed in
        w, p = await pulse(dut.SERVO, 3 * SERVO_PERIOD_US)
        assert abs(w - tgt) <= 1 and abs(p - SERVO_PERIOD_US) <= 1, f'servo pulse {w} us every {p} us, want {tgt}'
    await m.w(SND_CTRL, 0)
    await Timer(SERVO_PERIOD_US, 'us')                       # a pulse in flight finishes
    await stays_low(dut.SERVO, 2 * SERVO_PERIOD_US)
    c.hit('board:pins:servo')


async def stepper(dut, m, c):
    assert int(dut.STP_EN_N.value) == 1, 'stepper driver on at reset'
    steps = {0: 0, 1: 0}

    async def count():
        while True:
            await RisingEdge(dut.STP_STEP)
            steps[int(dut.STP_DIR.value)] += 1
    t = cocotb.start_soon(count())
    await m.w(STP_CTRL, 0x9)                  # driver on, home switch active low
    await Timer(1, 'us')
    assert int(dut.STP_EN_N.value) == 0
    # a short move from rest may land a step past the target at more than a crawl, then come
    # back (stepper_ctl.sv stops dead only at a crawl): count the net, and a small overshoot
    at = 0
    for tgt in (50, -30):
        up0, dn0 = steps[1], steps[0]
        await m.w(STP_TGT, tgt & 0xFFFFFFFF)
        await m.poll(STP_STAT, lambda v: not v & 1, 20, f'stepper move to {tgt}')
        pos = await m.r(STP_POS)
        assert pos == tgt & 0xFFFFFFFF, f'STP_POS {pos:#x}, want {tgt}'
        up, dn = steps[1] - up0, steps[0] - dn0
        fwd, back = (up, dn) if tgt > at else (dn, up)
        assert up - dn == tgt - at, f'STEP pulses + {up} - {dn} for a move {at} -> {tgt}'
        assert back <= 2, f'move {at} -> {tgt}: overshot by {back} steps'
        dut._log.info(f'stepper {at} -> {tgt}: {fwd} steps forward, {back} back')
        at = tgt
    t.kill()
    c.hit('board:pins:stepper')
    for home, want in ((0, 1), (1, 0), (0, 1), (1, 0)):
        dut.STP_HOME.value = home
        await Timer(1, 'us')
        assert (await m.r(STP_STAT)) >> 4 & 1 == want, f'at home with STP_HOME = {home}'
    c.hit('board:pins:stp_home')
    await m.w(STP_CTRL, 0x8)
    await Timer(1, 'us')
    assert int(dut.STP_EN_N.value) == 1


async def lepton(dut, m, c):
    assert int(dut.LEP_CS_N.value) == 1
    await m.w(TH_CTRL, 1)
    await with_timeout(FallingEdge(dut.LEP_CS_N), 1, 'ms')
    n = await count_rises(dut.LEP_SCK, 800)
    assert 9 <= n <= 11, f'LEP_SCK: {n} rising edges in 800 ns, want 10 (12.5 MHz)'
    await m.poll(TH_STAT, lambda v: v & 0xFFFF >= 1, 80, 'a thermal frame', every_us=2000)
    want = L.tile_stats(thermal(), L.c_to_tl(27.0), L.c_to_tl(40.0), L.c_to_tl(100.0))
    got = [await m.r(TH_TILES + 4 * i) for i in range(128)]
    assert got == want, f'tile table: first difference at word {next(i for i in range(128) if got[i] != want[i])}'
    assert int(dut.lep_resyncs.value) >= 1
    await m.w(TH_CTRL, 0)
    await Timer(1, 'us')
    assert int(dut.LEP_CS_N.value) == 1
    c.hit('board:pins:lepton')


async def mavlink(dut, m, c):
    q = Queue()
    t = cocotb.start_soon(rx_task(dut.MAV_TX, MAV_NS, q))
    for b in (0xA5, 0x5A, 0x00, 0xFF):
        await m.w(MAV_DATA, b)
        assert await with_timeout(q.get(), 50, 'us') == b, 'MAV_TX byte'
    t.kill()
    c.hit('board:pins:mav_tx')
    for b in (0x3C, 0xC3):
        await tx_byte(dut.MAV_RX, MAV_NS, b)
        await m.poll(MAV_STATUS, lambda v: v & 1, 1, 'MAVLink byte received', every_us=5)
        assert (await m.r(MAV_DATA)) & 0xFF == b, 'MAV_RX byte'
    c.hit('board:pins:mav_rx')


async def release(dut, m, c):
    for sw14 in (1, 0):
        dut.SW.value = sw14 << 14
        await Timer(1, 'us')
        assert (await m.r(DROP_ARM)) >> 2 & 1 == sw14, f'safety switch reads back with SW14 = {sw14}'
    c.hit('board:pins:drop_safe')
    w, p = await pulse(dut.DROP_PWM, 3 * DROP_PERIOD_US)
    assert abs(w - 1000) <= 1 and abs(p - DROP_PERIOD_US) <= 1, f'hold pulse {w} us every {p} us'
    dut.SW.value = 1 << 14
    await Timer(1, 'us')
    await m.w(DROP_ARM, ARM_KEY)
    assert (await m.r(DROP_ARM)) & 3 == 1, 'armed'
    await m.w(DROP_FIRE, FIRE_KEY)
    assert (await m.r(DROP_ARM)) & 3 == 2, 'releasing'
    await pulse(dut.DROP_PWM, 3 * DROP_PERIOD_US)
    w, _ = await pulse(dut.DROP_PWM, 3 * DROP_PERIOD_US)
    assert abs(w - 2000) <= 1, f'release pulse {w} us'
    await m.w(DROP_ARM, 0)
    assert (await m.r(DROP_ARM)) & 3 == 0, 'disarmed'
    await pulse(dut.DROP_PWM, 3 * DROP_PERIOD_US)
    w, _ = await pulse(dut.DROP_PWM, 3 * DROP_PERIOD_US)
    assert abs(w - 1000) <= 1, f'hold pulse after disarm {w} us'
    dut.SW.value = 0
    c.hit('board:pins:drop_release')


async def beacon(dut, m, c):
    await m.w(BEACON, 1)
    await Timer(1, 'us')
    assert int(dut.STROBE.value) == 1, 'strobe starts with a flash'
    assert await count_rises(dut.SIREN, 1_000_000) == 0, 'siren on with only the strobe'
    await m.w(BEACON, 2)
    await Timer(1, 'us')
    assert int(dut.STROBE.value) == 0
    n = await count_rises(dut.SIREN, 1_000_000)
    assert 8 <= n <= 11, f'siren: {n} cycles in 1 ms, want ~9.6 (960 Hz, timers 10x)'
    await m.w(BEACON, 0)
    await Timer(1, 'us')
    assert int(dut.SIREN.value) == 0 and int(dut.STROBE.value) == 0
    assert await count_rises(dut.SIREN, 200_000) == 0 and await count_rises(dut.STROBE, 200_000) == 0
    c.hit('board:pins:strobe')
    c.hit('board:pins:siren')


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--gen':
        gen(sys.argv[2])
    else:
        sys.exit('usage: test_board_pins.py --gen DIR')

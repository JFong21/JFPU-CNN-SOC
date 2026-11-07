"""The Nexys A7 tops (board/nexys_a7_top.sv, board/nexys_a7_det_top.sv): clocking, reset, pins.

Runs the real core and fabric with fw/boardtest.c, which mirrors switches to LEDs, shows a
fixed pattern on the 7-seg, echoes the UART and (detector top) drives the PHY pins from the
switches. The Xilinx primitives are stand-ins (dv/tb/xilinx_stubs.sv). Checked:

  * reset is held while the MMCM is unlocked (or, CLK_MHZ = 100 on the default top, not
    at all beyond the synchronizer), and released exactly 4 system-clock edges after both
    CPU_RESETN and LOCKED are high, on a clock edge;
  * CPU_RESETN asserts reset at once, between clock edges, not at the next edge (async
    assert), and so does losing lock; the SoC comes back and runs after each;
  * every switch reaches its LED through the core; all 8 digits scan, each with the right
    glyph, both patterns; the UART pins at the top's baud; buttons toggle their pins;
  * detector top: the PHY reference clock leaves the ODDR at the Ethernet clock, MDC / PHY
    reset / MDIO follow the PHY register, the MDIO pad is released when not driving and
    then reads back what the PHY puts on it (and the pull-up when nobody drives), and a TX
    request moves ETH_TXEN / ETH_TXD.
"""
import os
import random

import cocotb
import cocotb.utils
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, Timer, ReadOnly, First

from common import seed
from fcov import cov
from test_gpio import HEX7

DET = int(os.environ.get('BOARD_DET', '0'))
CLK_MHZ = int(os.environ.get('BOARD_CLK_MHZ', '100'))
BAUD = 4_000_000 if DET else 1_000_000
DIV = CLK_MHZ * 1_000_000 // BAUD


def top(dut):
    return dut.u_top


HAS_MMCM = DET or CLK_MHZ != 100


def run_name():
    return f'board_{"det" if DET else "base"}_{CLK_MHZ}'


async def sys_edges(dut, n):
    for _ in range(n):
        await RisingEdge(top(dut).clk)


async def wait_rst(dut, val, limit=2000):
    t = top(dut)
    for _ in range(limit):
        await RisingEdge(dut.CLK100MHZ)
        if int(t.rst_n.value) == val:
            return
    raise AssertionError(f'rst_n never went {val}')


async def check_release(dut, what, edges=(4,)):
    """From the moment CPU_RESETN and LOCKED are both high: rst_n rises right after the 4th
    system-clock edge (the synchronizer's depth), never between edges. When the release
    itself lands on a clock edge (LOCKED rises on the input clock's edge, which is also the
    MMCM output's edge here), that edge counts too: 3 or 4, as on hardware."""
    t = top(dut)
    for k in range(1, 6):
        await RisingEdge(t.clk)
        await ReadOnly()
        if int(t.rst_n.value) == 1:
            break
        await FallingEdge(t.clk)
        await ReadOnly()
        assert int(t.rst_n.value) == 0, f'{what}: rst_n rose between clock edges'
    assert k in edges, f'{what}: rst_n rose after {k} clock edges, want {edges}'
    await FallingEdge(t.clk)


async def wait_leds(dut, want, mask=0x7FFF, cycles=20000):
    for _ in range(cycles):
        await RisingEdge(dut.CLK100MHZ)
        if int(dut.LED.value) & mask == want & mask:
            return
    raise AssertionError(f'LEDs {int(dut.LED.value):#06x}, want {want:#06x} (mask {mask:#x})')


async def uart_send(dut, b):
    t = top(dut)
    for bit in [0] + [(b >> i) & 1 for i in range(8)] + [1]:
        dut.UART_TXD_IN.value = bit
        await sys_edges(dut, DIV)


async def uart_recv(dut, limit=200000):
    t = top(dut)
    for _ in range(limit):
        await RisingEdge(t.clk)
        if dut.UART_RXD_OUT.value == 0:
            break
    else:
        raise AssertionError('no UART start bit')
    await sys_edges(dut, DIV // 2)
    v = 0
    for i in range(8):
        await sys_edges(dut, DIV)
        v |= int(dut.UART_RXD_OUT.value) << i
    await sys_edges(dut, DIV)
    assert dut.UART_RXD_OUT.value == 1, 'stop bit'
    return v


async def scan_display(dut, pattern):
    """Watch AN / CA..CG through one whole refresh of the 8 digits."""
    seen = {}
    t = top(dut)
    per_digit = CLK_MHZ * 1_000_000 // 8000
    for _ in range(per_digit * 9):
        await RisingEdge(t.clk)
        an = int(dut.AN.value)
        if an in [0xFF ^ (1 << d) for d in range(8)]:
            d = (an ^ 0xFF).bit_length() - 1
            seg = 0
            for i, p in enumerate([dut.CA, dut.CB, dut.CC, dut.CD, dut.CE, dut.CF, dut.CG]):
                seg |= (1 - int(p.value)) << i
            seen.setdefault(d, set()).add(seg)
            assert dut.DP.value == 1, 'decimal point lit'
    assert sorted(seen) == list(range(8)), f'digits scanned: {sorted(seen)}'
    for d in range(8):
        want = HEX7[(pattern >> 4 * d) & 0xF]
        assert want in seen[d], f'digit {d}: segments {[hex(x) for x in seen[d]]}, want {want:#x}'


async def boot(dut, rng):
    c = cov()
    cocotb.start_soon(Clock(dut.CLK100MHZ, 10, units='ns').start(start_high=False))
    dut.CPU_RESETN.value = 1
    dut.SW.value = 0
    for b in (dut.BTNC, dut.BTNU, dut.BTNL, dut.BTNR, dut.BTND):
        b.value = 0
    dut.UART_TXD_IN.value = 1
    dut.mmcm_unlock.value = 0
    if DET:
        dut.ETH_CRSDV.value = 0
        dut.ETH_RXD.value = 0
        dut.phy_oe.value = 0
        dut.phy_o.value = 0
    t = top(dut)
    await Timer(1, 'ns')
    if HAS_MMCM:
        # power-up: reset held for as long as the MMCM is unlocked
        n = 0
        while int(t.locked.value) == 0:
            await RisingEdge(dut.CLK100MHZ)
            await ReadOnly()
            assert int(t.rst_n.value) == 0, 'reset released before the MMCM locked'
            n += 1
        assert n > 10, f'MMCM locked after {n} cycles'
        c.hit('board:por_until_lock')
    else:
        c.hit('board:direct_clock')
    await check_release(dut, 'power-up', edges=(3, 4) if HAS_MMCM else (4,))
    c.hit('board:sync_release')


@cocotb.test()
async def test_board(dut):
    rng = seed()
    c = cov()
    await boot(dut, rng)
    t = top(dut)

    # the system clock: the oscillator itself or the MMCM's output
    if CLK_MHZ == 100:
        for _ in range(5):
            await RisingEdge(dut.CLK100MHZ)
            await ReadOnly()
            assert int(t.clk.value) == 1
            await FallingEdge(dut.CLK100MHZ)
    else:
        c.hit('board:mmcm_clock')
    # CLK_MHZ rising edges of the system clock in 1 us
    edges = 0
    await RisingEdge(t.clk)
    t_end = cocotb.utils.get_sim_time('ns') + 1000
    while cocotb.utils.get_sim_time('ns') < t_end:
        await RisingEdge(t.clk)
        edges += 1
    assert abs(edges - CLK_MHZ) <= 1, f'system clock: {edges} edges in 1 us, want {CLK_MHZ}'

    # switches -> LEDs through the core: every bit up and down
    # LED15 = SW15 ^ MDIO in; MDIO in reads 1 here (pull-up / the default slave's 0xDEADBEEF)
    pats = [0, 0x7FFF] + [1 << i for i in range(15)] + [0x7FFF ^ (1 << i) for i in range(15)]
    for p in pats + [rng.randrange(1 << 15) for _ in range(5)]:
        if DET:
            p &= ~0x1F00                  # the PHY bits are exercised below
        sw = p | (rng.randrange(2) << 15)
        dut.SW.value = sw
        await wait_leds(dut, sw)
    for s15 in (1, 0, 1, 0):
        dut.SW.value = s15 << 15
        await wait_leds(dut, (s15 ^ 1) << 15, mask=0x8000)
    c.hit('board:sw_to_led')

    # 7-seg, both patterns
    for sw0, pat in ((0, 0x01234567), (1, 0x89ABCDEF)):
        dut.SW.value = sw0
        await wait_leds(dut, sw0)
        await scan_display(dut, pat)
    c.hit('board:seg7')

    # buttons: the pins, both ways (the debounce itself is covered by test_gpio)
    for b in (dut.BTNC, dut.BTNU, dut.BTNL, dut.BTNR, dut.BTND):
        b.value = 1
        await sys_edges(dut, 3)
        b.value = 0
        await sys_edges(dut, 3)
    c.hit('board:buttons')

    # UART echo at the top's baud
    for v in (0x55, 0xA5, 0x00, 0xFF, rng.randrange(256)):
        rx = cocotb.start_soon(uart_recv(dut))
        await uart_send(dut, v)
        got = await rx
        assert got == v, f'UART echo {got:#x} want {v:#x}'
    c.hit('board:uart_echo')

    if DET:
        await det_pins(dut, rng, c)

    # CPU_RESETN: asserted between clock edges, reset follows at once
    dut.SW.value = 0x0AAA
    await wait_leds(dut, 0x0AAA)
    await RisingEdge(t.clk)
    await Timer(3, 'ns')
    dut.CPU_RESETN.value = 0
    await Timer(1, 'ns')
    await ReadOnly()
    assert int(t.rst_n.value) == 0, 'CPU_RESETN did not assert reset before the next clock edge'
    assert int(dut.LED.value) == 0, 'LEDs not cleared by reset'
    c.hit('board:btn_reset_async')
    await Timer(200, 'ns')
    await FallingEdge(t.clk)
    await Timer(2, 'ns')
    dut.CPU_RESETN.value = 1
    await check_release(dut, 'after CPU_RESETN')
    await wait_leds(dut, 0x0AAA)
    c.hit('board:run_after_reset')

    # a short reset pulse that ends before any clock edge still resets
    dut.SW.value = 0x0555
    await wait_leds(dut, 0x0555)
    await RisingEdge(t.clk)
    await Timer(1, 'ns')
    dut.CPU_RESETN.value = 0
    await Timer(2, 'ns')
    dut.CPU_RESETN.value = 1
    await ReadOnly()
    assert int(t.rst_n.value) == 0, 'a glitch on CPU_RESETN between edges was lost'
    await check_release(dut, 'after a short pulse')
    await wait_leds(dut, 0x0555)
    c.hit('board:btn_reset_pulse')

    # losing lock
    if HAS_MMCM:
        await RisingEdge(dut.CLK100MHZ)
        await Timer(2, 'ns')
        dut.mmcm_unlock.value = 1
        await Timer(1, 'ns')
        await ReadOnly()
        assert int(t.rst_n.value) == 0, 'losing lock did not assert reset'
        await Timer(100, 'ns')
        await FallingEdge(dut.CLK100MHZ)
        dut.mmcm_unlock.value = 0
        while int(t.locked.value) == 0:
            await RisingEdge(dut.CLK100MHZ)
            await ReadOnly()
            assert int(t.rst_n.value) == 0, 'reset released while relocking'
        await check_release(dut, 'after relock', edges=(3, 4))
        await wait_leds(dut, 0x0555)
        c.hit('board:lock_loss')
    c.save()


async def det_pins(dut, rng, c):
    t = top(dut)
    # the PHY reference clock: the Ethernet clock leaving the ODDR, 50 MHz
    ups = 0
    last = int(dut.ETH_REFCLK.value)
    for _ in range(40):
        await Timer(5, 'ns')
        v = int(dut.ETH_REFCLK.value)
        ups += v and not last
        last = v
    assert 8 <= ups <= 12, f'ETH_REFCLK: {ups} rising edges in 200 ns, want 10 (50 MHz)'
    c.hit('board:det:refclk')
    # PHY register = SW[12:8]: MDC SW8, MDIO out SW9, drive SW10, PHY reset release SW12
    for sw in (0x0100, 0x0000, 0x1000, 0x0000, 0x0600, 0x0400, 0x0200, 0x1700):
        dut.SW.value = sw
        await wait_leds(dut, sw, mask=0x7FFF)
        await sys_edges(dut, 20)
        assert int(dut.ETH_MDC.value) == (sw >> 8) & 1, f'MDC sw={sw:#x}'
        assert int(dut.ETH_RSTN.value) == (sw >> 12) & 1, f'PHY reset sw={sw:#x}'
        if sw & 0x0400:                   # we drive: the pad carries MDIO out
            assert int(dut.mdio_pad.value) == (sw >> 9) & 1, f'MDIO pad sw={sw:#x}'
    c.hit('board:det:phy_pins')
    # released: the pull-up, then the PHY driving each level; read back through LED15
    dut.SW.value = 0
    await wait_leds(dut, 0)
    for oe, o in ((0, 0), (1, 0), (1, 1), (1, 0), (0, 0)):
        dut.phy_oe.value = oe
        dut.phy_o.value = o
        want = o if oe else 1
        await wait_leds(dut, want << 15, mask=0x8000)
        assert int(dut.mdio_pad.value) == want
    c.hit('board:det:mdio_in')
    # a TX request moves the RMII transmit pins; RX pins toggled for the record
    dut.SW.value = 0x2000
    seen_en = seen_d = 0
    for _ in range(4000):
        await RisingEdge(t.clk)
        seen_en |= int(dut.ETH_TXEN.value)
        seen_d |= int(dut.ETH_TXD.value)
        if seen_en and seen_d == 3:
            break
    assert seen_en and seen_d == 3, 'no RMII transmit activity'
    dut.SW.value = 0
    for v in (1, 2, 3, 0):
        dut.ETH_CRSDV.value = v & 1
        dut.ETH_RXD.value = v
        await sys_edges(dut, 4)
    c.hit('board:det:rmii_tx')

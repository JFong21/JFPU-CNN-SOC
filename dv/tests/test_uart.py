"""UART: random bytes both ways at the bit level, FIFO full, overrun, framing glitches."""
import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, ClockCycles

from common import start_clock, seed

DIV = 32
BASE = 0x17000000


async def bus(dut, adr, we=0, data=0):
    dut.stb.value = 1
    dut.we.value = we
    dut.adr.value = adr
    dut.dat_w.value = data
    dut.sel.value = 0xF
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.stb.value = 0
    assert dut.ack.value == 1
    return dut.dat_r.value.integer


async def send_line(dut, byte, div=DIV, stop=1):
    for bit in [0] + [(byte >> i) & 1 for i in range(8)] + [stop]:
        dut.rxd.value = bit
        await ClockCycles(dut.clk, div)
    dut.rxd.value = 1


async def recv_line(dut, div=DIV):
    while dut.txd.value == 1:
        await RisingEdge(dut.clk)
    await ClockCycles(dut.clk, div // 2)
    assert dut.txd.value == 0
    v = 0
    for i in range(8):
        await ClockCycles(dut.clk, div)
        v |= dut.txd.value.integer << i
    await ClockCycles(dut.clk, div)
    assert dut.txd.value == 1, 'stop bit'
    return v


@cocotb.test()
async def test_rx_tx(dut):
    rng = seed()
    dut.rxd.value = 1
    dut.stb.value = 0
    await start_clock(dut)
    # receive: a burst bigger than nothing, smaller than the FIFO, read back in order
    data = [rng.randrange(256) for _ in range(40)]
    for b in data:
        await send_line(dut, b, div=DIV + rng.choice([-1, 0, 1]))   # +-3% baud error
    got = []
    while (await bus(dut, BASE + 4)) & 1:
        got.append(await bus(dut, BASE))
    assert got == data
    assert (await bus(dut, BASE)) == 0                              # empty FIFO reads 0
    # a short low glitch is not a start bit
    dut.rxd.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rxd.value = 1
    await ClockCycles(dut.clk, 3 * DIV)
    assert (await bus(dut, BASE + 4)) & 1 == 0
    # a bad stop bit drops the byte
    await send_line(dut, 0x55, stop=0)
    await ClockCycles(dut.clk, 2 * DIV)
    assert (await bus(dut, BASE + 4)) & 1 == 0
    # transmit: queue a burst, check the line
    out = [rng.randrange(256) for _ in range(20)]
    seen = []

    async def listener():
        for _ in out:
            seen.append(await recv_line(dut))
    rx = cocotb.start_soon(listener())
    for b in out:
        await bus(dut, BASE, 1, b)
    await rx
    assert seen == out
    await ClockCycles(dut.clk, 2 * DIV)
    assert (await bus(dut, BASE + 4)) & 8, 'TX_IDLE'


@cocotb.test()
async def test_full_and_overrun(dut):
    dut.rxd.value = 1
    dut.stb.value = 0
    await start_clock(dut)
    for b in range(65):
        await send_line(dut, b)
    st = await bus(dut, BASE + 4)
    assert st & 4, 'RX_OVERRUN after 65 bytes into a 64-byte FIFO'
    got = []
    while (await bus(dut, BASE + 4)) & 1:
        got.append(await bus(dut, BASE))
    assert got == list(range(64))
    await bus(dut, BASE + 4, 1, 4)
    assert (await bus(dut, BASE + 4)) & 4 == 0
    # TX FIFO fills and reports TX_FULL
    for b in range(70):
        await bus(dut, BASE, 1, b)
    assert (await bus(dut, BASE + 4)) & 2

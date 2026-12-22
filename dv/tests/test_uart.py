"""UART against a cycle-level model of its FIFOs and a bit-level serial agent.

  test_random      constrained-random traffic both ways at once: RX frames with random
                   bytes, baud error, gaps (none, short, long), glitches, framing errors
                   and breaks; random bus reads and writes of DATA / STATUS on any
                   alias of the 256-byte window, with any sel. Every bus read is
                   checked against the model, every received byte against what the
                   agent sent, every transmitted frame against what was queued.
  test_overrun     fill the RX FIFO past full, overrun stays until a write of 1 to
                   bit 2, a 0 there leaves it, data after it is clean
  test_tx_full     fill the TX FIFO, writes past full are dropped, sel[0]=0 writes
                   are ignored, TX_IDLE at the end
  test_irq         IRQ_EN: its reset value (RX on), the RX interrupt up with a byte and down
                   on the very edge that pops the last one, the TX interrupt up while the
                   FIFO holds at most DEPTH/2 and down on the write that makes it DEPTH/2 + 1,
                   both off by an IRQ_EN write on that write's edge, sel[0] = 0 ignored

The model also predicts irq every cycle (test_random writes IRQ_EN at random), so the
interrupt line is checked to drop on the same edge as the access that acknowledges it, which
the core needs (ip/riscv-core/docs/interrupts.md).

dv/Makefile builds it with DIV=32 and the default FIFO_DEPTH=64. The model watches
two internal strobes, rx_push (a byte left the deserializer) and tx_pop (the
serializer took a byte), to time FIFO occupancy; it never reads the FIFOs.
"""
import collections

import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, ClockCycles

from cocotb.utils import get_sim_time

from common import start_clock, seed
from fcov import cov

DIV = 32
DEPTH = 64
IE_RESET = 1                              # IRQ_EN_RESET's default: the console's RX interrupt
BASE = 0x17000000


class UartEnv:
    def __init__(self, dut, rng):
        self.dut, self.rng, self.c = dut, rng, cov()
        self.rxq = collections.deque()      # model RX FIFO
        self.txq = collections.deque()      # model TX FIFO (queued, not yet taken)
        self.tx_expect = collections.deque()  # bytes the line must show, in order
        self.overrun = False
        self.irq_en = IE_RESET
        self.irq_was = 0
        self.past_half = 0
        self.sent = collections.deque()     # good frames the agent sent, in order
        self.dropped = 0
        self.errors = []
        self.req = None
        self.rx_active = False
        self.tx_line_busy = False
        self.tx_frames = 0
        self.rx_frames = 0
        dut.rxd.value = 1
        dut.stb.value = 0
        dut.we.value = 0
        dut.sel.value = 0xF
        cocotb.start_soon(self._model())
        cocotb.start_soon(self._tx_monitor())

    def err(self, m):
        if len(self.errors) < 10:
            self.errors.append(m)

    # ---------------------------------------------------------------- model
    async def _model(self):
        d = self.dut
        while True:
            await FallingEdge(d.clk)
            # the interrupt the last edge left: the model's state after it
            want = (self.irq_en & 1 and bool(self.rxq)) or (self.irq_en & 2 and len(self.txq) <= DEPTH // 2)
            got = int(d.irq.value)
            if got != int(bool(want)):
                self.err(f'irq {got}, want {int(bool(want))} (IRQ_EN {self.irq_en}, rx {len(self.rxq)}, tx {len(self.txq)})')
            if got and self.irq_en & 1 and self.rxq:
                self.c.hit('uart:irq:rx')
            if got and self.irq_en & 2 and len(self.txq) <= DEPTH // 2:
                self.c.hit('uart:irq:tx')
            self.irq_was = got
            # what the coming edge takes
            push = int(d.rx_push.value)
            byte = int(d.rx_byte.value) if push else 0
            pop_tx = int(d.tx_pop.value)
            await RisingEdge(d.clk)
            r, self.req = self.req, None
            rx_len, tx_len = len(self.rxq), len(self.txq)
            if r:
                adr, we, data, sel = r
                off = adr >> 2 & 3
                if not we and off == 0 and rx_len:
                    self.rxq.popleft()
                    if rx_len == 1 and self.irq_en == 1 and not push:
                        self.c.hit('uart:irq:rx_pop_last')       # the line must fall on this edge
                if we and off >= 2 and sel & 1:
                    if self.irq_was and not data & 3:
                        self.c.hit('uart:irq:en_off')
                    self.irq_en = data & 3
                if we and off == 0 and sel & 1 and tx_len == DEPTH // 2 and self.irq_en == 2 and not pop_tx:
                    self.c.hit('uart:irq:tx_past_half')     # the monitor checks irq fell on it
                    self.past_half += 1
                if we and off == 0 and sel & 1 and tx_len < DEPTH:
                    self.txq.append(data & 0xFF)
                    self.tx_expect.append(data & 0xFF)
                if we and off == 1 and sel & 1 and data & 4:
                    self.overrun = False
            if push:
                if not self.sent:
                    self.err(f'received {byte:#x} that was never sent')
                else:
                    want = self.sent.popleft()
                    if byte != want:
                        self.err(f'received {byte:#x}, sent {want:#x}')
                if rx_len == DEPTH:
                    self.overrun = True
                    self.dropped += 1
                    self.c.hit('uart:rx:overrun_set')
                else:
                    self.rxq.append(byte)
                    if rx_len + 1 == DEPTH:
                        self.c.hit('uart:rx:fifo_full')
            if pop_tx:
                if not self.txq:
                    self.err('serializer popped an empty FIFO')
                else:
                    self.txq.popleft()

    def expect_read(self, adr):
        """The value a read taken at the coming edge returns (pre-edge state)."""
        if adr >> 2 & 2:
            return self.irq_en
        if adr >> 2 & 1:
            idle = not self.txq and not int(self.dut.tx_busy.value)
            return (idle << 3) | (self.overrun << 2) | ((len(self.txq) == DEPTH) << 1) \
                | int(bool(self.rxq))
        return self.rxq[0] if self.rxq else 0

    async def xfer(self, off, we, data=0, sel=0xF):
        d = self.dut
        await FallingEdge(d.clk)
        adr = BASE | self.rng.randrange(0, 0x100, 16) | off
        d.adr.value = adr
        d.we.value = we
        d.dat_w.value = data
        d.sel.value = sel
        d.stb.value = 1
        exp = self.expect_read(adr)
        self.req = (adr, we, data, sel)
        await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.stb.value = 0
        if not d.ack.value == 1:
            self.err(f'no ack at {adr:#x}')
        got = d.dat_r.value.integer
        if not we:
            if got != exp:
                self.err(f'read {adr:#x}: got {got:#x} want {exp:#x}')
            if off == 4:
                self.c.hit(f'uart:status:{got:x}')
                if got & 8:
                    self.c.hit('uart:tx:idle')
                if got & 2:
                    self.c.hit('uart:tx:full')
            elif not exp and got == 0:
                self.c.hit('uart:rx:read_empty')
            if adr & 0xF0:
                self.c.hit('uart:rx:unmapped_read')
        return got

    async def read_status(self):
        return await self.xfer(4, 0)

    async def read_data(self):
        return await self.xfer(0, 0)

    async def write_data(self, b, sel=0xF):
        if sel & 1 and len(self.txq) == DEPTH:
            self.c.hit('uart:tx:drop')
        if not sel & 1:
            self.c.hit('uart:tx:sel0_ignored')
        await self.xfer(0, 1, b, sel)

    # ---------------------------------------------------------------- serial agent
    async def send(self, byte, div=DIV, kind='good'):
        """One frame on rxd. kind: good | framing (stop bit 0) | glitch | break."""
        d = self.dut
        self.rx_active = True
        if self.tx_line_busy:
            self.c.hit('uart:txrx:concurrent')
        if kind == 'glitch':
            d.rxd.value = 0
            await ClockCycles(d.clk, self.rng.randrange(1, DIV // 2 - 4))
            d.rxd.value = 1
            await ClockCycles(d.clk, DIV)
            self.c.hit('uart:rx:glitch')
        elif kind == 'break':
            d.rxd.value = 0
            await ClockCycles(d.clk, DIV * self.rng.randrange(11, 25))
            d.rxd.value = 1
            await ClockCycles(d.clk, DIV)
            self.c.hit('uart:rx:break')
        else:
            stop = 0 if kind == 'framing' else 1
            if stop:
                self.sent.append(byte)
                self.c.hit('uart:rx:' + ('zero' if byte == 0 else 'ff' if byte == 0xFF else 'other'))
                self.c.hit('uart:rx:' + {DIV: 'nominal', DIV - 1: 'fast', DIV + 1: 'slow'}[div])
            else:
                self.c.hit('uart:rx:framing')
            for bit in [0] + [(byte >> i) & 1 for i in range(8)] + [stop]:
                d.rxd.value = bit
                await ClockCycles(d.clk, div)
            d.rxd.value = 1
            if not stop:
                await ClockCycles(d.clk, 2 * DIV)       # the receiver waits for idle
        self.rx_active = False
        self.rx_frames += 1

    async def _tx_monitor(self):
        d = self.dut
        last_end = None
        while True:
            while d.txd.value == 1:
                await RisingEdge(d.clk)
            start = get_sim_time('ns')
            self.tx_line_busy = True
            if self.rx_active:
                self.c.hit('uart:txrx:concurrent')
            if last_end is not None and start - last_end <= 10 * 5:
                self.c.hit('uart:tx:back_to_back')
            await ClockCycles(d.clk, DIV // 2)
            if d.txd.value != 0:
                self.err('TX start bit too short')
            v = 0
            for i in range(8):
                await ClockCycles(d.clk, DIV)
                v |= d.txd.value.integer << i
            await ClockCycles(d.clk, DIV)
            if d.txd.value != 1:
                self.err('TX stop bit')
            if not self.tx_expect:
                self.err(f'TX sent {v:#x} that was never queued')
            else:
                w = self.tx_expect.popleft()
                if v != w:
                    self.err(f'TX sent {v:#x}, queued {w:#x}')
            self.tx_frames += 1
            await ClockCycles(d.clk, DIV // 2 - 1)    # to the end of the stop bit
            last_end = get_sim_time('ns')
            self.tx_line_busy = False

    def check(self):
        assert not self.errors, self.errors


async def rx_traffic(env, n):
    rng = env.rng
    for _ in range(n):
        kind = rng.choices(['good', 'framing', 'glitch', 'break'], [20, 2, 2, 1])[0]
        div = rng.choice([DIV, DIV, DIV - 1, DIV + 1])
        b = rng.choice([0, 0xFF, rng.randrange(256)])
        await env.send(b, div, kind)
        gap = rng.choice([0, 0, rng.randrange(1, DIV), rng.randrange(DIV, 20 * DIV)])
        if gap == 0 and kind == 'good':
            env.c.hit('uart:rx:back_to_back')
        if gap:
            await ClockCycles(env.dut.clk, gap)


async def bus_traffic(env, rx_task, tx_budget):
    rng = env.rng
    while not rx_task.done() or env.rxq:
        r = rng.random()
        if r < 0.45:
            await env.read_status()
        elif r < 0.75:
            await env.read_data()
        elif r < 0.9 and tx_budget > 0:
            n = rng.choice([1, 1, 1, 1, DEPTH + 4])      # sometimes a burst that fills the FIFO
            for _ in range(min(n, tx_budget)):
                tx_budget -= 1
                await env.write_data(rng.randrange(256), rng.choice([0xF, 0xF, 0x1, 0xE, 0x3]))
        elif r < 0.93:
            await env.xfer(4, 1, rng.choice([0, 4, 0xFF]), rng.choice([0xF, 0xE]))
        elif r < 0.95:                                   # the interrupt enables, written and read back
            off = rng.choice([8, 12])
            await env.xfer(off, 1, rng.randrange(4) | rng.choice([0, 0xFC]), rng.choice([0xF, 0xF, 0xE]))
            await env.xfer(off ^ 4, 0)
        elif r < 0.99:
            await ClockCycles(env.dut.clk, rng.randrange(1, 4 * DIV))
        else:
            await ClockCycles(env.dut.clk, 80 * 10 * DIV)     # stop reading: the FIFO overruns


@cocotb.test()
async def test_random(dut):
    rng = seed()
    await start_clock(dut)
    env = UartEnv(dut, rng)
    rx = cocotb.start_soon(rx_traffic(env, 400))
    await bus_traffic(env, rx, 600)
    await ClockCycles(dut.clk, 12 * DIV * (len(env.tx_expect) + 2))
    env.check()
    assert not env.sent, f'{len(env.sent)} sent frames never arrived'
    assert not env.tx_expect, f'{len(env.tx_expect)} queued bytes never left'
    env.c.save()


@cocotb.test()
async def test_overrun(dut):
    rng = seed()
    await start_clock(dut)
    env = UartEnv(dut, rng)
    for i in range(DEPTH + 3):
        await env.send(i & 0xFF)
    await ClockCycles(dut.clk, 4)
    st = await env.read_status()
    assert st & 5 == 5, f'STATUS {st:#x} after {DEPTH + 3} bytes into a {DEPTH}-byte FIFO'
    assert env.dropped == 3
    # overrun with data waiting, against TX busy and TX full
    await env.write_data(0x33)
    await ClockCycles(dut.clk, 4)
    assert await env.read_status() == 0x5
    for b in range(DEPTH + 1):
        await env.write_data(b)
    assert await env.read_status() == 0x7
    await ClockCycles(dut.clk, 11 * DIV * (DEPTH + 3))
    await env.xfer(4, 1, 0)                          # a 0 in bit 2 keeps it
    assert (await env.read_status()) & 4
    env.c.hit('uart:rx:overrun_keep')
    await env.xfer(4, 1, 4, 0xE)                     # sel[0] off: no clear either
    assert (await env.read_status()) & 4
    got = [await env.read_data() for _ in range(DEPTH)]
    assert got == list(range(DEPTH))
    # overrun with the RX FIFO empty, against each TX state: idle, busy, full
    assert await env.read_status() == 0xC
    await env.write_data(0x5A)
    await ClockCycles(dut.clk, 4)
    assert await env.read_status() == 0x4
    for b in range(DEPTH + 1):
        await env.write_data(b)
    assert await env.read_status() == 0x6
    await ClockCycles(dut.clk, 11 * DIV * (DEPTH + 3))
    await env.xfer(4, 1, 4)
    assert (await env.read_status()) & 4 == 0
    env.c.hit('uart:rx:overrun_clear')
    await env.send(0xA5)
    await ClockCycles(dut.clk, 4)
    assert await env.read_data() == 0xA5
    env.c.hit('uart:rx:data_after_overrun')
    env.check()
    env.c.save()


@cocotb.test()
async def test_tx_full(dut):
    rng = seed()
    await start_clock(dut)
    env = UartEnv(dut, rng)
    await env.write_data(0x11, 0xE)                   # sel[0] = 0: nothing queued
    for b in range(DEPTH + 6):
        await env.write_data(b)
    st = await env.read_status()
    assert st & 2, 'TX_FULL'
    await ClockCycles(dut.clk, 11 * DIV * (DEPTH + 3))
    st = await env.read_status()
    assert st & 8, 'TX_IDLE'
    env.check()
    assert not env.tx_expect
    env.c.save()


@cocotb.test()
async def test_irq(dut):
    rng = seed()
    await start_clock(dut)
    env = UartEnv(dut, rng)
    assert await env.xfer(8, 0) == IE_RESET
    assert dut.irq.value == 0, 'irq with nothing received'
    await env.send(0x41)
    await ClockCycles(dut.clk, 2)
    assert dut.irq.value == 1, 'RX interrupt'
    await env.send(0x42)
    assert await env.read_data() == 0x41
    assert dut.irq.value == 1, 'a byte still waits'
    assert await env.read_data() == 0x42
    assert dut.irq.value == 0, 'not down on the edge that popped the last byte'
    # sel[0] = 0 leaves IRQ_EN; RX off: a byte waits, no interrupt
    await env.xfer(8, 1, 0, 0xE)
    assert await env.xfer(12, 0) == IE_RESET
    await env.xfer(12, 1, 0)
    await env.send(0x43)
    await ClockCycles(dut.clk, 2)
    assert dut.irq.value == 0 and (await env.read_status()) & 1
    await env.xfer(8, 1, 1)
    assert dut.irq.value == 1, 'RX on with a byte waiting'
    await env.xfer(8, 1, 0)
    assert dut.irq.value == 0, 'not down on the IRQ_EN write'
    env.c.hit('uart:irq:en_off')
    await env.read_data()
    # TX: up while the FIFO holds at most DEPTH/2
    await env.xfer(8, 1, 2)
    assert dut.irq.value == 1, 'TX interrupt, FIFO empty'
    for b in range(DEPTH // 2 + 2):                    # the shifter takes the first at once
        await env.write_data(b)
    # the write that took the FIFO from DEPTH/2 to DEPTH/2 + 1 happened (the model's per-cycle
    # check saw irq fall on its edge), and the FIFO is past half now: irq is low
    assert env.past_half == 1 and len(env.txq) > DEPTH // 2 and dut.irq.value == 0, (env.past_half, len(env.txq))
    for _ in range(DEPTH):                               # back up as the line drains it
        if dut.irq.value == 1:
            break
        await ClockCycles(dut.clk, DIV)
    assert dut.irq.value == 1 and len(env.txq) <= DEPTH // 2
    await env.xfer(8, 1, 0)
    await ClockCycles(dut.clk, 11 * DIV * (DEPTH // 2 + 3))
    env.check()
    assert not env.tx_expect
    env.c.save()

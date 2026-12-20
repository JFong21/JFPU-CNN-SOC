"""soc_fabric in the detector build (BIG=1), driven by a Wishbone master with no CPU.

What this adds over test_fabric (the default build):
  * the BIG address map at the bus level: every window's first and last word and the hole
    above it, so a window that is too small (or too big) for its memory shows;
  * the "read twice" memories (act buffers, weight buffer, bias RAM, the frame / RX / TX RAMs
    in video_eth). In this build their bus reads come one access late. The model below is
    the contract firmware relies on: a read returns the word the previous access to that
    same memory addressed (read or write; a write latches the word as it was before the
    write, the RAMs being read-first). It must hold however the reads are spaced: back to
    back, with idle cycles in between while the master's address lines show something else
    (Wishbone leaves them undefined without stb), or with accesses to other slaves between;
  * the registers that are *not* late in this build (CSRs, GPIO, UART, video_eth's own
    registers) answering at once, and none of them disturbing a memory's pending word.
"""
import collections
import os

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, Timer

from common import seed
from fcov import cov, SLAVES_BIG as SLAVES, WIN_BITS_BIG, bus_target

FRAME_BYTES = 57600
DEFAULT = 0xDEADBEEF
LATE = ['act0', 'act1', 'wbuf', 'bias', 'video']

COLS = int(os.environ.get('COLS') or 8)          # must match the -GCOLS the model was built with
WBUF_BASE = 0x14000000
WBUF_BYTES = 32768 * 8 // COLS * (1 << (COLS - 1).bit_length())   # WB_DEPTH words, 2^EB bytes apart
# (memory, base, bytes, writable)
REGIONS = [
    ('act0', 0x12000000, 1 << 16, True),
    ('act1', 0x13000000, 1 << 16, True),
    ('wbuf', 0x14000000, WBUF_BYTES, True),
    ('bias', 0x16000000, 1 << 11, True),
    ('video', 0x15000000, FRAME_BYTES, True),      # frame RAM
    ('video', 0x150A0000, 1 << 11, False),         # RX RAM: only the MAC writes it
    ('video', 0x150C0000, 1 << 11, True),          # TX RAM
]
# plain registers that read back what was written (address, writable bits)
PLAIN = [
    ('csr', 0x1100001C, 0xFFFFFFFF),    # W_BASE (the register keeps all 32 bits; the
    ('csr', 0x11000020, 0xFFFFFFFF),    # B_BASE  engine uses the low 15 / 9)
    ('csr', 0x11000024, 0xFFFFFFFF),    # REQ_M
    ('gpio', 0x10000000, 0xFFFFFFFF),   # LEDS (reads back all 32 bits)
    ('gpio', 0x10000018, 0xFFFFFFFF),   # SCRATCH
]


class Model:
    """Memory contents and each memory's pending (one-access-late) word."""

    def __init__(self):
        self.mem = {}                    # word address -> value, only for words written
        self.pending = {m: None for m in LATE}   # None: not known (never-written word)
        self.plain = {}

    @staticmethod
    def region(adr):
        for m, base, n, wr in REGIONS:
            if base <= adr < base + n:
                return m, wr
        return None, False

    def access(self, adr, we, dat, sel):
        """Returns the expected read data (None: don't check)."""
        if WBUF_BASE + WBUF_BYTES <= adr < WBUF_BASE + (1 << WIN_BITS_BIG[4]):
            adr -= WBUF_BYTES * ((adr - WBUF_BASE) // WBUF_BYTES)   # the window is bigger than the RAM: aliases
        m, wr = self.region(adr)
        if m is not None:
            got = self.pending[m]
            w = adr & ~3
            self.pending[m] = self.mem.get(w)
            if we and wr:
                if sel == 0xF:
                    self.mem[w] = dat
                elif w in self.mem:
                    v = self.mem[w]
                    for b in range(4):
                        if sel >> b & 1:
                            v = (v & ~(0xFF << 8 * b)) | (dat & (0xFF << 8 * b))
                    self.mem[w] = v
                # a partial write to a never-written word leaves it unknown
            return None if we else got
        for s, a, bits in PLAIN:
            if adr == a:
                if we and sel == 0xF:
                    self.plain[a] = dat & bits
                return None if we else self.plain.get(a)
        tgt, _ = bus_target(adr, big=True)
        if tgt == 'default':
            return None if we else DEFAULT
        return None


def rand_region_adr(rng, writable=None):
    regs = [r for r in REGIONS if writable is None or r[3] == writable]
    m, base, n, wr = rng.choice(regs)
    off = rng.choice([0, n - 4, rng.randrange(0, n, 4)])
    return base + off


def junk_adr(rng):
    """Anything at all: what the core's MEM stage might show between its strobes."""
    return 0x10000000 | rng.randrange(1 << 28) & ~3 if rng.random() < 0.8 else rng.randrange(1 << 32) & ~3


class Master:
    def __init__(self, dut, rng):
        self.dut, self.rng = dut, rng
        self.model = Model()
        self.pending = None              # (adr, we, expected) of this cycle's request
        self.c = cov()
        self.reads = 0
        self.hist = collections.deque(maxlen=10)

    def _check(self):
        d = self.dut
        if self.pending is None:
            assert d.ack.value == 0, 'ack without a request'
            return None
        assert d.ack.value == 1, f'no next-cycle ack for {self.pending[0]:#x}'
        adr, we, want = self.pending
        got = d.dat_r.value.integer
        if want is not None:
            assert got == want, (f'read {adr:#010x}: got {got:#010x} want {want:#010x}; last requests: '
                                 + ', '.join(self.hist))
            self.reads += 1
        return got

    async def cycle(self, adr=None, we=0, dat=0, sel=0xF, stb=True):
        """One bus cycle: a request (stb) or an idle cycle with junk on the lines. Inputs
        change on the falling edge; the slave samples them on the rising edge and its ack
        and read data are checked on the next falling edge. Returns the data acked."""
        d, rng = self.dut, self.rng
        if stb:
            d.cyc.value = 1
            d.stb.value = 1
            d.adr.value = adr
            d.we.value = we
            d.dat_w.value = dat
            d.sel.value = sel
        else:
            d.cyc.value = rng.randrange(2)
            d.stb.value = 0
            d.adr.value = junk_adr(rng)
            d.we.value = rng.randrange(2)
            d.dat_w.value = rng.randrange(1 << 32)
            d.sel.value = rng.randrange(16)
        self.pending = (adr, we, self.model.access(adr, we, dat, sel)) if stb else None
        self.hist.append(f'{"W" if we else "R"} {adr:#x}={dat:#x}/{sel:x}' if stb else '-')
        await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        return self._check()

    async def flush(self):
        return await self.cycle(stb=False)

    async def write(self, adr, dat, sel=0xF):
        await self.cycle(adr, 1, dat, sel)
        await self.flush()

    async def read(self, adr, sel=0xF):
        got = await self.cycle(adr, 0, 0, sel)
        await self.flush()
        return got


async def setup(dut):
    rng = seed()
    cocotb.start_soon(Clock(dut.clk, 10, units='ns').start())
    cocotb.start_soon(Clock(dut.eth_clk, 20, units='ns').start())
    dut.rst_n.value = 0
    dut.cyc.value = 0
    dut.stb.value = 0
    dut.we.value = 0
    dut.adr.value = 0
    dut.dat_w.value = 0
    dut.sel.value = 0xF
    dut.sw.value = 0
    dut.btn.value = 0
    dut.uart_rxd.value = 1
    dut.rmii_crs_dv.value = 0
    dut.rmii_rxd.value = 0
    dut.mdio_i.value = 1
    for _ in range(4):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await FallingEdge(dut.clk)
    return rng, Master(dut, rng)


@cocotb.test()
async def test_read_twice(dut):
    """The firmware pattern (rd32: read, read again) under every spacing, after a write,
    and across other slaves, on every late memory."""
    rng, m = await setup(dut)
    c = m.c
    for name, base, n, wr in REGIONS:
        if not wr:
            continue
        for _ in range(40):
            a = base + rng.randrange(0, n, 4)
            v = rng.randrange(1 << 32)
            await m.write(a, v)
            b = a
            while b == a:
                b = base + rng.randrange(0, n, 4)
            await m.write(b, rng.randrange(1 << 32))
            how = rng.choice(['b2b', 'gap', 'other', 'after_write'])
            if how == 'b2b':                  # lw; lw - the second strobe the very next cycle
                await m.cycle(a, 0)
                got = await m.cycle(a, 0)
                await m.flush()
            elif how == 'gap':                # instructions between: junk on adr, no stb
                await m.cycle(a, 0)
                for _ in range(rng.randrange(1, 5)):
                    await m.flush()
                got = await m.cycle(a, 0)
                await m.flush()
            elif how == 'other':              # another slave in between
                await m.cycle(a, 0)
                for _ in range(rng.randrange(1, 4)):
                    o = rng.choice(PLAIN)[1] if rng.random() < 0.5 else 0x17000004
                    await m.cycle(o, 0)
                    if rng.random() < 0.5:
                        await m.flush()
                got = await m.cycle(a, 0)
                await m.flush()
            else:                             # write b, then read a: the first read returns b's old word
                await m.cycle(b, 1, rng.randrange(1 << 32))
                await m.cycle(a, 0)
                got = await m.cycle(a, 0)
                await m.flush()
            assert got == v, f'{name} {how}: read twice {a:#x} gave {got:#x}, wrote {v:#x}'
            c.hit(f'big:{name}:{how}')
        # byte-lane writes, then the read-twice of the merged word
        for _ in range(10):
            a = base + rng.randrange(0, n, 4)
            await m.write(a, rng.randrange(1 << 32))
            for _ in range(rng.randrange(1, 4)):
                await m.write(a, rng.randrange(1 << 32), sel=rng.randrange(1, 16))
            await m.read(a)
            await m.read(a, sel=rng.choice([1, 2, 4, 8, 3, 12]))   # lbu/lhu: same word comes back
            c.hit(f'big:{name}:byte_write')
    # the RX RAM is read-only from the bus; reads still go through the same late path
    a = 0x150A0000
    await m.write(0x15000000, 0x11223344)
    await m.read(0x15000000)
    await m.read(a)                         # returns the frame word (same output register)
    c.hit('big:video:rx_ram')
    c.save()


@cocotb.test()
async def test_not_late(dut):
    """CSRs, GPIO, UART and video_eth's registers answer the same read, in this build too,
    and leave every memory's pending word alone."""
    rng, m = await setup(dut)
    c = m.c
    for name in LATE:
        a = rand_region_adr(rng, writable=True) if name != 'video' else 0x15000040
        while Model.region(a)[0] != name:
            a = rand_region_adr(rng, writable=True)
        v = rng.randrange(1 << 32)
        await m.write(a, v)
        await m.read(a)                     # pending is now a's word
        for s, ra, bits in PLAIN:
            x = rng.randrange(1 << 32)
            await m.write(ra, x)
            assert await m.read(ra) == x & bits, f'{s} {ra:#x} not immediate'
            c.hit(f'big:imm:{s}')
        st = await m.read(0x17000004)       # UART STATUS: idle, nothing received
        assert st == 0x8, f'UART STATUS {st:#x}'
        c.hit('big:imm:uart')
        st = await m.read(0x15080010)       # video PHY register
        await m.write(0x15080010, 0x15)
        assert await m.read(0x15080010) == 0x15 | 0x8, 'video PHY register not immediate'
        await m.write(0x15080010, 0)
        c.hit('big:imm:video_regs')
        await m.read(0x10000004)            # CYCLES
        got = await m.read(a)               # still the word read before all that
        assert got == v, f'{name}: pending word lost across register traffic: {got:#x} want {v:#x}'
        c.hit(f'big:{name}:survives_regs')
    c.save()


@cocotb.test()
async def test_map(dut):
    """Every BIG window: first and last word, the hole above, the empty slots; and random
    traffic with the model checking every read."""
    rng, m = await setup(dut)
    c = m.c
    # the late memories: write a marker at the first and last word, read each one twice
    for name, base, n, wr in REGIONS:
        if not wr:
            continue
        for off in (0, n - 4):
            v = rng.randrange(1 << 32)
            await m.write(base + off, v)
            await m.read(base + off)
            assert await m.read(base + off) == v
    # every slot: first, last, and just above the window
    prev = None
    for slot in range(16):
        base = 0x10000000 | slot << 24
        if slot < len(SLAVES):
            top = 1 << WIN_BITS_BIG[slot]
            for off in (0, top - 4, top, top + 4 * rng.randrange(1 << 10), (1 << 24) - 4):
                if off >= 1 << 24:
                    continue
                got = await m.read(base + off)
                tgt, pos = bus_target(base + off, big=True)
                if tgt == 'default':
                    assert got == DEFAULT, f'{base + off:#x} should be unmapped, read {got:#x}'
                    c.hit(f'big:map:{SLAVES[slot]}:hole')
                else:
                    c.hit(f'big:map:{SLAVES[slot]}:{pos or "mid"}')
        else:
            assert await m.read(base + 4 * rng.randrange(1 << 22)) == DEFAULT
            c.hit('big:map:empty_slot')
    # random traffic, every read checked against the model
    for _ in range(6000):
        r = rng.random()
        if r < 0.55:
            a = rand_region_adr(rng)
        elif r < 0.75:
            a = rng.choice(PLAIN)[1]
        elif r < 0.85:
            a = 0x17000004
        else:
            slot = rng.randrange(16)
            a = 0x10000000 | slot << 24 | (rng.randrange(1 << 24) & ~3)
            if bus_target(a, big=True)[0] not in ('default',):
                a = 0x18000000 | (a & 0xFFFFFC)
        we = rng.random() < 0.4
        if a == 0x17000004 or a == 0x10000004:
            we = False
        sel = 0xF if rng.random() < 0.8 else rng.randrange(1, 16)
        if Model.region(a)[0] is None:
            sel = 0xF
        await m.cycle(a, int(we), rng.randrange(1 << 32), sel)
        if rng.random() < 0.5:
            await m.flush()
    await m.flush()
    # the RMII receive pins: preamble dibits with no SFD (no frame starts, so no RAM write)
    for v in (1, 2, 1, 3, 0):
        dut.rmii_crs_dv.value = int(v != 0)
        dut.rmii_rxd.value = v
        for _ in range(4):
            await RisingEdge(dut.eth_clk)
    assert m.reads > 2000, f'only {m.reads} reads were checked'
    c.hit('big:random')
    c.save()

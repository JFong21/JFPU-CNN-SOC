"""GPIO / 7-seg / cycle counter / sim hooks against a cycle-level Python model.

  test_registers   constrained-random reads and writes over the whole 4 KB window
                   (every offset aliases onto adr[6:2]), every sel pattern; each read
                   checked against the register model, CYCLES against the clock
  test_buttons     random bounce trains on all five buttons, shorter and longer than
                   the debounce window; BUTTONS checked every few cycles against a
                   debounce model, sticky bits and their write-1-to-clear
  test_display     random SEG7 / SEG7_BLANK writes while a monitor checks every
                   anode/segment output cycle against the register that drove it

dv/Makefile builds this with DEBOUNCE_CYCLES=16 and REFRESH_CYCLES=8.
"""
import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, ReadOnly

from common import start_clock, seed
from fcov import cov, GPIO_REGS

DEBOUNCE = 16
REFRESH = 8
BASE = 0x10000000
NAMES = {0: 'leds', 1: 'cycles', 2: 'seg7', 3: 'blank', 4: 'switches', 5: 'buttons',
         6: 'scratch', 7: 'console'}
HEX7 = [0b0111111, 0b0000110, 0b1011011, 0b1001111, 0b1100110, 0b1101101, 0b1111101,
        0b0000111, 0b1111111, 0b1101111, 0b1110111, 0b1111100, 0b0111001, 0b1011110,
        0b1111001, 0b1110001]


def merge(old, d, sel):
    for i in range(4):
        if sel >> i & 1:
            old = (old & ~(0xFF << 8 * i)) | (d & (0xFF << 8 * i))
    return old & 0xFFFFFFFF


class Model:
    """Register state, updated at the clock edge that takes each write."""
    def __init__(self):
        self.leds = self.seg7 = self.blank = self.scratch = 0
        self.sticky = 0
        self.db = 0
        self.cnt = [0] * 5
        self.s1 = self.s2 = 0          # button synchronizer

    def write(self, off, d, sel):
        if off == 0:
            self.leds = merge(self.leds, d, sel)
        elif off == 2:
            self.seg7 = merge(self.seg7, d, sel)
        elif off == 3 and sel & 1:
            self.blank = d & 0xFF
        elif off == 6:
            self.scratch = merge(self.scratch, d, sel)

    def tick_buttons(self, btn, clear):
        """One clock edge of the synchronizer + debounce counters (spec 7)."""
        for i in range(5):
            raw = self.s2 >> i & 1
            lvl = self.db >> i & 1
            if raw == lvl:
                self.cnt[i] = 0
            elif self.cnt[i] == DEBOUNCE:
                self.cnt[i] = 0
                self.db ^= 1 << i
                if raw:
                    self.sticky |= 1 << i
            else:
                self.cnt[i] += 1
        self.sticky &= ~clear
        self.s2, self.s1 = self.s1, btn

    def read(self, off, sw_sync):
        return {0: self.leds, 2: self.seg7, 3: self.blank, 4: sw_sync,
                5: self.sticky << 8 | self.db, 6: self.scratch}.get(off, 0)


class Gpio:
    """Bus driver + the model; every request is one cycle, acked the next."""
    def __init__(self, dut):
        self.dut = dut
        self.m = Model()
        self.c = cov()
        self.btn = 0
        self.sw = 0
        self.sw_hist = [0, 0, 0]
        dut.stb.value = 0
        dut.we.value = 0
        dut.sel.value = 0xF
        dut.btn.value = 0
        dut.sw.value = 0
        self.cycle = 0
        self.req = None
        cocotb.start_soon(self._clock_model())

    async def _clock_model(self):
        """Steps the model on every edge with whatever the edge took."""
        d = self.dut
        while True:
            await RisingEdge(d.clk)
            self.cycle += 1
            clear = 0
            # the model takes (and clears) the request itself: whether this coroutine or
            # xfer() resumes first after the edge is up to the scheduler, so xfer() must not
            # clear it (it did, and a write on the very first cycle was lost: SEED=744599230)
            r, self.req = self.req, None
            if r and r[1]:
                off, data, sel = r[0], r[2], r[3]
                self.m.write(off, data, sel)
                if off == 5 and sel & 2:
                    clear = (data >> 8) & 0x1F
            self.m.tick_buttons(self.btn, clear)
            self.sw_hist = [self.sw] + self.sw_hist[:2]

    def set_btn(self, v):
        self.btn = v
        self.dut.btn.value = v

    def set_sw(self, v):
        self.sw = v
        self.dut.sw.value = v

    async def xfer(self, adr, we, data=0, sel=0xF):
        d = self.dut
        off = (adr >> 2) & 31
        d.adr.value = adr
        d.we.value = we
        d.dat_w.value = data
        d.sel.value = sel
        d.stb.value = 1
        self.req = (off, we, data, sel)
        name = NAMES.get(off, 'unmapped')
        self.c.hit(f'gpio:{name}:{"w" if we else "r"}')
        if we:
            self.c.hit(f'gpio:wsel:{sel:x}') if sel else None
        exp = self.m.read(off, self.sw_hist[1])      # state the edge will read from
        cyc_at = self.cycle
        await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.stb.value = 0
        assert d.ack.value == 1, f'no ack at {adr:#x}'
        got = d.dat_r.value.integer
        if not we:
            if off == 1:
                return got, cyc_at
            assert got == exp, f'read {name} @{adr:#x}: got {got:#x} want {exp:#x}'
        return got, cyc_at

    async def write(self, adr, data, sel=0xF):
        await self.xfer(adr, 1, data, sel)

    async def read(self, adr):
        return (await self.xfer(adr, 0))[0]


@cocotb.test()
async def test_registers(dut):
    rng = seed()
    await start_clock(dut)
    g = Gpio(dut)
    c = g.c
    last_cyc = None
    for _ in range(4000):
        off = rng.choice(list(range(8)) * 3 + list(range(8, 32)))
        adr = BASE | rng.randrange(0, 0x1000, 0x80) | off << 2
        if rng.random() < 0.15:
            g.set_sw(rng.choice([0, 0xFFFF, rng.randrange(1 << 16)]))
            c.hit('gpio:sw:all_ones') if g.sw == 0xFFFF else None
            c.hit('gpio:sw:all_zeros') if g.sw == 0 else None
        if rng.random() < 0.5:
            sel = rng.choice([0xF, 0x1, 0x3, 0xC, rng.randrange(16)])
            await g.write(adr, rng.randrange(1 << 32), sel)
            if off == 7:
                # the console hook: console_we and the byte the cycle after the write
                assert dut.console_we.value == 1
            if off == 6:
                assert dut.scratch_we.value == 1
                assert dut.scratch.value.integer == g.m.scratch
        else:
            v, at = await g.xfer(adr, 0)
            if off == 1:
                # CYCLES is the count at the edge that takes the read
                if last_cyc is not None:
                    assert (v - last_cyc[0]) & 0xFFFFFFFF == at - last_cyc[1], 'CYCLES drift'
                    c.hit('gpio:cycles:monotonic')
                last_cyc = (v, at)
        assert dut.leds.value.integer == g.m.leds & 0xFFFF
    c.save()


@cocotb.test()
async def test_buttons(dut):
    rng = seed()
    await start_clock(dut)
    g = Gpio(dut)
    c = g.c
    prev_db = 0
    for ep in range(150):
        b = rng.randrange(5)
        kind = rng.choice(['press', 'bounce', 'press', 'clear', 'clear_wrong'])
        if kind in ('press', 'bounce'):
            want = (g.btn ^ (1 << b))
            # a bounce train: a few short toggles, then (for a press) a stable level
            for _ in range(rng.randrange(1, 5)):
                g.set_btn(g.btn ^ (1 << b))
                for _ in range(rng.randrange(1, DEBOUNCE - 2)):
                    await g.read(BASE + 0x14)
            if kind == 'bounce':
                g.set_btn(want ^ (1 << b))         # back where it started
            else:
                g.set_btn(want)
            for _ in range(DEBOUNCE + rng.randrange(4, 10)):
                await g.read(BASE + 0x14)
            db = g.m.db
            if kind == 'bounce' and (db >> b & 1) == (prev_db >> b & 1):
                c.hit(f'gpio:btn{b}:bounce')
            if (db ^ prev_db) >> b & 1:
                c.hit(f'gpio:btn{b}:{"press" if db >> b & 1 else "release"}')
            prev_db = db
        elif kind == 'clear':
            before = g.m.sticky
            mask = rng.randrange(1, 32)
            await g.write(BASE + 0x14, mask << 8, rng.choice([0x2, 0xF, 0x3]))
            for i in range(5):
                if before >> i & mask >> i & 1:
                    c.hit(f'gpio:btn{i}:sticky_clear')
            await g.read(BASE + 0x14)
        else:
            before = g.m.sticky
            await g.write(BASE + 0x14, 0x1F00, rng.choice([0x1, 0x4, 0x8, 0xD]))
            v = await g.read(BASE + 0x14)
            if before:
                assert (v >> 8) == before, 'sticky cleared through the wrong lane'
                c.hit('gpio:sticky_clear_wrong_lane')
    c.save()


@cocotb.test()
async def test_display(dut):
    rng = seed()
    await start_clock(dut)
    g = Gpio(dut)
    c = g.c
    errors = []

    async def monitor():
        prev = None
        while True:
            await FallingEdge(dut.clk)
            an, seg = dut.an_n.value.integer, dut.seg_n.value.integer
            dig = dut.digit.value.integer
            if prev is not None:
                pd, pseg7, pblank = prev
                nib = pseg7 >> (4 * pd) & 0xF
                if pblank >> pd & 1:
                    if an != 0xFF:
                        errors.append(f'digit {pd} blanked but an_n={an:02x}')
                    c.hit(f'gpio:digit{pd}:blank')
                else:
                    if an != (~(1 << pd)) & 0xFF:
                        errors.append(f'digit {pd}: an_n={an:02x}')
                    if seg != (0x80 | (~HEX7[nib] & 0x7F)):
                        errors.append(f'digit {pd} glyph {nib:x}: seg_n={seg:02x}')
                    c.hit(f'gpio:digit{pd}:lit')
                    c.hit(f'gpio:glyph:{nib:x}')
            prev = (dig, g.m.seg7, g.m.blank)

    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    cocotb.start_soon(monitor())
    # the refresh counter: each digit holds REFRESH cycles, all 8 in order
    seen = []
    for _ in range(8 * REFRESH * 2):
        await FallingEdge(dut.clk)
        seen.append(dut.digit.value.integer)
    runs = [seen[i] for i in range(1, len(seen)) if seen[i] != seen[i - 1]]
    assert all((runs[i + 1] - runs[i]) % 8 == 1 for i in range(len(runs) - 1))
    for _ in range(600):
        if rng.random() < 0.3:
            await g.write(BASE + 0x0C, rng.choice([0, 0xFF, rng.randrange(256)]), 1)
        else:
            await g.write(BASE + 0x08, rng.randrange(1 << 32), rng.choice([0xF, 1 << rng.randrange(4)]))
        for _ in range(rng.randrange(1, 3 * REFRESH)):
            await FallingEdge(dut.clk)
        assert not errors, errors[:5]
    c.save()

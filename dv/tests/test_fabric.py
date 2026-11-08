"""Integration tests on soc_fabric under the pyuvm environment in tb/soc_env.py.

  FabricRandomTest  rounds of: random traffic over the whole address map (every window,
                    holes, empty slots, every sel), random accelerator layers loaded,
                    run and read back over the bus while other traffic (GPIO, UART, ROM,
                    default slave, CSR polls) goes on during the run, an MNIST image
                    copied from the ROM into an activation buffer and run through the
                    real conv1, and UART bytes both ways, all at once
  FabricResetTest   resets landed mid accelerator run and mid UART frame, at a random
                    point inside the clock cycle; registers must come back at their reset
                    values, the buffers keep what they had (except what the cut run was
                    writing), and everything works afterwards

The scoreboard checks every response. Test knobs: SEED, N_ITEMS (rounds).
"""
import os

import numpy as np
import cocotb
import pyuvm
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge
from pyuvm import uvm_test, ConfigDB

from common import seed
from fcov import cov, SLAVES, WIN_BITS
from netdef import layout, pack_weights
from soc_env import (SocEnv, BaseSeq, GPIO_BASE, CSR, ACT0, ACT1, WBUF, ROM, BIAS, UART,
                     expected_cycles)

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
ACT = [ACT0, ACT1]


def rand_adr(rng, allow_bufs=True):
    """Any address the core could put on the bus."""
    while True:
        slot = rng.randrange(16)
        if slot < len(SLAVES):
            name = SLAVES[slot]
            if not allow_bufs and name in ('act0', 'act1', 'wbuf', 'bias'):
                continue
            if name == 'uart':
                continue                      # UART only through the fw-style helpers
            if name == 'gpio' and rng.random() < 0.5:
                off = rng.randrange(0, 0x20, 4)       # the registers themselves, mostly
            elif rng.random() < 0.85:
                top = (1 << WIN_BITS[slot]) - 4
                off = rng.choice([0, top, rng.randrange(0, top + 4, 4)])
                if name == 'csr':
                    off &= ~0x3                 # CSRs are word-only
                    if off & 0xFC == 0:         # CTRL: layer sequences own it
                        off |= 0x10
            else:
                lo = 1 << WIN_BITS[slot]                   # above the window: right at its end too
                off = rng.choice([lo, lo + 4 * rng.randrange(lo // 4), rng.randrange(lo, 1 << 24, 4)])
        else:
            off = rng.randrange(0, 1 << 24, 4)
        return 0x10000000 | slot << 24 | off


class RandomTraffic(BaseSeq):
    """n random requests. With busy=True it keeps off the buffers (a run is going)."""
    def __init__(self, name, env, rng, n, busy=False):
        super().__init__(name, env, rng)
        self.n, self.busy = n, busy

    async def body(self):
        rng = self.rng
        for _ in range(self.n):
            r = rng.random()
            idle = rng.choice([0, 0, 0, 1, rng.randrange(8)])
            if r < 0.08:
                await self.uart_drain()
                continue
            if r < 0.11:
                await self.uart_putc(rng.randrange(256))
                continue
            if r < 0.13:
                await self.xfer(rand_adr(rng), kind='stb_only')
                continue
            adr = rand_adr(rng, allow_bufs=not self.busy)
            csr = (adr >> 24 & 0xF) == 1 and not (adr & 0xFFF000)
            if rng.random() < 0.5:
                if csr and self.busy is False and rng.random() < 0.5:
                    continue                  # keep the layer config writes to LayerSeq
                sel = 0xF if csr else rng.choice([0xF, 0x1, 0x2, 0x4, 0x8, 0x3, 0xC, rng.randrange(16)])
                await self.wr(adr, rng.randrange(1 << 32), sel, idle)
            else:
                await self.rd(adr, idle)


class LayerSeq(BaseSeq):
    """A random legal layer: weights, bias and input over the bus, START, poll with
    other traffic in between, read the whole output back (the scoreboard checks it)."""
    def __init__(self, name, env, rng, nrng, shape=None, noise=True):
        super().__init__(name, env, rng)
        self.nrng, self.shape, self.noise = nrng, shape, noise

    async def body(self):
        rng, nrng = self.rng, self.nrng
        if self.shape:
            H, W, C, KH, KW, Cout, raw = self.shape
        else:
            raw = rng.random() < 0.25
            while True:
                KH, KW = rng.randrange(1, 5), rng.randrange(1, 5)
                H, W = (KH, KW) if raw else (rng.randrange(KH, KH + 8), rng.randrange(KW, KW + 14))
                C, Cout = rng.randrange(1, 5), rng.randrange(1, 17 if raw else 20)
                if H * W * C <= 8192:
                    break
        K, n_nt = C * KH * KW, (Cout + 7) // 8
        wb = rng.randrange(0, 1024 - n_nt * K + 1)
        bb = rng.randrange(0, 64 - 8 * n_nt + 1)
        ib = rng.randrange(2)
        for i in range(n_nt * K):
            await self.wr(WBUF + 8 * (wb + i), rng.randrange(1 << 32))
            await self.wr(WBUF + 8 * (wb + i) + 4, rng.randrange(1 << 32))
        for j in range(n_nt * 8):
            await self.wr(BIAS + 4 * (bb + j), rng.randrange(-20000, 20000) & 0xFFFFFFFF)
        n_in = C * H * W
        for a in range(0, n_in + 3, 4):
            sel = rng.choice([0xF, 0xF, 0xF, 0x3, 0xC, 0x1])     # some partial words too
            await self.wr(ACT[ib] + a, rng.randrange(1 << 32), 0xF)
            if sel != 0xF:
                await self.wr(ACT[ib] + a, rng.randrange(1 << 32), sel)
        M, S = rng.randrange(1, 1 << 16), rng.randrange(12, 22)
        cfg = {0x10: H | W << 8 | C << 16, 0x14: KH | KW << 4 | Cout << 8,
               0x18: ib | (1 - ib) << 1 | int(raw) << 2, 0x1C: wb, 0x20: bb, 0x24: M,
               0x28: S | rng.randrange(2) << 8}
        for o, v in cfg.items():
            await self.wr(CSR + o, v)
        await self.wr(CSR, 1)
        while True:
            st = await self.rd(CSR + 4)
            if st & 2:
                break
            if self.noise:
                await RandomTraffic('noise', self.env, rng, rng.randrange(1, 6), busy=True).start(
                    self.sequencer)
        await self.rd(CSR + 8)
        if raw:
            for f in range(16):
                await self.rd(CSR + 0x40 + 4 * f)
        else:
            Ho, Wo = H - KH + 1, W - KW + 1
            for a in range(0, Cout * Ho * Wo, 4):
                await self.rd(ACT[1 - ib] + a)


class RomConvSeq(BaseSeq):
    """What fw/infer.c does for conv1: copy image i from the ROM into act buf 0, load
    the real weights, run conv1, read the result back."""
    def __init__(self, name, env, rng, img):
        super().__init__(name, env, rng)
        self.img = img

    async def body(self):
        L = layout()[0]
        wh = [int(l, 16) for l in open(os.path.join(ROOT, 'mem', 'weights.hex'))]
        bh = [int(l, 16) for l in open(os.path.join(ROOT, 'mem', 'bias.hex'))]
        for i in range(L['W_BASE'], L['W_BASE'] + L['K']):
            await self.wr(WBUF + 8 * i, wh[i] & 0xFFFFFFFF)
            await self.wr(WBUF + 8 * i + 4, wh[i] >> 32)
        for j in range(L['B_BASE'], L['B_BASE'] + 8):
            await self.wr(BIAS + 4 * j, bh[j])
        base = ROM + self.img * 784
        for a in range(0, 784, 4):
            v = await self.rd(base + a)
            await self.wr(ACT0 + a, v)
        cov().hit('soc:rom_to_act')
        qp = np.load(os.path.join(ROOT, 'ml', 'build', 'qparams.npz'))
        cfg = {0x10: 28 | 28 << 8 | 1 << 16, 0x14: 3 | 3 << 4 | 8 << 8, 0x18: 2, 0x1C: 0, 0x20: 0,
               0x24: int(qp['conv1_M']), 0x28: int(qp['conv1_S']) | 1 << 8}
        for o, v in cfg.items():
            await self.wr(CSR + o, v)
        await self.wr(CSR, 1)
        while not (await self.rd(CSR + 4)) & 2:
            await self.rd(GPIO_BASE + 4)
        for a in range(0, 8 * 26 * 26, 4):
            await self.rd(ACT1 + a)
        # and the golden dump agrees with what the scoreboard predicted (img < 10 only)
        g = np.load(os.path.join(ROOT, 'golden', 'golden.npz'))
        if f'img{self.img}_conv1' in g:
            want = np.asarray(g[f'img{self.img}_conv1'], dtype=np.int8).astype(np.uint8).tobytes()
            got = bytes(self.env.sb.mem['act1'][:len(want)])
            assert got == want, 'conv1 of a ROM image differs from the golden dump'


class SoftResetSeq(BaseSeq):
    """Start a long layer and SOFT_RST it part way, then leave the engine time to settle."""
    def __init__(self, name, env, rng, nrng):
        super().__init__(name, env, rng)
        self.nrng = nrng

    async def body(self):
        rng = self.rng
        cfg = {0x10: 20 | 20 << 8 | 2 << 16, 0x14: 3 | 3 << 4 | 8 << 8, 0x18: 2, 0x1C: 0, 0x20: 0,
               0x24: 1, 0x28: 8}
        for a in range(0, 800, 4):
            await self.wr(ACT0 + a, rng.randrange(1 << 32))
        for i in range(18):
            await self.wr(WBUF + 8 * i, rng.randrange(1 << 32))
            await self.wr(WBUF + 8 * i + 4, rng.randrange(1 << 32))
        for j in range(8):
            await self.wr(BIAS + 4 * j, rng.randrange(1 << 16))
        for o, v in cfg.items():
            await self.wr(CSR + o, v)
        await self.wr(CSR, 1)
        for _ in range(rng.randrange(1, 300)):
            await self.rd(CSR + 4)
        await self.wr(CSR, 2)
        await self.rd(CSR + 4)
        await self.rd(CSR + 4)


class ResetSeq(BaseSeq):
    """An asynchronous reset, rst_n low for a few cycles."""
    def __init__(self, name, env, rng):
        super().__init__(name, env, rng)

    async def body(self):
        await self.xfer(0, data=self.rng.randrange(1, 10), sel=self.rng.randrange(1, 4), kind='reset')


class ReadList(BaseSeq):
    def __init__(self, name, env, rng, adrs):
        super().__init__(name, env, rng)
        self.adrs = adrs

    async def body(self):
        for a in self.adrs:
            await self.rd(a)


class FabricBase(uvm_test):
    def build_phase(self):
        ConfigDB().set(None, '*', 'DUT', cocotb.top)
        self.env = SocEnv('env', self)

    def start_clock(self):
        d = cocotb.top
        d.sw.value = 0
        d.btn.value = 0
        cocotb.start_soon(Clock(d.clk, 10, units='ns').start())

    async def reset(self):
        d = cocotb.top
        d.rst_n.value = 0
        await ClockCycles(d.clk, 3)
        d.rst_n.value = 1
        await ClockCycles(d.clk, 2)

    async def uart_rx_stream(self, n):
        """Bytes into the SoC at random times, never more than the FIFO holds unread."""
        sb, ag = self.env.sb, self.env.serial
        for _ in range(n):
            if self.stop_rx:
                return
            while len(sb.uart_rx) > 40:
                await ClockCycles(cocotb.top.clk, 100)
            await ag.send(self.rng.randrange(256))
            await ClockCycles(cocotb.top.clk, self.rng.choice([0, 0, 5, 200, 2000]))

    async def settle(self):
        """Drain the UART both ways so the scoreboard's queues empty out."""
        d = cocotb.top
        seqr = self.env.seqr
        for _ in range(400):
            s = BaseSeq('drain', self.env, self.rng)
            s.body = s.uart_drain
            await s.start(seqr)
            if not self.env.sb.uart_rx and not self.env.sb.uart_tx and not self.env.serial.sending:
                break
            await ClockCycles(d.clk, 50)

    def report(self):
        self.env.sb.check()
        cov().save()


@pyuvm.test()
class FabricRandomTest(FabricBase):
    async def run_phase(self):
        self.raise_objection()
        self.rng = seed()
        nrng = np.random.default_rng(self.rng.randrange(1 << 30))
        self.start_clock()
        await self.reset()
        seqr, env, rng = self.env.seqr, self.env, self.rng
        rounds = int(os.environ.get('N_ITEMS') or 12)
        self.stop_rx = False
        rx = cocotb.start_soon(self.uart_rx_stream(40 * rounds))
        for r in range(rounds):
            cocotb.top.sw.value = rng.randrange(1 << 16)
            await RandomTraffic('rand', env, rng, 300).start(seqr)
            await LayerSeq('layer', env, rng, nrng).start(seqr)
            if r % 4 == 0:
                await RomConvSeq('rom', env, rng, rng.choice([0, 3, 9, 57, 99])).start(seqr)
            if r % 3 == 1:
                await SoftResetSeq('srst', env, rng, nrng).start(seqr)
                await LayerSeq('after_srst', env, rng, nrng, noise=False).start(seqr)
                cov().hit('accel:after_abort')
            self.env.sb.check()
            self.logger.info(f'round {r}: ok')
        self.stop_rx = True
        while not rx.done():
            await self.settle()
        await self.settle()
        assert not self.env.sb.uart_rx, f'{len(self.env.sb.uart_rx)} UART bytes never read'
        await ClockCycles(cocotb.top.clk, 12 * 16 * (len(self.env.sb.uart_tx) + 2))
        assert not self.env.sb.uart_tx, f'{len(self.env.sb.uart_tx)} UART bytes never sent'
        self.report()
        self.drop_objection()


@pyuvm.test()
class FabricResetTest(FabricBase):
    async def run_phase(self):
        self.raise_objection()
        self.rng = seed()
        nrng = np.random.default_rng(self.rng.randrange(1 << 30))
        self.start_clock()
        await self.reset()
        seqr, env, rng = self.env.seqr, self.env, self.rng
        for r in range(int(os.environ.get('N_ITEMS') or 6)):
            # a reset in the middle of a long accelerator run
            layer = LayerSeq('long', env, rng, nrng, shape=(24, 24, 4, 3, 3, 16, False), noise=False)
            t = cocotb.start_soon(layer.start(seqr))
            await RisingEdge(cocotb.top.accel_busy)
            await ClockCycles(cocotb.top.clk, rng.randrange(10, 3000))
            t.kill()
            await ResetSeq('rst', env, rng).start(seqr)
            # every register is back at its reset value
            await ReadList('chk', env, rng, [GPIO_BASE, GPIO_BASE + 8, GPIO_BASE + 0xC,
                                             GPIO_BASE + 0x18, CSR + 4, CSR + 8] +
                           [CSR + o for o in range(0x10, 0x2C, 4)]).start(seqr)
            await RandomTraffic('after', env, rng, 200).start(seqr)
            await LayerSeq('after', env, rng, nrng).start(seqr)
            # a reset with a UART frame on the line each way
            ag = env.serial
            snd = cocotb.start_soon(ag.send(rng.randrange(256)))
            put = BaseSeq('put', env, rng)
            put.body = lambda: put.uart_putc(rng.randrange(256))
            await put.start(seqr)
            await ClockCycles(cocotb.top.clk, rng.randrange(20, 120))
            ag.abort = True
            cocotb.top.uart_rxd.value = 1          # the PC side lets go of the line too
            await ResetSeq('rst', env, rng).start(seqr)
            await snd
            ag.abort = False
            await ClockCycles(cocotb.top.clk, 200)
            await RandomTraffic('after', env, rng, 200).start(seqr)
            self.env.sb.check()
            self.logger.info(f'reset round {r}: ok')
        self.report()
        self.drop_objection()

"""pyuvm environment for soc_fabric: the interconnect and every slave, no CPU.

    SocEnv
      WbDriver      drives WbItems on the fabric's Wishbone slave port (one request a
                    cycle, idles and resets on request), returns the read data
      CycleMonitor  one record per clock: the request the coming edge takes, the
                    response to the previous one, rst_n, accel_busy, the switches
      SerialAgent   bit-level 8N1 on uart_rxd (sends), decodes uart_txd (receives)
      Scoreboard    a reference model of the whole address map, stepped per cycle:
                      GPIO registers, CYCLES against the clock, SWITCHES against the pins
                      the accelerator CSRs; at START it snapshots the descriptor and
                      predicts the run from its own image of the buffers (intmodel), and
                      when accel_busy falls it writes the prediction into that image,
                      so later bus reads of the output check the accelerator end to end
                      act/weight/bias buffers as byte arrays (unknown until written)
                      image ROM from mem/images.hex, writes dropped
                      UART: bytes sent on the line come back through DATA in order,
                      bytes written to DATA come out on the line in order
                      the default slave: 0xDEAD_BEEF, writes dropped
                    and samples the bus / rom / csr / soc functional coverage bins.

Software rules the sequences keep (the same ones fw/ keeps), and the scoreboard flags
if broken: no access to an accelerator buffer while BUSY; a UART DATA read only right
after a STATUS read that showed RX_VALID; a DATA write only right after one that
showed TX_FULL clear.
"""
import collections
import os

import numpy as np
import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, Timer, ClockCycles, ReadOnly
from pyuvm import (uvm_sequence_item, uvm_sequence, uvm_sequencer, uvm_driver, uvm_component,
                   uvm_env, uvm_analysis_port, uvm_subscriber, ConfigDB)

import intmodel as im
from fcov import cov, sample_bus, bus_target, accel_errors, SLAVES

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
MASK = 0xFFFFFFFF
UART_DIV = 16          # dv/Makefile builds soc_fabric with UART_DIV=16
GPIO_BASE, CSR, ACT0, ACT1 = 0x10000000, 0x11000000, 0x12000000, 0x13000000
WBUF, ROM, BIAS, UART = 0x14000000, 0x15000000, 0x16000000, 0x17000000
BUFS = {'act0': 8192, 'act1': 8192, 'wbuf': 8192, 'bias': 256}
CSR_RW = {0x10: 'shape_in', 0x14: 'shape_k', 0x18: 'mode', 0x1C: 'w_base', 0x20: 'b_base',
          0x24: 'req_m', 0x28: 'req_cfg'}


def s32(v):
    v &= MASK
    return v - (1 << 32) if v >> 31 else v


def expected_cycles(H, W, C, KH, KW, Cout):
    Ho, Wo = H - KH + 1, W - KW + 1
    return 10 + (Cout + 7) // 8 * (9 + Ho * ((Wo + 7) // 8) * (C * KH * KW + 26))


# ---------------------------------------------------------------- items / driver
class WbItem(uvm_sequence_item):
    def __init__(self, name='wb', adr=0, we=0, data=0, sel=0xF, idle=0, kind='xfer', cyc=1):
        super().__init__(name)
        self.adr, self.we, self.data, self.sel = adr, we, data & MASK, sel
        self.idle, self.kind, self.cyc = idle, kind, cyc
        self.rdata = None

    def __str__(self):
        return f'{"W" if self.we else "R"} {self.adr:#010x} {self.data:#010x} sel {self.sel:x}'


class WbDriver(uvm_driver):
    def build_phase(self):
        self.dut = ConfigDB().get(self, '', 'DUT')

    async def run_phase(self):
        d = self.dut
        d.cyc.value = 0
        d.stb.value = 0
        d.we.value = 0
        d.sel.value = 0
        d.adr.value = 0
        d.dat_w.value = 0
        await FallingEdge(d.clk)
        while True:
            it = await self.seq_item_port.get_next_item()
            for _ in range(it.idle):
                await RisingEdge(d.clk)
                await FallingEdge(d.clk)
            if it.kind == 'reset':
                # asynchronous: land it at a random point inside the cycle
                await Timer(it.data, units='ns')
                d.rst_n.value = 0
                for _ in range(it.sel):
                    await RisingEdge(d.clk)
                await FallingEdge(d.clk)
                d.rst_n.value = 1
                await RisingEdge(d.clk)
                await FallingEdge(d.clk)
            elif it.kind == 'stb_only':
                d.cyc.value = 0
                d.stb.value = 1
                d.adr.value = it.adr
                await RisingEdge(d.clk)
                await FallingEdge(d.clk)
                d.stb.value = 0
            else:
                d.cyc.value = 1
                d.stb.value = 1
                d.we.value = it.we
                d.adr.value = it.adr
                d.dat_w.value = it.data
                d.sel.value = it.sel
                await RisingEdge(d.clk)
                await FallingEdge(d.clk)
                d.cyc.value = 0
                d.stb.value = 0
                it.rdata = d.dat_r.value.integer
                it.ack = int(d.ack.value)
            self.seq_item_port.item_done()


# ---------------------------------------------------------------- monitor
class Cycle:
    __slots__ = ('n', 'rst', 'req', 'adr', 'we', 'data', 'sel', 'ack', 'rdata', 'busy', 'sw',
                 'stb')


class CycleMonitor(uvm_component):
    def build_phase(self):
        self.dut = ConfigDB().get(self, '', 'DUT')
        self.ap = uvm_analysis_port('ap', self)

    async def _rst_watch(self):
        # rst_n is asynchronous and can pulse between two samples
        while True:
            await FallingEdge(self.dut.rst_n)
            self.rst_seen = True

    async def run_phase(self):
        d = self.dut
        n = 0
        self.rst_seen = False
        cocotb.start_soon(self._rst_watch())
        while True:
            # the driver changes the request right at the falling edge; ReadOnly sees
            # it settled, along with the response the last rising edge produced
            await FallingEdge(d.clk)
            await ReadOnly()
            c = Cycle()
            c.n = n
            n += 1
            c.rst = not int(d.rst_n.value) or self.rst_seen
            self.rst_seen = False
            c.stb = int(d.stb.value)
            c.req = int(d.cyc.value) and c.stb
            c.adr = d.adr.value.integer
            c.we = int(d.we.value)
            c.data = d.dat_w.value.integer
            c.sel = d.sel.value.integer
            c.ack = int(d.ack.value)
            c.rdata = d.dat_r.value.integer
            c.busy = int(d.accel_busy.value)
            c.sw = d.sw.value.integer
            self.ap.write(c)


# ---------------------------------------------------------------- serial agent
class SerialAgent(uvm_component):
    """Sends bytes on uart_rxd (one coroutine at a time) and decodes uart_txd."""
    def build_phase(self):
        self.dut = ConfigDB().get(self, '', 'DUT')
        self.sb = None
        self.sending = False
        self.abort = False
        self.tx_busy = False

    async def send(self, b, div=UART_DIV):
        d = self.dut
        self.sending = True
        self.sb.rx_sent(b)
        for bit in [0] + [(b >> i) & 1 for i in range(8)] + [1]:
            if self.abort:
                break
            d.uart_rxd.value = bit
            await ClockCycles(d.clk, div)
        d.uart_rxd.value = 1
        self.sending = False

    async def _bits(self, n):
        """n clock cycles; False if reset was asserted in any of them."""
        d = self.dut
        for _ in range(n):
            await RisingEdge(d.clk)
            if not int(d.rst_n.value):
                return False
        return True

    async def run_phase(self):
        d = self.dut
        d.uart_rxd.value = 1
        while True:
            await RisingEdge(d.clk)
            if d.uart_txd.value == 1 or not int(d.rst_n.value):
                continue
            # A reset cuts the frame (the UART drives txd idle at once): drop it here and go
            # straight back to looking for a start bit. Finishing the frame's bit times first
            # would miss a frame that starts soon after the reset, then lock onto a data bit
            # as its start and misframe every byte after it (SEED=36185568).
            self.tx_busy = True
            ok = await self._bits(UART_DIV // 2) and d.uart_txd.value == 0
            v = 0
            cut = not ok and not int(d.rst_n.value)
            for i in range(8):
                if cut or not await self._bits(UART_DIV):
                    cut = True
                    break
                v |= d.uart_txd.value.integer << i
            if not cut and not await self._bits(UART_DIV):
                cut = True
            self.tx_busy = False
            if cut or not int(d.rst_n.value):
                continue
            ok = ok and d.uart_txd.value == 1
            self.sb.tx_seen(v, ok)


# ---------------------------------------------------------------- scoreboard
class Scoreboard(uvm_subscriber):
    def build_phase(self):
        self.rom = [int(l, 16) for l in open(os.path.join(ROOT, 'mem', 'images.hex')) if l.strip()]
        self.c = cov()
        self.errors = []
        self.mem = {k: [None] * n for k, n in BUFS.items()}
        self.agent = None
        self.reset_state()

    def reset_state(self):
        self.leds = self.seg7 = self.blank = self.scratch = 0
        self.csr = {o: 0 for o in CSR_RW}
        self.scores = [None] * 16
        self.status = 0                 # model DONE/ERR; None = not checkable this cycle
        self.run = None                 # the run in flight: dict, or None
        self.start_inflight = False
        self.soft_rst_wait = 0
        self.last_cycles = None         # (CYCLES value, cycle) of the last read
        self.pending = None             # (cycle record, expected rdata, mask, check fn)
        self.prev_tgt = None
        self.prev_req = None
        self.uart_rx = collections.deque()
        self.uart_tx = collections.deque()
        self.uart_last_status = None
        self.run_cycles = 0
        self.sw_hist = collections.deque([0, 0, 0], maxlen=3)
        self.cycle0 = None

    def err(self, m):
        if len(self.errors) < 20:
            self.errors.append(m)

    # serial agent hooks
    def rx_sent(self, b):
        self.uart_rx.append(b)

    def tx_seen(self, v, ok):
        if not ok:
            self.err(f'UART TX frame error, byte {v:#x}')
        if not self.uart_tx:
            self.err(f'UART TX sent {v:#x}, nothing queued')
        else:
            w = self.uart_tx.popleft()
            if w != v:
                self.err(f'UART TX sent {v:#x}, queued {w:#x}')

    # ---- per-cycle step -------------------------------------------------------
    def write(self, c):
        if c.rst:
            if self.run is not None:
                self._abandon_run('reset')
                self.c.hit('soc:reset_mid_run')
            if self.agent and (self.agent.sending or self.agent.tx_busy):
                self.c.hit('soc:reset_mid_uart')       # the agent drops a TX frame it cuts
            self.reset_state()
            return
        if self.cycle0 is None:
            self.cycle0 = c.n
        # 1) the response to last cycle's request
        p = self.pending
        self.pending = None
        if p is not None:
            if not c.ack:
                self.err(f'no ack for {p[0]}')
            elif p[1] is not None and (c.rdata & p[2]) != (p[1] & p[2]):
                self.err(f'{p[0]}: read {c.rdata:#010x}, model {p[1]:#010x} (mask {p[2]:#x})')
            if p[3]:
                p[3](c.rdata)
        elif c.ack:
            self.err(f'cycle {c.n}: ack without a request')
        # 2) the accelerator: a run ends when BUSY falls
        if self.run is not None and self.run['started'] and not c.busy:
            self._finish_run()
        if self.run is not None and c.busy:
            self.run['started'] = True
        if self.soft_rst_wait:
            self.soft_rst_wait -= 1
            if not self.soft_rst_wait:
                self.status = 0
        start_was_inflight = self.start_inflight
        self.start_inflight = False
        # 3) this cycle's request
        if c.stb and not c.req:
            self.c.hit('bus:stb_without_cyc')
        if c.req:
            self.prev_tgt = sample_bus(self.c, c.adr, c.we, self.prev_tgt)
            self._request(c, start_was_inflight)
        else:
            self.prev_tgt = None
        self.prev_req = c if c.req else None
        self.sw_hist.append(c.sw)

    def _expect(self, c, v, mask=MASK, fn=None):
        self.pending = (f'cycle {c.n} {"W" if c.we else "R"} {c.adr:#010x}', v, mask, fn)

    @staticmethod
    def _merge(old, d, sel):
        for i in range(4):
            if sel >> i & 1:
                old = (old & ~(0xFF << 8 * i)) | (d & (0xFF << 8 * i))
        return old & MASK

    def _request(self, c, start_inflight):
        tgt, _ = bus_target(c.adr)
        busy = c.busy or start_inflight
        if busy and tgt in ('act0', 'act1', 'wbuf', 'bias'):
            self.err(f'cycle {c.n}: {tgt} accessed while the accelerator is BUSY (software rule)')
        if self.run is not None and tgt in ('gpio', 'uart', 'rom', 'default'):
            self.c.hit(f'soc:{tgt}_during_run')
        getattr(self, '_' + (tgt if tgt != 'default' else 'dflt'))(c, start_inflight)

    # ---- slaves -----------------------------------------------------------------
    def _dflt(self, c, _):
        self._expect(c, None if c.we else 0xDEADBEEF)

    def _gpio(self, c, _):
        off = c.adr >> 2 & 31
        if c.we:
            if off == 0: self.leds = self._merge(self.leds, c.data, c.sel)
            elif off == 2: self.seg7 = self._merge(self.seg7, c.data, c.sel)
            elif off == 3 and c.sel & 1: self.blank = c.data & 0xFF
            elif off == 6: self.scratch = self._merge(self.scratch, c.data, c.sel)
            self._expect(c, None)
            return
        if off == 1:
            n = c.n

            def chk(v, n=n):
                if self.last_cycles is not None:
                    dv, dn = (v - self.last_cycles[0]) & MASK, n - self.last_cycles[1]
                    if dv != dn:
                        self.err(f'CYCLES moved {dv} in {dn} cycles')
                self.last_cycles = (v, n)
            self._expect(c, None, fn=chk)
            return
        v = {0: self.leds, 2: self.seg7, 3: self.blank, 4: self.sw_hist[-2], 5: 0,
             6: self.scratch}.get(off, 0)
        self._expect(c, v)

    def _rom(self, c, _):
        w = c.adr >> 2 & 0x7FFF
        if c.we:
            self.c.hit('rom:write_dropped')
            self._expect(c, None)
            return
        self._expect(c, self.rom[w] if w < len(self.rom) else 0)

    def _uart(self, c, _):
        off = c.adr >> 2 & 1
        last = self.uart_last_status
        self.uart_last_status = None
        if off == 1:
            if c.we:
                self._expect(c, None)
                return

            def chk(v):
                if v & 4:
                    self.err('UART RX overrun in the fabric test')
                if v & 1 and not self.uart_rx:
                    self.err('UART RX_VALID with nothing sent')
                self.uart_last_status = v
            self._expect(c, None, fn=chk)
            return
        if c.we:
            prev_status = self.prev_req is not None and bus_target(self.prev_req.adr)[0] == 'uart' \
                and self.prev_req.adr >> 2 & 1 and not self.prev_req.we
            if not (prev_status and last is not None and not last & 2):
                self.err(f'cycle {c.n}: UART DATA write not right after a STATUS read with TX_FULL clear')
            elif c.sel & 1:
                self.uart_tx.append(c.data & 0xFF)
            self._expect(c, None)
            return
        if last is None or not last & 1:
            self.err(f'cycle {c.n}: UART DATA read not right after a STATUS read with RX_VALID')
            self._expect(c, None)
            return
        if not self.uart_rx:
            self.err('UART DATA read with nothing sent')
            self._expect(c, None)
            return
        self._expect(c, self.uart_rx.popleft(), 0xFF)

    def _buf(self, name, c, nbytes):
        mem = self.mem[name]
        base = (c.adr & (nbytes - 1)) & ~3
        if c.we:
            for i in range(4):
                if c.sel >> i & 1:
                    mem[base + i] = (c.data >> 8 * i) & 0xFF
            self._expect(c, None)
            return
        v = mask = 0
        for i in range(4):
            b = mem[base + i]
            if b is not None:
                v |= b << 8 * i
                mask |= 0xFF << 8 * i
        self._expect(c, v, mask)

    def _act0(self, c, _): self._buf('act0', c, 8192)
    def _act1(self, c, _): self._buf('act1', c, 8192)
    def _wbuf(self, c, _): self._buf('wbuf', c, 8192)
    def _bias(self, c, _): self._buf('bias', c, 256)

    # ---- accelerator CSRs ----------------------------------------------------------
    def _csr(self, c, start_inflight):
        off = c.adr & 0xFC
        locked = c.busy or start_inflight
        if c.we:
            self._expect(c, None)
            if off in CSR_RW and not locked:
                self.csr[off] = c.data
            if off == 0:
                if c.data & 2:
                    if self.run is not None:
                        self._abandon_run('soft_rst')
                    self.status = None
                    self.soft_rst_wait = 2
                    self.c.hit('csr:ctrl:soft_rst')
                elif c.data & 1 and not locked:
                    self._start(c)
                    self.start_inflight = True
                elif c.data & 1:
                    self.c.hit('csr:start_busy')
            return
        if off == 0x04:
            st_model = self.status
            run = self.run

            def chk(v):
                if run is not None:
                    if not v & 3:
                        self.err(f'STATUS {v:#x} during a run')
                elif st_model is not None and v != st_model:
                    self.err(f'STATUS {v:#x}, model {st_model:#x}')
                if v & 1:
                    self.c.hit('soc:poll_while_busy')
            self._expect(c, None, fn=chk)
            return
        if off == 0x08:
            self._expect(c, self.run_cycles if self.run is None and self.run_cycles is not None else None)
            return
        if 0x40 <= off < 0x80:
            s = self.scores[(off - 0x40) >> 2] if self.run is None else None
            self._expect(c, s)
            return
        self._expect(c, self.csr.get(off, 0))

    def _start(self, c):
        r = self.csr
        H, W, C = r[0x10] & 0xFF, r[0x10] >> 8 & 0xFF, r[0x10] >> 16 & 0x1FF
        KH, KW, Cout = r[0x14] & 0xF, r[0x14] >> 4 & 0xF, r[0x14] >> 8 & 0xFF
        ib, ob, raw = r[0x18] & 1, r[0x18] >> 1 & 1, r[0x18] >> 2 & 1
        wb, bb = r[0x1C] & 0x3FF, r[0x20] & 0x3F
        M, S, relu = r[0x24] & 0xFFFF, r[0x28] & 0x1F, r[0x28] >> 8 & 1
        why = accel_errors(H, W, C, KH, KW, Cout, ib, ob, raw, wb, bb)
        run = dict(started=False, err=bool(why), shape=(H, W, C, KH, KW, Cout), raw=raw, ob=ob,
                   cycle=c.n)
        self.status = None
        self.run_cycles = None
        if not why:
            run['pred'] = self._predict(H, W, C, KH, KW, Cout, ib, ob, raw, wb, bb, M, S, relu)
            run['cycles'] = expected_cycles(H, W, C, KH, KW, Cout)
        self.run = run

    def _predict(self, H, W, C, KH, KW, Cout, ib, ob, raw, wb, bb, M, S, relu):
        src = self.mem['act1' if ib else 'act0'][:C * H * W]
        wmem, bmem = self.mem['wbuf'], self.mem['bias']
        K, n_nt = C * KH * KW, (Cout + 7) // 8
        if None in src:
            self.err('a run started on input bytes the bus never wrote')
            return None
        x = np.array(src, dtype=np.uint8).astype(np.int8).reshape(C, H, W)
        w = np.zeros((Cout, K), dtype=np.int8)
        for nt in range(n_nt):
            for k in range(K):
                word = wmem[8 * (wb + nt * K + k):8 * (wb + nt * K + k) + 8]
                if None in word:
                    self.err('a run started on weights the bus never wrote')
                    return None
                for f in range(8):
                    if nt * 8 + f < Cout:
                        w[nt * 8 + f, k] = np.int8(np.uint8(word[f]))
        b = []
        for j in range(Cout):
            e = bmem[4 * (bb + j):4 * (bb + j) + 4]
            if None in e:
                self.err('a run started on bias the bus never wrote')
                return None
            b.append(s32(int.from_bytes(bytes(e), 'little')))
        acc = im.conv_acc(x, w.reshape(Cout, C, KH, KW), np.array(b, dtype=np.int64))
        if raw:
            return [int(v) for v in acc.reshape(-1)]
        y = im.requant(acc, M, S, bool(relu))
        return list(np.asarray(y, dtype=np.int8).astype(np.uint8).tobytes())

    def _finish_run(self):
        r = self.run
        self.run = None
        self.status = 6 if r['err'] else 2
        self.run_cycles = 4 if r['err'] else r['cycles']
        if r['err'] or r.get('pred') is None:
            return
        if r['raw']:
            for f, v in enumerate(r['pred']):
                self.scores[f] = v & MASK
        else:
            out = self.mem['act1' if r['ob'] else 'act0']
            out[:len(r['pred'])] = r['pred']

    def _abandon_run(self, why):
        """A run cut short: its output region and the scores are now unknown."""
        r = self.run
        self.run = None
        self.run_cycles = None
        if not r['err']:
            H, W, C, KH, KW, Cout = r['shape']
            if r['raw']:
                self.scores = [None] * 16
            else:
                n = (H - KH + 1) * (W - KW + 1) * Cout
                out = self.mem['act1' if r['ob'] else 'act0']
                out[:n] = [None] * n

    def check(self):
        assert not self.errors, '\n'.join(self.errors)


class SocEnv(uvm_env):
    def build_phase(self):
        self.seqr = uvm_sequencer('seqr', self)
        self.drv = WbDriver('drv', self)
        self.mon = CycleMonitor('mon', self)
        self.sb = Scoreboard('sb', self)
        self.serial = SerialAgent('serial', self)

    def connect_phase(self):
        self.drv.seq_item_port.connect(self.seqr.seq_item_export)
        self.mon.ap.connect(self.sb.analysis_export)
        self.serial.sb = self.sb
        self.sb.agent = self.serial


# ---------------------------------------------------------------- sequences
class BaseSeq(uvm_sequence):
    """Helpers every sequence uses: one bus transfer per call."""
    def __init__(self, name='seq', env=None, rng=None):
        super().__init__(name)
        self.env, self.rng = env, rng

    async def xfer(self, adr, we=0, data=0, sel=0xF, idle=0, kind='xfer'):
        it = WbItem(adr=adr, we=we, data=data, sel=sel, idle=idle, kind=kind)
        await self.start_item(it)
        await self.finish_item(it)
        return it.rdata

    async def wr(self, adr, data, sel=0xF, idle=0):
        await self.xfer(adr, 1, data, sel, idle)

    async def rd(self, adr, idle=0):
        return await self.xfer(adr, 0, idle=idle)

    async def uart_putc(self, b):
        while (await self.rd(UART + 4)) & 2:
            pass
        await self.wr(UART, b)

    async def uart_drain(self):
        """Pop whatever the RX FIFO has, the way fw does: STATUS, then DATA."""
        n = 0
        while (await self.rd(UART + 4)) & 1:
            await self.rd(UART)
            n += 1
        return n

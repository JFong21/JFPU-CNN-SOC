"""Wishbone master BFM for accel_top's five windows, with the ack-latency check.

Every access is acked on the next cycle, except a read of a BIG memory (registered read data),
which is acked on the second (the core waits for it). `lat` says which latency an access must
have; by default any of 1..2. While it waits, the address and we wander the way the core's do
(the next instruction is in MEM), so a slave must have latched what it needs at the request.
"""
import random

from cocotb.triggers import RisingEdge, FallingEdge, ReadOnly

WINDOWS = {0x1: 'csr', 0x2: 'act0', 0x3: 'act1', 0x4: 'wbuf', 0x6: 'bias'}


class WbMaster:
    def __init__(self, dut):
        self.dut = dut
        for w in WINDOWS.values():
            getattr(dut, w + '_stb').value = 0
        dut.we.value = 0
        dut.sel.value = 0xF

    MAX_WAIT = 2
    rng = random.Random(1)

    async def _xfer(self, adr, we, data=0, sel=0xF, lat=None):
        d = self.dut
        win = WINDOWS[(adr >> 24) & 0xF]
        d.adr.value = adr
        d.we.value = we
        d.dat_w.value = data & 0xFFFFFFFF
        d.sel.value = sel
        getattr(d, win + '_stb').value = 1
        await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        getattr(d, win + '_stb').value = 0
        n = 1
        while not getattr(d, win + '_ack').value:
            assert n < self.MAX_WAIT, f'no ack from {win} at {adr:#x} within {self.MAX_WAIT} cycles'
            d.adr.value = self.rng.getrandbits(32)
            d.we.value = self.rng.getrandbits(1)
            await RisingEdge(d.clk)
            await FallingEdge(d.clk)
            n += 1
        self.last_lat = n
        assert lat is None or n == lat, f'{win} at {adr:#x}: acked after {n} cycles, expected {lat}'
        return getattr(d, win + '_dat').value.integer

    async def write(self, adr, data, sel=0xF):
        await self._xfer(adr, 1, data, sel, lat=1)

    async def read(self, adr):
        """a register, or a memory of the default build: acked the next cycle"""
        return await self._xfer(adr, 0, lat=1)

    async def write_bytes(self, base, b):
        b = bytes(b) + b'\0' * (-len(b) % 4)
        for i in range(0, len(b), 4):
            await self.write(base + i, int.from_bytes(b[i:i + 4], 'little'))

    async def read_bytes(self, base, n):
        out = bytearray()
        for i in range(0, n, 4):
            out += (await self.read(base + i)).to_bytes(4, 'little')
        return bytes(out[:n])

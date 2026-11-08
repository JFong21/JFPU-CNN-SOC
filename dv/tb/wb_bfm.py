"""Wishbone master BFM for accel_top's five windows, with the 1-cycle-ack check."""
from cocotb.triggers import RisingEdge, FallingEdge, ReadOnly

WINDOWS = {0x1: 'csr', 0x2: 'act0', 0x3: 'act1', 0x4: 'wbuf', 0x6: 'bias'}


class WbMaster:
    def __init__(self, dut):
        self.dut = dut
        for w in WINDOWS.values():
            getattr(dut, w + '_stb').value = 0
        dut.we.value = 0
        dut.sel.value = 0xF

    async def _xfer(self, adr, we, data=0, sel=0xF):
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
        assert getattr(d, win + '_ack').value == 1, f'no next-cycle ack from {win} at {adr:#x}'
        return getattr(d, win + '_dat').value.integer

    async def write(self, adr, data, sel=0xF):
        await self._xfer(adr, 1, data, sel)

    async def read(self, adr):
        return await self._xfer(adr, 0)

    async def write_bytes(self, base, b):
        b = bytes(b) + b'\0' * (-len(b) % 4)
        for i in range(0, len(b), 4):
            await self.write(base + i, int.from_bytes(b[i:i + 4], 'little'))

    async def read_bytes(self, base, n):
        out = bytearray()
        for i in range(0, n, 4):
            out += (await self.read(base + i)).to_bytes(4, 'little')
        return bytes(out[:n])

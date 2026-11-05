"""Banked activation buffer against a byte-array model.

Port B: random unaligned 8-byte reads and masked writes. Port A: 32-bit bus
words with every sel pattern. Both ports in the same cycle on disjoint bytes.
"""
import cocotb
from cocotb.triggers import RisingEdge, FallingEdge

from common import start_clock, seed, pack_bytes

SIZE = 8192


@cocotb.test()
async def test_random_ports(dut):
    rng = seed()
    await start_clock(dut)
    mem = bytearray(SIZE)
    dut.stb.value = 0
    dut.b_en.value = 0
    pend_a = pend_b = None
    sel_seen, off_seen = set(), set()
    for cyc in range(30000):
        # ---- pick this cycle's ops ----
        a_op = rng.choice([None, 'r', 'w', 'w'])
        b_op = rng.choice([None, 'r', 'w', 'w'])
        a_word = rng.randrange(SIZE // 4)
        a_bytes = set(range(4 * a_word, 4 * a_word + 4))
        while True:
            b_addr = rng.randrange(SIZE - 7)
            if not (set(range(b_addr, b_addr + 8)) & a_bytes) or a_op is None:
                break
        sel = rng.randrange(16)
        mask = rng.randrange(256)
        a_data = rng.randrange(1 << 32)
        b_data = [rng.randrange(256) for _ in range(8)]

        dut.stb.value = int(a_op is not None)
        dut.we.value = int(a_op == 'w')
        dut.adr.value = 0x12000000 | (4 * a_word)
        dut.dat_w.value = a_data
        dut.sel.value = sel
        dut.b_en.value = int(b_op is not None)
        dut.b_addr.value = b_addr
        dut.b_wmask.value = mask if b_op == 'w' else 0
        dut.b_wdata.value = pack_bytes(b_data)
        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)

        # ---- check last cycle's reads (data is valid now, one cycle later) ----
        if a_op is not None:
            assert dut.ack.value == 1
        if a_op == 'r':
            want = int.from_bytes(mem[4 * a_word:4 * a_word + 4], 'little')
            assert dut.dat_r.value.integer == want, f'A read {4*a_word:#x}'
        if b_op == 'r':
            want = int.from_bytes(mem[b_addr:b_addr + 8], 'little')
            assert dut.b_rdata.value.integer == want, f'B read {b_addr:#x}'
            off_seen.add(b_addr & 7)
        # ---- apply writes to the model ----
        if a_op == 'w':
            for i in range(4):
                if sel >> i & 1:
                    mem[4 * a_word + i] = (a_data >> (8 * i)) & 0xFF
            sel_seen.add(sel)
        if b_op == 'w':
            for i in range(8):
                if mask >> i & 1:
                    mem[b_addr + i] = b_data[i]
    assert len(sel_seen) == 16 and len(off_seen) == 8
    # sweep the whole buffer through port A and compare
    dut.b_en.value = 0
    dut.we.value = 0
    dut.stb.value = 1
    for w in range(SIZE // 4):
        dut.adr.value = 0x12000000 | (4 * w)
        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        assert dut.dat_r.value.integer == int.from_bytes(mem[4 * w:4 * w + 4], 'little')

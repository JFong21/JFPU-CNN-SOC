"""Image ROM: random reads over the whole 128 KB window.

The block runs on a synthetic image (rom_word() below, written by dv/Makefile) where
every word differs and none is 0; the fabric test reads the real mem/images.hex.

Words 0..19599 hold the 100 images (196 words each); everything above reads 0.
Reads go back to back or with gaps, and walk across image boundaries.
"""
import os
import sys

import cocotb
from cocotb.triggers import RisingEdge, FallingEdge

from common import start_clock, seed
from fcov import cov

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
WORDS = 19600
IMG_WORDS = 196


def rom_word(i):
    return ((i + 1) * 2654435761 ^ 0x5A5A5A5A) & 0xFFFFFFFF or 1


if __name__ == '__main__' and sys.argv[1:2] == ['--hex']:
    with open(sys.argv[2], 'w') as f:
        for i in range(WORDS):
            f.write(f'{rom_word(i):08x}\n')
    sys.exit(0)


@cocotb.test()
async def test_random_reads(dut):
    rng = seed()
    c = cov()
    rom = [rom_word(i) for i in range(WORDS)]
    dut.stb.value = 0
    await start_clock(dut)
    last = None
    plan = [0, WORDS - 1, WORDS, (1 << 15) - 1]
    for i in range(1, 100):
        plan += [IMG_WORDS * i - 1, IMG_WORDS * i]           # across each image boundary
    plan += [rng.choice([rng.randrange(WORDS), rng.randrange(WORDS, 1 << 15)]) for _ in range(20000)]
    for w in plan:
        idle = rng.random() < 0.2
        if idle:
            dut.stb.value = 0
            await RisingEdge(dut.clk)
            await FallingEdge(dut.clk)
        dut.stb.value = 1
        dut.adr.value = 0x15000000 | w << 2
        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        assert dut.ack.value == 1
        want = rom[w] if w < WORDS else 0
        assert dut.dat_r.value.integer == want, f'word {w}: {dut.dat_r.value.integer:#x} want {want:#x}'
        if w == 0: c.hit('rom:first')
        if w == WORDS - 1: c.hit('rom:last')
        if w >= WORDS: c.hit('rom:past_end')
        if w < IMG_WORDS: c.hit('rom:img_first')
        if WORDS - IMG_WORDS <= w < WORDS: c.hit('rom:img_last')
        if last is not None and not idle and w % IMG_WORDS == 0 and last == w - 1 and w < WORDS:
            c.hit('rom:img_boundary')
        last = w
    dut.stb.value = 0
    c.save()

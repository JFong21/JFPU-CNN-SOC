"""Shared helpers for the unit tests."""
import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge


def seed():
    s = int(os.environ.get('SEED') or random.randrange(1 << 30))
    cocotb.log.info(f'SEED={s}')
    return random.Random(s)


async def start_clock(dut, reset=True):
    cocotb.start_soon(Clock(dut.clk, 10, units='ns').start())
    if hasattr(dut, 'ui_clk'):          # the DDR2 builds: the MIG's ui_clk, 81.25 MHz
        cocotb.start_soon(Clock(dut.ui_clk, 12308, units='ps').start())
    if reset and hasattr(dut, 'rst_n'):
        dut.rst_n.value = 0
        for _ in range(3):
            await RisingEdge(dut.clk)
        dut.rst_n.value = 1
    await FallingEdge(dut.clk)


def s8(v):
    v &= 0xFF
    return v - 256 if v & 0x80 else v


def s32(v):
    v &= 0xFFFFFFFF
    return v - (1 << 32) if v & 0x80000000 else v


def pack_bytes(vals):
    """list of signed/unsigned bytes -> int, byte 0 in the low bits"""
    out = 0
    for i, v in enumerate(vals):
        out |= (int(v) & 0xFF) << (8 * i)
    return out


def unpack_bytes(v, n=8):
    return [s8(v >> (8 * i)) for i in range(n)]

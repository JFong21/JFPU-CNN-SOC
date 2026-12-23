"""cocotb tests of http_status alone: request matching, and every response byte against the
reference model (http/gen_rom.py render()) for values that exercise the number formatting:
zero, one digit, every width, the extremes of 32 bits, negative numbers of every length.

    make -C netstack/dv http
"""
import os
import random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "http"))
import gen_rom  # noqa: E402

SEED = int(os.environ.get("SEED", "1"))


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 20, "ns").start())
    dut.req_v.value = 0
    dut.req_first.value = 0
    dut.req_d.value = 0
    dut.go.value = 0
    dut.rsp_ready.value = 0
    dut.val.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


def pack(vals):
    return sum((v & 0xFFFFFFFF) << (32 * k) for k, v in enumerate(vals))


async def request(dut, segments, vals, rng, ready_prob=1.0):
    """send the request (a list of segments: req_first on each one's first byte), pulse go,
    collect the response. Values are held from before go to the end."""
    await FallingEdge(dut.clk)
    dut.val.value = pack(vals)
    for seg in segments:
        for k, b in enumerate(seg):
            await FallingEdge(dut.clk)
            dut.req_v.value = 1
            dut.req_first.value = int(k == 0)
            dut.req_d.value = b
            if rng.random() < 0.3:          # gaps between bytes are fine
                await FallingEdge(dut.clk)
                dut.req_v.value = 0
        await FallingEdge(dut.clk)
        dut.req_v.value = 0
    await FallingEdge(dut.clk)
    dut.go.value = 1
    await FallingEdge(dut.clk)
    dut.go.value = 0
    out = bytearray()
    held = None
    cycles = 0
    while True:
        await FallingEdge(dut.clk)
        dut.rsp_ready.value = int(rng.random() < ready_prob)
        await ReadOnly()
        cycles += 1
        assert cycles < 5000, "no response"
        v = int(dut.rsp_valid.value)
        if held is not None:
            assert v and (int(dut.rsp_data.value), int(dut.rsp_last.value)) == held, \
                "rsp_* changed while waiting for ready"
        if not v:
            assert int(dut.busy.value) == 1
            continue
        beat = (int(dut.rsp_data.value), int(dut.rsp_last.value))
        if int(dut.rsp_ready.value):
            held = None
            out.append(beat[0])
            if beat[1]:
                break
        else:
            held = beat
    await FallingEdge(dut.clk)
    dut.rsp_ready.value = 0
    await ReadOnly()
    assert int(dut.busy.value) == 0
    await FallingEdge(dut.clk)
    return bytes(out)


def interesting(rng):
    """values for all 16 fields: random magnitudes of every decimal length, both signs"""
    vals = []
    for f, name in enumerate(gen_rom.FIELDS):
        digits = rng.randint(1, 10)
        v = rng.randint(10 ** (digits - 1) if digits > 1 else 0, 10 ** digits - 1)
        if name in gen_rom.SIGNED:
            v = min(v, 2 ** 31 - 1)
            if rng.random() < 0.5:
                v = -v
        elif name not in ("uptime",):
            v &= 0xFFFF                   # 16-bit counters in a 5-wide field
        if name == "ptp_state":
            v = rng.randint(0, 3)
        vals.append(v & 0xFFFFFFFF)
    return vals


@cocotb.test()
async def test_pages(dut):
    """GET / and GET /json and a 404, with random values: byte for byte as the model says"""
    await setup(dut)
    rng = random.Random(SEED)
    reqs = [(b"GET / HTTP/1.1\r\nHost: 192.168.7.10\r\n\r\n", 0),
            (b"GET /json HTTP/1.1\r\n\r\n", 1),
            (b"GET /favicon.ico HTTP/1.1\r\n\r\n", 2)]
    for _ in range(6):
        for req, page in reqs:
            vals = interesting(rng)
            got = await request(dut, [req], vals, rng, ready_prob=rng.choice([1.0, 0.5]))
            want = gen_rom.render(page, vals)
            assert got == want, (page, got, want)
    assert int(dut.n_ok.value) == 12 and int(dut.n_404.value) == 6


@cocotb.test()
async def test_extremes(dut):
    """0, 9, 10, 99999 / 65535, 2^32 - 1 in uptime, -2^31 and 2^31 - 1 in the signed fields,
    -1 (a '-' right before the last digit)"""
    await setup(dut)
    rng = random.Random(SEED)
    cases = [
        [0] * 16,
        [9] * 16,
        [10] * 16,
        [0xFFFFFFFF, *([0xFFFF] * 10), 0x80000000, 0x7FFFFFFF, 0xFFFFFFFF, 3, 0xFFFF],
        [4294967295, *([65535] * 10), (-1) & 0xFFFFFFFF, (-10) & 0xFFFFFFFF, (-999999999) & 0xFFFFFFFF, 0, 0],
        [1000000000, *([10000] * 10), 1000000000, (-1000000000) & 0xFFFFFFFF, 1, 1, 1],
    ]
    for vals in cases:
        for page, req in ((0, b"GET / "), (1, b"GET /json ")):
            got = await request(dut, [req], vals, rng)
            assert got == gen_rom.render(page, vals), (vals, got)
    j = gen_rom.render(1, cases[4]).split(b"\r\n\r\n", 1)[1]
    import json
    d = json.loads(j)                     # leading spaces are JSON whitespace: it parses
    assert d["ptp_offset_ns"] == -1 and d["ptp_ppb"] == -999999999 and d["uptime"] == 4294967295


@cocotb.test()
async def test_matching(dut):
    """only the request line's start matters: near misses get the 404, a request split over
    segments counts from the last segment's first byte, and a short one is a 404"""
    await setup(dut)
    rng = random.Random(SEED)
    vals = interesting(rng)
    cases = [
        ([b"GET / "], 0), ([b"GET /json "], 1), ([b"GET /index.html HTTP/1.1"], 2),
        ([b"GET /"], 2),                  # too short to see the space
        ([b"GET /jsonx "], 2), ([b"get / "], 2), ([b"POST / HTTP/1.1"], 2), ([b"HEAD / "], 2),
        ([b"GET /js"], 2), ([b"x"], 2),
        ([b"POST / ", b"GET / HTTP/1.1"], 0),     # each segment starts again
        ([b"GET / ", b"junk"], 2),
        ([b"GET /json?x=1 "], 2),
    ]
    for segs, page in cases:
        got = await request(dut, segs, vals, rng)
        assert got == gen_rom.render(page, vals), (segs, page, got[:20])

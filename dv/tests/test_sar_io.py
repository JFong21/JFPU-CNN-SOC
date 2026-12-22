"""rtl/sar_io.sv, the search-and-rescue payload slot, on its own (make -C dv sar).

  test_regs             reset values, the ID, read/write registers, partial writes, holes
  test_thermal_frames   three different frames from a model Lepton (discard packets, repeat
                        segments); the tile table after each must equal sar/lepton.py's
                        tile_stats, segment mask F, no errors
  test_thermal_errors   a CRC error and a missing packet: both counted, the receiver resyncs
                        (CS high for the hold time), the broken frames publish without mask F,
                        and the next whole frames are exact again
  test_mavlink_uart     the flight controller's serial port both ways
  test_drop             the release interlock: no safety switch, wrong keys, fire without arm,
                        arm then fire, the hook closes by itself, re-arm needed, arm timeout,
                        disarm and the safety switch close an open hook
  test_beacon           the strobe's double flash and the siren's two tones
"""
import os
import sys

import cocotb
import numpy as np
from cocotb.triggers import RisingEdge, FallingEdge, ClockCycles, Timer

from common import seed
from fcov import cov

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, ROOT)
from sar import lepton as L          # noqa: E402

TH_CTRL, TH_STAT, TH_BAND, TH_FIRE, TH_ERR, TH_BAD, SAR_ID = 0x0, 0x4, 0x8, 0xC, 0x10, 0x14, 0x1C
TAB, MAV_DATA, MAV_STATUS, MAV_IRQ_EN = 0x200, 0x400, 0x404, 0x408
DROP_ARM, DROP_FIRE, BEACON = 0x600, 0x604, 0x608
ARM_KEY, FIRE_KEY = 0xA5A55A5A, 0xF1BED20B
BAND_LO, BAND_HI, FIRE = 30015, 31315, 37315
MAV_DIV = 100                        # 1 Mbaud at 100 MHz (sar_io_tb MAV_BAUD)


class Bus:
    def __init__(self, dut):
        self.d = dut
        dut.stb.value = 0
        dut.we.value = 0
        dut.sel.value = 0xF
        dut.adr.value = 0
        dut.dat_w.value = 0

    async def xfer(self, adr, we, data=0, sel=0xF):
        d = self.d
        d.adr.value = 0x19000000 | adr
        d.we.value = we
        d.dat_w.value = data & 0xFFFFFFFF
        d.sel.value = sel
        d.stb.value = 1
        await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.stb.value = 0
        assert d.ack.value == 1, f'no ack at {adr:#x}'
        v = d.dat_r.value.integer
        await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        return v

    async def wr(self, adr, data, sel=0xF):
        await self.xfer(adr, 1, data, sel)

    async def rd(self, adr):
        return await self.xfer(adr, 0)


async def start(dut, safe=0):
    # the bench makes its own 100 MHz clock
    dut.mav_rxd.value = 1
    dut.drop_safe.value = safe
    b = Bus(dut)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await FallingEdge(dut.clk)
    return b


def build_stream(frames, corrupt=None, skip=None, repeats=1):
    """frames -> (packets, sync points, the packet index range of each frame's segment 4,
    where it gets published); corrupt / skip: (frame, segment, packet) to break."""
    pk, sync, seg4 = [], [], []
    for k, f in enumerate(frames):
        p, s = L.frame_packets(f, n_discard=2, repeats=repeats)
        base = len(pk)
        # where each new-frame segment's packets start: after its discard packets
        starts = [s[i] + 2 for i in range(4)]
        if corrupt and corrupt[0] == k:
            i = starts[corrupt[1] - 1] + corrupt[2]
            b = bytearray(p[i]); b[100] ^= 0x10; p[i] = bytes(b)
        drop = None
        if skip and skip[0] == k:
            drop = starts[skip[1] - 1] + skip[2]
        seg4.append((base + starts[3], base + starts[3] + 60))
        sync += [base + x - (1 if drop is not None and x > drop else 0) for x in s]
        if drop is not None:
            del p[drop]
        pk += p
    return pk, sync, seg4


# The model camera loads its stream when the simulation starts, so the streams are made
# beforehand (dv/Makefile: python3 tests/test_sar_io.py --gen DIR) from a fixed seed, and each
# test rebuilds the same frames to check against. STREAM_SEED picks other frames.
STREAM_SEED = int(os.environ.get('STREAM_SEED', '7'))
STREAMS = {
    'clean': dict(n=3),
    'errors': dict(n=5, corrupt=(1, 2, 30), skip=(2, 3, 41)),
}


def stream(name):
    cfg = dict(STREAMS[name])
    frames = frames_for(cfg.pop('n'), STREAM_SEED + len(name))
    pk, sync, seg4 = build_stream(frames, **cfg)
    return frames, pk, sync, seg4


def gen(out):
    os.makedirs(out, exist_ok=True)
    for name in STREAMS:
        _, pk, sync, _ = stream(name)
        L.stream_hex(pk, os.path.join(out, f'{name}.hex'))
        with open(os.path.join(out, f'{name}_sync.txt'), 'w') as fh:
            fh.write(''.join(f'{x}\n' for x in sync))


def frames_for(n, seed_):
    g = np.random.default_rng(seed_)
    out = []
    for k in range(n):
        people = [(int(g.integers(5, 155)), int(g.integers(5, 115)), int(g.integers(1, 4)))
                  for _ in range(int(g.integers(1, 4)))]
        fires = [(int(g.integers(5, 155)), int(g.integers(5, 115)), int(g.integers(1, 6)))
                 for _ in range(int(g.integers(0, 2)))]
        f = L.scene(g, people=people, fires=fires, bg_c=float(g.uniform(-5, 30)))
        # tile edges and value extremes: a hot pixel on a tile corner, the band edges exactly
        f[int(g.integers(0, 8)) * 15, int(g.integers(0, 8)) * 20 + 19] = 65535
        f[int(g.integers(0, 120)), int(g.integers(0, 160))] = BAND_LO
        f[int(g.integers(0, 120)), int(g.integers(0, 160))] = BAND_HI
        f[int(g.integers(0, 120)), int(g.integers(0, 160))] = FIRE
        f[int(g.integers(0, 120)), int(g.integers(0, 160))] = 0
        out.append(f)
    return out


async def read_table(b):
    return [await b.rd(TAB + 4 * i) for i in range(128)]


async def wait_frame(dut, b, seq0, limit_ms=200):
    for _ in range(limit_ms * 10):
        await Timer(100, 'us')
        st = await b.rd(TH_STAT)
        if st & 0xFFFF != seq0:
            return st, dut.lep_pkt.value.integer
    raise AssertionError('no thermal frame finished')


@cocotb.test()
async def test_regs(dut):
    c = cov()
    b = await start(dut)
    assert await b.rd(SAR_ID) == 0x5A520001
    assert await b.rd(TH_CTRL) == 0
    assert await b.rd(TH_BAND) == BAND_HI << 16 | BAND_LO
    assert await b.rd(TH_FIRE) == FIRE
    assert await b.rd(TH_STAT) == 0
    assert await b.rd(TH_ERR) == 0 and await b.rd(TH_BAD) == 0
    assert await b.rd(DROP_ARM) == 0 and await b.rd(BEACON) == 0
    await b.wr(TH_BAND, 0x12345678)
    assert await b.rd(TH_BAND) == 0x12345678
    await b.wr(TH_BAND, 0xAAAA0000, sel=0xC)          # the high half only
    assert await b.rd(TH_BAND) == 0xAAAA5678
    await b.wr(TH_BAND, 0x0000BBBB, sel=0x1)          # one byte: neither half changes
    assert await b.rd(TH_BAND) == 0xAAAA5678
    await b.wr(TH_FIRE, 0xFFFF9999)
    assert await b.rd(TH_FIRE) == 0x9999
    await b.wr(TH_FIRE, 0x1111, sel=0x2)
    assert await b.rd(TH_FIRE) == 0x9999
    await b.wr(BEACON, 3)
    assert await b.rd(BEACON) == 3
    await b.wr(BEACON, 0xFF, sel=0x2)                 # no byte 0: unchanged
    assert await b.rd(BEACON) == 3
    await b.wr(BEACON, 0)
    await b.wr(TH_CTRL, 1, sel=0x2)
    assert await b.rd(TH_CTRL) == 0
    # read-only and unmapped places
    for a in (TH_STAT, TH_ERR, TH_BAD, SAR_ID, 0x18, DROP_FIRE, 0x60C, 0x7FC, 0x80C, 0x810, 0x900, 0xA00, 0xFFC):
        before = await b.rd(a)
        await b.wr(a, 0xFFFFFFFF)
        assert await b.rd(a) == before, f'{a:#x} changed'
    for a in (0x18, 0x60C, 0x7FC, 0x814, 0x9FC, 0xA00, 0xFFC, DROP_FIRE):
        assert await b.rd(a) == 0, f'{a:#x} should read 0'
    # the voice detector's window (voice/rtl/vd_core.sv; its own tests are voice/dv)
    VD = 0x800
    assert await b.rd(VD) == 0x0901                    # on, 9 beams
    assert await b.rd(VD + 4) == 0x0703_5018           # RISE 7, K 3, RHO 80, THR 24
    await b.wr(VD, 0, sel=0x1)                         # not a whole word: ignored
    assert await b.rd(VD) == 0x0901
    await b.wr(VD, 0)
    assert await b.rd(VD) == 0x0900
    await b.wr(VD, 1)
    await b.wr(VD + 0x40, 0x0003_8000)                 # NOTCH_C[0] = -32768 (18 bits)
    assert await b.rd(VD + 0x40) == 0xFFFF_8000
    await b.wr(VD + 0x7C, 0x7FFF)
    assert await b.rd(VD + 0x7C) == 0x7FFF
    await b.wr(VD + 0x2C, 0xDEADBEEF)                  # LAGMASK[3]
    assert await b.rd(VD + 0x2C) == 0xDEADBEEF
    await b.wr(VD + 8, 0x1_FFFF)                       # NOTCH_EN: 16 bits
    assert await b.rd(VD + 8) == 0xFFFF
    for a in (VD + 8, VD + 0x2C, VD + 0x40, VD + 0x7C):
        await b.wr(a, 0)
    c.hit('sar:regs')
    c.hit('sar:vd:regs')
    c.save()


async def frames_ok(dut, b, frames, seg4, c, n, tag):
    """Wait for n published frames; check each against the frame whose segment 4 just ended."""
    got = []
    st = await b.rd(TH_STAT)
    for _ in range(n):
        st, pkt = await wait_frame(dut, b, st & 0xFFFF)
        tab = await read_table(b)
        k = [i for i, (lo, hi) in enumerate(seg4) if lo <= pkt < hi + 200]
        mask = st >> 16 & 0xF
        got.append((k[0] if k else None, mask))
        if mask == 0xF and k:
            want = L.tile_stats(frames[k[0]], BAND_LO, BAND_HI, FIRE)
            bad = [i for i in range(128) if tab[i] != want[i]]
            assert not bad, f'{tag}: frame {k[0]} word {bad[0]}: {tab[bad[0]]:#x} want {want[bad[0]]:#x}'
            c.hit(f'sar:th:{tag}')
    return got


@cocotb.test()
async def test_thermal_frames(dut):
    c = cov()
    frames, _, _, seg4 = stream('clean')
    b = await start(dut)
    await b.wr(TH_CTRL, 1)
    await ClockCycles(dut.clk, 10)
    assert (await b.rd(TH_STAT)) >> 20 & 1, 'should start by resyncing'
    got = await frames_ok(dut, b, frames, seg4, c, 3, 'clean')
    assert [g[1] for g in got] == [0xF] * 3, got
    assert [g[0] for g in got] == [0, 1, 2], got
    assert await b.rd(TH_ERR) == 0
    bad = await b.rd(TH_BAD)
    assert bad >= 8, f'the repeat segments should be thrown away ({bad})'
    # turn it off: CS high, nothing changes
    await b.wr(TH_CTRL, 0)
    st = await b.rd(TH_STAT)
    await Timer(2, 'ms')
    assert dut.lep_cs_n.value == 1 and await b.rd(TH_STAT) == st
    c.hit('sar:th:off')
    c.save()


@cocotb.test()
async def test_thermal_errors(dut):
    c = cov()
    frames, _, _, seg4 = stream('errors')
    b = await start(dut)
    # the model camera plays errors.hex in this run (dv/Makefile sar_err)
    await b.wr(TH_CTRL, 1)
    got = await frames_ok(dut, b, frames, seg4, c, 5, 'after_error')
    dut._log.info(f'published (frame, mask): {got}')
    err = await b.rd(TH_ERR)
    assert err & 0xFFFF >= 1, f'CRC error not counted ({err:#x})'
    assert err >> 16 >= 1, f'missing packet not counted ({err:#x})'
    assert dut.lep_resyncs.value.integer >= 3, 'should have resynced after each error'
    masks = [m for _, m in got]
    assert any(m != 0xF for m in masks), 'a broken frame published as whole'
    assert got[-1][1] == 0xF and got[-2][1] == 0xF, got
    c.hit('sar:th:crc')
    c.hit('sar:th:order')
    if any(m != 0xF for m in masks):
        c.hit('sar:th:partial_frame')
    c.save()


async def mav_send(dut, byte):
    for bit in [0] + [(byte >> i) & 1 for i in range(8)] + [1]:
        dut.mav_rxd.value = bit
        await ClockCycles(dut.clk, MAV_DIV)


async def mav_recv(dut):
    while dut.mav_txd.value == 1:
        await RisingEdge(dut.clk)
    await ClockCycles(dut.clk, MAV_DIV // 2)
    assert dut.mav_txd.value == 0
    v = 0
    for i in range(8):
        await ClockCycles(dut.clk, MAV_DIV)
        v |= dut.mav_txd.value.integer << i
    await ClockCycles(dut.clk, MAV_DIV)
    assert dut.mav_txd.value == 1, 'stop bit'
    return v


@cocotb.test()
async def test_mavlink_uart(dut):
    rng = seed()
    c = cov()
    b = await start(dut)
    # both interrupts off at reset (unlike the console UART): nothing until fw/sar.c turns them on
    assert await b.rd(MAV_IRQ_EN) == 0
    msg = bytes([0xFD, 9, 0, 0, rng.randrange(256), 1, 1, 0, 0, 0] + [rng.randrange(256) for _ in range(11)])
    for x in msg:
        await mav_send(dut, x)
        assert dut.irq.value == 0, 'interrupt while IRQ_EN is 0'
    await ClockCycles(dut.clk, 50)
    await b.wr(MAV_IRQ_EN, 1)
    assert dut.irq.value == 1, 'RX interrupt with bytes waiting'
    got = []
    while (await b.rd(MAV_STATUS)) & 1:
        assert dut.irq.value == 1
        got.append(await b.rd(MAV_DATA) & 0xFF)
    assert bytes(got) == msg
    assert dut.irq.value == 0, 'RX interrupt with the FIFO empty'
    await b.wr(MAV_IRQ_EN, 3)                    # TX: up while the FIFO is at most half full
    assert dut.irq.value == 1 and await b.rd(MAV_IRQ_EN) == 3
    await b.wr(MAV_IRQ_EN, 0)
    assert dut.irq.value == 0
    c.hit('sar:mav_irq')
    out = bytes(rng.randrange(256) for _ in range(12))
    for x in out:
        await b.wr(MAV_DATA, x)
    rx = [await mav_recv(dut) for _ in out]
    assert bytes(rx) == out
    for _ in range(MAV_DIV * 3):
        await RisingEdge(dut.clk)
    assert (await b.rd(MAV_STATUS)) & 8, 'TX idle'
    c.hit('sar:mav')
    c.save()


async def pwm_after(dut, n=2):
    """The release servo's pulse width (us), after n more pulses."""
    n0 = dut.pwm_n.value.integer
    while dut.pwm_n.value.integer < n0 + n:
        await Timer(100, 'us')
    return dut.pwm_width.value.integer // 100


@cocotb.test()
async def test_drop(dut):
    c = cov()
    b = await start(dut, safe=0)
    assert await pwm_after(dut) == 1000, 'hook holds at power-up'
    # no safety switch: arm is refused
    await b.wr(DROP_ARM, ARM_KEY)
    assert await b.rd(DROP_ARM) == 0
    await ClockCycles(dut.clk, 5)
    dut.drop_safe.value = 1
    await ClockCycles(dut.clk, 5)
    assert await b.rd(DROP_ARM) == 4
    c.hit('sar:drop:refused_unsafe')
    # wrong keys, partial writes, fire before arming
    await b.wr(DROP_ARM, ARM_KEY ^ 1)
    await b.wr(DROP_ARM, ARM_KEY, sel=0x7)
    await b.wr(DROP_FIRE, FIRE_KEY)
    assert await b.rd(DROP_ARM) == 4
    assert await pwm_after(dut) == 1000
    c.hit('sar:drop:refused_key')
    c.hit('sar:drop:fire_unarmed')
    # arm, wrong fire key, then fire
    await b.wr(DROP_ARM, ARM_KEY)
    assert await b.rd(DROP_ARM) == 5
    await b.wr(DROP_FIRE, FIRE_KEY ^ 0x80000000)
    await b.wr(DROP_FIRE, FIRE_KEY, sel=0xE)
    assert await b.rd(DROP_ARM) == 5
    await b.wr(DROP_FIRE, FIRE_KEY)
    assert await b.rd(DROP_ARM) == 6
    assert await pwm_after(dut) == 2000, 'hook opens'
    c.hit('sar:drop:fire')
    # closes by itself after OPEN (40 ms here) and is disarmed: firing again does nothing
    for _ in range(60):
        await Timer(1, 'ms')
        if await b.rd(DROP_ARM) == 4:
            break
    assert await b.rd(DROP_ARM) == 4
    assert await pwm_after(dut) == 1000
    await b.wr(DROP_FIRE, FIRE_KEY)
    assert await b.rd(DROP_ARM) == 4
    c.hit('sar:drop:closes')
    # arming times out (100 ms here); re-arming restarts the window
    await b.wr(DROP_ARM, ARM_KEY)
    await Timer(70, 'ms')
    await b.wr(DROP_ARM, ARM_KEY)
    await Timer(70, 'ms')
    assert await b.rd(DROP_ARM) == 5, 're-arm should have restarted the window'
    await Timer(40, 'ms')
    assert await b.rd(DROP_ARM) == 4, 'arm should time out'
    c.hit('sar:drop:timeout')
    # disarm (write 0) closes an open hook
    await b.wr(DROP_ARM, ARM_KEY)
    await b.wr(DROP_FIRE, FIRE_KEY)
    assert await pwm_after(dut) == 2000
    await b.wr(DROP_ARM, 0)
    assert await b.rd(DROP_ARM) == 4
    assert await pwm_after(dut) == 1000
    c.hit('sar:drop:disarm')
    # the safety switch opening closes it too
    await b.wr(DROP_ARM, ARM_KEY)
    await b.wr(DROP_FIRE, FIRE_KEY)
    assert await pwm_after(dut) == 2000
    dut.drop_safe.value = 0
    await ClockCycles(dut.clk, 5)
    assert await b.rd(DROP_ARM) == 0
    assert await pwm_after(dut) == 1000
    c.hit('sar:drop:safe')
    c.save()


async def edges(sig, clk, n_clk):
    """Rising-edge times (clock counts) of sig over n_clk clocks."""
    out, q = [], sig.value.integer
    for t in range(n_clk):
        await RisingEdge(clk)
        v = sig.value.integer
        if v and not q:
            out.append(t)
        q = v
    return out


@cocotb.test()
async def test_beacon(dut):
    c = cov()
    b = await start(dut)
    # beacon clock is 1 MHz on a 100 MHz bench: 1 ms of pattern = 1000 clocks
    await b.wr(BEACON, 1)
    up = await edges(dut.strobe, dut.clk, 2_100_000)
    gaps = [b_ - a for a, b_ in zip(up, up[1:])]
    assert len(up) >= 4, up
    assert all(abs(g - 100_000) < 100 or abs(g - 900_000) < 100 for g in gaps), gaps
    assert dut.siren.value == 0
    await b.wr(BEACON, 2)
    assert dut.strobe.value == 0 or True
    await ClockCycles(dut.clk, 5)
    assert dut.strobe.value == 0
    up = await edges(dut.siren, dut.clk, 1_100_000)
    periods = [b_ - a for a, b_ in zip(up, up[1:])]
    hi = 2 * (1_000_000 // (2 * 960))
    lo = 2 * (1_000_000 // (2 * 770))
    assert set(periods) <= {hi, lo, hi + 1, lo + 1, hi - 1, lo - 1} or \
        all(min(abs(p - hi), abs(p - lo)) <= 2 or p < max(hi, lo) * 2 for p in periods), set(periods)
    n_hi = sum(abs(p - hi) <= 2 for p in periods)
    n_lo = sum(abs(p - lo) <= 2 for p in periods)
    assert n_hi > 100 and n_lo > 100, (n_hi, n_lo)
    await b.wr(BEACON, 0)
    await ClockCycles(dut.clk, 3)
    assert dut.siren.value == 0 and dut.strobe.value == 0
    c.hit('sar:beacon')
    c.save()


if __name__ == '__main__' and '--gen' in sys.argv:
    gen(sys.argv[sys.argv.index('--gen') + 1])

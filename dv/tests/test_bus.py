"""soc_bus decode and response muxing, with reactive slave models (slot 8 only in BIG, or in the
keyword-spotting build, KWS=1, where it is kws_io's 4 KB window; bus_kws runs that map).

Constrained-random requests: weighted between every window (first, last, random
word), the hole above every window, the empty slots and random addresses;
reads and writes, back-to-back or with idle cycles, and stb without cyc. Each slave
model acks the cycle after its strobe (in BIG, the second cycle for a read of one of the big
memories, as accel_top and video_eth do) with a tag built from its index and the
address, so a response from the wrong slave, a missing ack, a double ack or the
wrong default data is caught. The master side follows the core: one request at a time.
soc_bus makes the master's ack from its own copy of those latencies (slow_rd), so the
models' latencies are written out here independently (slow_read). wb_checker's SVAs and
soc_bus's own predicted-vs-slaves check run alongside.
"""
import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, Timer

from common import start_clock, seed
from fcov import cov, sample_bus, bus_target, SLAVES, SLAVES_BIG, WIN_BITS, WIN_BITS_BIG


def big(dut):
    return int(dut.BIG.value) == 1


def kws(dut):
    return int(dut.KWS.value) == 1


KWS_SLAVES = SLAVES + ['kws']
KWS_WIN = WIN_BITS + [12]


def kws_target(adr):
    """The KWS build's decode: the base map plus kws_io's 4 KB in slot 8."""
    slot, off = (adr >> 24) & 0xF, adr & 0xFFFFFF
    if slot < len(KWS_WIN) and off >> KWS_WIN[slot] == 0:
        return KWS_SLAVES[slot]
    return 'default'


def slow_read(adr, tgt, we, big):
    """BIG: a read of the act buffers, the weight or bias buffer, or video_eth's frame, RX or TX
    RAM (the video slot's 0x00000-0x3FFFF, 0xA0000-0xDFFFF) is acked on the second cycle."""
    if not big or we:
        return False
    if tgt in ('act0', 'act1', 'wbuf', 'bias'):
        return True
    off = adr & 0xFFFFF
    return tgt == 'rom' and (off < 0x40000 or 0xA0000 <= off < 0xE0000)


def tag(i, adr):
    return ((i + 1) << 28 | (adr * 2654435761 >> 4)) & 0xFFFFFFFF


def pick_adr(rng, wb=WIN_BITS):
    slot = rng.randrange(16)
    r = rng.random()
    N = len(wb)
    if slot < N and r < 0.75:
        top = (1 << wb[slot]) - 4
        off = rng.choice([0, top, rng.randrange(0, top + 4, 4)])
    elif slot < N:
        lo = 1 << wb[slot]                   # above the window: right at its end too
        off = rng.choice([lo, lo + 4 * rng.randrange(lo // 4), rng.randrange(lo, 1 << 24, 4)])     # above the window
    else:
        off = rng.randrange(0, 1 << 24, 4)
    return 0x10000000 | slot << 24 | off


@cocotb.test()
async def test_random(dut):
    rng = seed()
    c = cov()
    B = big(dut)
    KW = kws(dut)
    wb = WIN_BITS_BIG if B else KWS_WIN if KW else WIN_BITS
    names = SLAVES_BIG if B else KWS_SLAVES if KW else SLAVES
    dut._log.info(f'BIG={int(B)} KWS={int(KW)}')
    n_kws = 0
    dut.m_cyc.value = 0
    dut.m_stb.value = 0
    dut.s_ack.value = 0
    dut.s_dat_flat.value = 0
    await start_clock(dut)
    prev = None
    pending = None                 # (address, expected slave, cycles to its ack: 1 or 2)
    n_slow = 0
    for _ in range(30000):
        kind = rng.choices(['req', 'idle', 'stb_only'], [80, 15, 5])[0]
        acking = pending is not None and pending[2] == 1
        if pending is not None and not acking:
            kind = rng.choice(['idle', 'stb_only'])    # one request at a time, as the core does
        adr = pick_adr(rng, wb)
        we = rng.randrange(2)
        dut.m_adr.value = adr
        dut.m_we.value = we
        dut.m_cyc.value = int(kind != 'stb_only' and (kind == 'req' or rng.random() < 0.5))
        dut.m_stb.value = int(kind != 'idle')
        # slave models: answer last cycle's strobe
        dat = 0
        ack = 0
        if acking and pending[1] != 'default':
            i = names.index(pending[1])
            ack = 1 << i
            dat = tag(i, pending[0]) << (32 * i)
        dut.s_ack.value = ack
        dut.s_dat_flat.value = dat
        # combinational: the strobes for this request, the response for the last
        await Timer(1, units='ns')
        tgt = kws_target(adr) if KW else bus_target(adr, B)[0]
        n_kws += KW and kind == 'req' and tgt == 'kws'
        req = kind == 'req'
        want_stb = (1 << names.index(tgt)) if req and tgt != 'default' else 0
        assert dut.s_stb.value.integer == want_stb, f'{adr:#x}: s_stb {dut.s_stb.value} want {want_stb:08b}'
        if acking:
            assert dut.m_ack.value == 1, f'no ack for {pending[0]:#x}'
            want = 0xDEADBEEF if pending[1] == 'default' else tag(names.index(pending[1]), pending[0])
            assert dut.m_dat_r.value.integer == want, f'{pending[0]:#x} ({pending[1]}): read {dut.m_dat_r.value.integer:#x}'
        else:
            assert dut.m_ack.value == 0, 'ack without a request'
        if kind == 'stb_only':
            if not B:
                c.hit('bus:stb_without_cyc')
        if req and not KW:              # (the KWS map has no bins of its own: it is the base map's)
            prev = sample_bus(c, adr, we, prev, B)
        else:
            prev = None
        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        if pending is not None and not acking:
            pending = (pending[0], pending[1], 1)
        elif req:
            slow = slow_read(adr, tgt, we, B)
            n_slow += slow
            pending = (adr, tgt, 2 if slow else 1)
        else:
            pending = None
    if B:
        assert n_slow > 1000, n_slow
    if KW:
        assert n_kws > 1000, n_kws
    else:
        c.save()

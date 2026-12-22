"""video_eth against a bit-level RMII model of the PHY: real frames in, real frames out.

  test_video_frame    a whole frame in packets lands in the RAM, FRAME_READY fires once
  test_bad_fcs        a corrupted packet is counted bad and its frame never completes
  test_toggling_dv    CRS_DV toggling at the end of a frame, as the LAN8720 does
  test_other_frame    a non-video frame (ARP) waits in the RX RAM until cleared
  test_tx             TX RAM out on the wire with preamble, padding and a correct FCS
  test_bus            frame RAM read/write from the bus, the PHY management register
  test_frames_back_to_back, test_video_edges, test_not_video, test_rx_errors,
  test_reset_mid_frame, test_tx_more, test_regs: the corner cases, one fcov bin each
  (dv/tb/fcov.py, group eth)
  test_sender_with_chatter, test_long_frame, test_same_id_again: from the design review
  test_sender_bits, test_big_packets, test_datagram_checks, test_preamble, test_count_wrap,
  test_status_races, test_reset_every_state, test_fsm_transitions: the last coverage holes

The toplevel is dv/tb/video_eth_tb.sv: video_eth, its clocks, and a PHY model that sends a
whole frame per await (phy_send). send() uses it when it's there and drives the pins itself
when it isn't (test_det_soc imports send() for the whole SoC). make video_eth runs the 100 MHz
bus build, make video_eth_50 the 50 MHz one with eth_clk 3 ns out of phase.
"""
import random
import struct
import zlib

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, ReadOnly, Timer, Edge
import cocotb.utils

from common import seed
from fcov import cov

BASE, REGS, RXRAM, TXRAM = 0x15000000, 0x15080000, 0x150A0000, 0x150C0000
FRAME_BYTES = 57600


async def setup(dut, clk_ns=10, eth_phase_ns=0):
    """clk_ns 10 is the 100 MHz build, 20 the 50 MHz one (build.tcl -clk_mhz 50); eth_clk is
    always 50 MHz, eth_phase_ns late against clk"""
    if not fast(dut):                    # video_eth_tb makes its own clocks
        cocotb.start_soon(Clock(dut.clk, clk_ns, units='ns').start())
        if eth_phase_ns:
            await Timer(eth_phase_ns, units='ns')
        cocotb.start_soon(Clock(dut.eth_clk, 20, units='ns').start())
    else:
        dut.phy_go.value = 0
        dut.phy_reps.value = 1
        dut.phy_len.value = 0
        dut.phy_pre.value = 32
        dut.phy_gap.value = 8
        dut.phy_toggle_end.value = 0
        dut._phy_loaded = None
    dut.rst_n.value = 0
    dut.stb.value = 0
    dut.rmii_crs_dv.value = 0
    dut.rmii_rxd.value = 0
    dut.mdio_i.value = 1
    for _ in range(4):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await FallingEdge(dut.clk)


async def xfer(dut, adr, we=0, data=0, sel=0xF):
    """One bus access. A RAM read is acked on the second cycle (registered read data), the
    rest on the next; stb is up for one cycle only, and the address wanders while the
    master waits, as the core's does (its MEM stage already holds the next instruction)."""
    dut.adr.value = adr
    dut.we.value = we
    dut.dat_w.value = data
    dut.sel.value = sel
    dut.stb.value = 1
    off = adr & 0xFFFFF
    ram = off >> 18 == 0 or off >> 17 in (5, 6)          # frame, RX or TX RAM
    lat = 2 if ram and not we else 1
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.stb.value = 0
    for waited in range(1, lat):
        assert dut.ack.value == 0, f'{adr:#x} acked after {waited} cycle(s), expected {lat}'
        dut.adr.value = _junk.randrange(1 << 32)
        dut.we.value = _junk.randrange(2)
        cov().hit('eth:mem:adr_between_reads')
        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
    assert dut.ack.value == 1, f'no ack for {adr:#x} after {lat} cycle(s)'
    v = dut.dat_r.value.integer
    # the bus address is a don't-care between transfers, and the core's changes every cycle
    dut.adr.value = _junk.randrange(1 << 32)
    return v


_junk = random.Random(5)


async def rd(dut, adr):
    return await xfer(dut, adr)


async def wr(dut, adr, data):
    await xfer(dut, adr, 1, data)


def eth(dst, src, etype, payload, good=True):
    f = dst + src + etype + payload
    f += b'\0' * max(0, 60 - len(f))
    fcs = zlib.crc32(f)
    return f + struct.pack('<I', fcs ^ (0 if good else 1))


def video_packet(frame_id, off, px, good=True, port=5005):
    app = b'VF' + struct.pack('<HI', frame_id, off) + px
    udp = struct.pack('>HHHH', 6000, port, 8 + len(app), 0) + app
    ip = bytes([0x45, 0]) + struct.pack('>H', 20 + len(udp)) + bytes(5) + bytes([17]) + bytes(2) + \
        bytes([192, 168, 7, 1]) + bytes([192, 168, 7, 2]) + udp
    return eth(b'\xaa' * 6, b'\x11\x22\x33\x44\x55\x66', b'\x08\x00', ip, good)


def fast(dut):
    return hasattr(dut, 'phy_go')        # dv/tb/video_eth_tb.sv: the PHY model is there


async def phy_send(dut, frame, toggle_end=False, pre=32, reps=1, gap=8):
    """the same dibits as send(), from the PHY model in video_eth_tb.sv: one await a frame"""
    if dut._phy_loaded != frame:
        words = frame + bytes(-len(frame) % 4)
        for i in range(0, len(words), 4):
            dut.phy_mem[i // 4].value = int.from_bytes(words[i:i + 4], 'little')
        dut._phy_loaded = frame
    dut.phy_len.value = len(frame)
    dut.phy_pre.value = pre
    dut.phy_gap.value = gap
    dut.phy_reps.value = reps
    dut.phy_toggle_end.value = int(toggle_end)
    dut.phy_go.value = 1 - dut.phy_go.value.integer
    await FallingEdge(dut.eth_clk)
    await FallingEdge(dut.eth_clk)
    if dut.phy_busy.value == 1:
        await FallingEdge(dut.phy_busy)
    await FallingEdge(dut.clk)


async def send(dut, frame, toggle_end=False):
    """dibits on the eth_clk falling edge, as the PHY's outputs change away from our sampling edge"""
    if fast(dut):
        return await phy_send(dut, frame, toggle_end)
    bits = [1] * 31 + [3]                # preamble and SFD, in dibits
    for b in frame:
        bits += [(b >> s) & 3 for s in (0, 2, 4, 6)]
    n = len(bits)
    for i, d in enumerate(bits):
        await FallingEdge(dut.eth_clk)
        dv = 1
        if toggle_end and n - i <= 12:
            dv = (n - i) % 2 == 0 and 1 or 0     # low on a nibble's first dibit, high on its second
            dv = 0 if (n - i) % 2 == 0 else 1
        dut.rmii_crs_dv.value = dv
        dut.rmii_rxd.value = d
    await FallingEdge(dut.eth_clk)
    dut.rmii_crs_dv.value = 0
    dut.rmii_rxd.value = 0
    for _ in range(8):
        await FallingEdge(dut.eth_clk)
    await FallingEdge(dut.clk)


async def send_frame(dut, frame_id, px, chunk=1400, **kw):
    for off in range(0, len(px), chunk):
        await send(dut, video_packet(frame_id, off, px[off:off + chunk]), **kw)


@cocotb.test()
async def test_video_frame(dut):
    rng = seed()
    await setup(dut)
    px = bytes(rng.randrange(128) for _ in range(FRAME_BYTES))
    await send_frame(dut, 7, px[:FRAME_BYTES - 1400])
    assert (await rd(dut, REGS)) & 1 == 0, 'FRAME_READY before the last packet'
    await send(dut, video_packet(7, FRAME_BYTES - 1400, px[-1400:]))
    assert (await rd(dut, REGS)) & 1 == 1, 'FRAME_READY after the last packet'
    assert await rd(dut, REGS + 4) == 7
    for i in list(range(0, FRAME_BYTES, 4 * 37)) + [FRAME_BYTES - 4]:
        got = (await rd(dut, BASE + i)).to_bytes(4, 'little')
        assert got == px[i:i + 4], f'byte {i}'
    assert (await rd(dut, REGS + 0x14)) == 42, 'good frame count'     # 57600/1400 rounded up
    assert (await rd(dut, REGS)) & 2 == 0, 'video must not raise RX_VALID'
    assert (await rd(dut, RXRAM + 4)) >> 16 == 0x2211, 'sender MAC in the RX RAM'
    await wr(dut, REGS, 1)
    assert (await rd(dut, REGS)) & 1 == 0
    # a new id starts over: part of frame 8 is not ready
    await send(dut, video_packet(8, 0, px[:1400]))
    assert (await rd(dut, REGS)) & 1 == 0
    dut._log.info('frame exact')


@cocotb.test()
async def test_bad_fcs(dut):
    rng = seed()
    await setup(dut)
    px = bytes(rng.randrange(128) for _ in range(FRAME_BYTES))
    for off in range(0, FRAME_BYTES, 1400):
        await send(dut, video_packet(1, off, px[off:off + 1400], good=off != 1400))
    assert (await rd(dut, REGS)) & 1 == 0, 'frame with a bad packet completed'
    assert (await rd(dut, REGS + 0x14)) >> 16 == 1, 'bad count'
    hit('eth:rx:bad_fcs_video')


@cocotb.test()
async def test_toggling_dv(dut):
    await setup(dut)
    await send(dut, video_packet(3, 0, bytes(range(100))), toggle_end=True)
    assert (await rd(dut, REGS + 0x14)) == 1, 'toggling CRS_DV broke the frame'
    assert (await rd(dut, BASE)) == 0x03020100
    hit('eth:rx:toggling_dv')


@cocotb.test()
async def test_other_frame(dut):
    await setup(dut)
    arp = bytes(range(28))
    f = eth(b'\xff' * 6, b'\x11\x22\x33\x44\x55\x66', b'\x08\x06', arp)
    await send(dut, f)
    assert (await rd(dut, REGS)) & 2 == 2
    assert await rd(dut, REGS + 8) == 64
    assert (await rd(dut, RXRAM + 12)) & 0xFFFF == 0x0608
    hit('eth:not_video:arp')
    # while it is held, another frame doesn't touch the RAM
    await send(dut, eth(b'\xff' * 6, b'\x99' * 6, b'\x08\x06', arp))
    assert (await rd(dut, RXRAM + 4)) >> 16 == 0x2211, 'held frame overwritten'
    await wr(dut, REGS, 2)
    assert (await rd(dut, REGS)) & 2 == 0
    # wrong UDP port is not video
    await send(dut, video_packet(9, 0, bytes(20), port=5006))
    assert (await rd(dut, REGS)) & 2 == 2


async def capture(dut):
    """Bytes the TX puts on the wire, up to TX_EN dropping"""
    while True:
        await RisingEdge(dut.eth_clk)
        await ReadOnly()
        if dut.rmii_tx_en.value == 1:
            break
    bits = []
    while dut.rmii_tx_en.value == 1:
        bits.append(dut.rmii_txd.value.integer)
        await RisingEdge(dut.eth_clk)
        await ReadOnly()
    assert len(bits) % 4 == 0, f'{len(bits)} dibits'
    return bytes(bits[i] | bits[i + 1] << 2 | bits[i + 2] << 4 | bits[i + 3] << 6 for i in range(0, len(bits), 4))


@cocotb.test()
async def test_tx(dut):
    rng = seed()
    await setup(dut)
    for n in (14, 60, 61, 400, 1514):
        data = bytes(rng.randrange(256) for _ in range(n))
        for i in range(0, n + 3, 4):
            await wr(dut, TXRAM + i, int.from_bytes(data[i:i + 4].ljust(4, b'\0'), 'little'))
        t = cocotb.start_soon(capture(dut))
        await wr(dut, REGS + 12, n)
        assert (await rd(dut, REGS)) & 4 == 4, 'TX_BUSY'
        wire = await t
        assert wire[:8] == b'\x55' * 7 + b'\xd5', wire[:8].hex()
        body = wire[8:-4]
        assert body[:n] == data, f'length {n}'
        assert len(body) == max(n, 60)
        assert body[n:] == b'\0' * (len(body) - n)
        assert struct.unpack('<I', wire[-4:])[0] == zlib.crc32(body), 'FCS'
        for _ in range(200):
            await FallingEdge(dut.clk)
        assert (await rd(dut, REGS)) & 4 == 0, 'TX_BUSY stuck'


@cocotb.test()
async def test_loopback(dut):
    """the TX's output through the RX: both ends agree on the wire format"""
    await setup(dut)
    f = video_packet(5, 0, bytes(range(50)))[:-4]
    for i in range(0, len(f) + 3, 4):
        await wr(dut, TXRAM + i, int.from_bytes(f[i:i + 4].ljust(4, b'\0'), 'little'))

    async def wire():
        while True:
            await FallingEdge(dut.eth_clk)
            dut.rmii_crs_dv.value = dut.rmii_tx_en.value
            dut.rmii_rxd.value = dut.rmii_txd.value
    w = cocotb.start_soon(wire())
    await wr(dut, REGS + 12, len(f))
    for _ in range(2000):
        await FallingEdge(dut.clk)
    w.kill()
    assert (await rd(dut, REGS + 0x14)) & 0xFFFF == 1, 'looped frame not good'
    assert await rd(dut, BASE) == 0x03020100
    hit('eth:tx:loopback')


@cocotb.test()
async def test_bus(dut):
    await setup(dut)
    await wr(dut, BASE + 57596, 0xCAFEF00D)
    assert await rd(dut, BASE + 57596) == 0xCAFEF00D
    await xfer(dut, BASE, 1, 0x000000AA, 1)
    assert (await rd(dut, BASE)) & 0xFF == 0xAA
    await wr(dut, REGS + 0x10, 0x17)
    assert dut.mdc.value == 1 and dut.mdio_o.value == 1 and dut.mdio_oe.value == 1 and dut.phy_rst_n.value == 1
    assert (await rd(dut, REGS + 0x10)) == 0x1F                       # MDIO in reads 1
    dut.mdio_i.value = 0
    await FallingEdge(dut.clk)
    assert (await rd(dut, REGS + 0x10)) == 0x17


# ---- corner cases (fcov group eth) ------------------------------------------------------------

def hit(name):
    cov().hit(name)
    cov().save()                          # each test's bins land even if a later test fails


async def status(dut):
    hit('eth:reg:status:r')
    return await rd(dut, REGS)


async def counts(dut):
    hit('eth:reg:count:r')
    v = await rd(dut, REGS + 0x14)
    return v & 0xFFFF, v >> 16


def with_fcs(f, good=True):
    return f + struct.pack('<I', zlib.crc32(f) ^ (0 if good else 1))


def patched(frame_id, off, px, at, val):
    """a video packet with one header byte changed, FCS recomputed"""
    f = bytearray(video_packet(frame_id, off, px)[:-4])
    f[at] = val
    return with_fcs(bytes(f))


async def read_frame(dut, n=FRAME_BYTES):
    out = bytearray()
    for i in range(0, n, 4):
        out += (await rd(dut, BASE + i)).to_bytes(4, 'little')
    return bytes(out[:n])


def cut_frame(rng):
    """random packet sizes; a 3 byte packet mid-frame and a 1-9 byte one at the end, both of
    which the sender pads to the 60 byte minimum on the wire"""
    cuts, off = [], 0
    while off < FRAME_BYTES:
        n = 3 if 20000 <= off < 21458 else rng.choice([1400, rng.randrange(100, 1458)])
        n = min(n, FRAME_BYTES - off)
        cuts.append((off, n))
        off += n
    o, n = cuts[-1]
    if n >= 10:
        k = rng.randrange(1, 10)
        cuts[-1:] = [(o, n - k), (o + n - k, k)]
    return cuts


@cocotb.test()
async def test_frames_back_to_back(dut):
    """two whole frames back to back, ids 0 and 0xFFFF, minimum gap between packets"""
    rng = seed()
    await setup(dut)
    for fid in (0, 0xFFFF):
        px = bytes(rng.randrange(128) for _ in range(FRAME_BYTES))
        cuts = cut_frame(rng)
        for i, (o, n) in enumerate(cuts):
            await send(dut, video_packet(fid, o, px[o:o + n]))
            if i == len(cuts) - 2:
                assert (await status(dut)) & 1 == 0, 'FRAME_READY before the last packet'
        assert (await status(dut)) & 1 == 1, f'frame {fid:#x} never completed'
        hit('eth:reg:frame_id:r')
        assert await rd(dut, REGS + 4) == fid
        got = await read_frame(dut)
        bad = next((k for k in range(FRAME_BYTES) if got[k] != px[k]), None)
        assert bad is None, f'frame {fid:#x}: first bad byte {bad}'
        await wr(dut, REGS, 1)
        hit('eth:reg:clear_frame')
        assert (await status(dut)) & 1 == 0
        hit(f'eth:video:id_{"0" if fid == 0 else "ffff"}')
    for b in ('frame', 'back_to_back_frames', 'padded_packet', 'last_byte'):
        hit(f'eth:video:{b}')
    hit('eth:rx:min_gap')
    hit('eth:mem:frame:first')
    hit('eth:mem:frame:last')


@cocotb.test()
async def test_video_edges(dut):
    await setup(dut)
    await wr(dut, BASE, 0x11111111)
    await wr(dut, BASE + FRAME_BYTES - 8, 0x22222222)
    # straddles the end: the bytes inside land, the rest go nowhere (not to the start)
    await send(dut, video_packet(1, FRAME_BYTES - 6, bytes(range(1, 11))))
    assert await rd(dut, BASE + FRAME_BYTES - 4) == 0x06050403
    assert await rd(dut, BASE + FRAME_BYTES - 8) == 0x02012222
    assert await rd(dut, BASE) == 0x11111111, 'bytes past the end wrapped to the start'
    hit('eth:video:straddles_end')
    # an offset far past the frame writes nothing
    for off in (FRAME_BYTES, 0xFFFFFFF0, 0x80000000):
        await send(dut, video_packet(1, off, bytes([0x55] * 40)))
    assert await rd(dut, BASE) == 0x11111111
    assert await rd(dut, BASE + FRAME_BYTES - 8) == 0x02012222
    hit('eth:video:past_end')
    # a frame id change starts the count over
    px = bytes(range(100))
    await send(dut, video_packet(2, 0, px))
    await send(dut, video_packet(3, 0, px))
    assert (await status(dut)) & 1 == 0
    hit('eth:video:new_id_restarts')
    # a duplicated packet: FRAME_READY needs exactly FRAME_BYTES of one id, so this one never completes
    full = bytes(FRAME_BYTES)
    for off in [0] + list(range(0, FRAME_BYTES, 1400)):
        await send(dut, video_packet(4, off, full[off:off + 1400]))
    assert (await status(dut)) & 1 == 0, 'a duplicated packet completed a frame'
    hit('eth:video:duplicate')
    # runt: video headers cut short of the payload, good FCS: neither video nor a held frame
    good0, _ = await counts(dut)
    await send(dut, with_fcs(video_packet(5, 0, b'')[:46]))
    g, _ = await counts(dut)
    assert g == good0 + 1 and (await status(dut)) & 3 == 0
    hit('eth:video:runt')
    # while a non-video frame is held, video still lands in the frame RAM and the RX RAM keeps it
    await send(dut, eth(b'\xff' * 6, b'\x99' * 6, b'\x08\x06', bytes(28)))
    assert (await status(dut)) & 2 == 2
    await wr(dut, BASE + 4, 0x33333333)
    await wr(dut, BASE + 8, 0x44444444)
    await send(dut, video_packet(6, 0, bytes([7, 8, 9, 10])))
    assert await rd(dut, BASE) == 0x0A090807
    # the 4 pixels are padded to 60 bytes on the wire: neither padding nor FCS lands after them
    assert await rd(dut, BASE + 4) == 0x33333333 and await rd(dut, BASE + 8) == 0x44444444, 'padding written'
    assert (await rd(dut, RXRAM + 8)) == 0x99999999, 'held frame overwritten by video headers'
    hit('eth:video:while_held')


@cocotb.test()
async def test_not_video(dut):
    """each header check on its own: a mismatch makes it an ordinary frame for the firmware"""
    await setup(dut)
    await wr(dut, BASE, 0)
    for name, at, val in [('type_hi', 12, 0x86), ('type_lo', 13, 0x01), ('proto', 23, 6),
                          ('port_hi', 36, 0x14), ('port_lo', 37, 0x8E), ('magic_v', 42, ord('W')),
                          ('magic_f', 43, ord('G'))]:
        f = patched(1, 0, bytes([0x42] * 16), at, val)
        await send(dut, f)
        assert (await status(dut)) & 2 == 2, f'{name}: not held as an ordinary frame'
        hit('eth:reg:rx_len:r')
        assert await rd(dut, REGS + 8) == len(f), name
        assert await rd(dut, BASE) == 0, f'{name}: wrote the frame RAM'
        await wr(dut, REGS, 2)
        hit(f'eth:not_video:{name}')
    hit('eth:reg:clear_rx')
    # a UDP length too short for our header: dropped, neither video nor held
    for ulen in (0, 15):
        await send(dut, patched(1, 0, bytes([0x42] * 16), 39, ulen))
        assert (await status(dut)) & 2 == 0 and await rd(dut, BASE) == 0, ulen
    hit('eth:not_video:udp_len')


@cocotb.test()
async def test_rx_errors(dut):
    await setup(dut)
    arp = eth(b'\xff' * 6, b'\x11' * 6, b'\x08\x06', bytes(range(28)), good=False)
    await send(dut, arp)
    assert await counts(dut) == (0, 1) and (await status(dut)) & 2 == 0
    hit('eth:rx:bad_fcs_other')
    # tiny frame with a good FCS: held, RX_LEN 10
    await send(dut, with_fcs(bytes(range(6))))
    assert (await status(dut)) & 2 == 2 and await rd(dut, REGS + 8) == 10
    hit('eth:rx:tiny')
    await wr(dut, REGS, 2)
    # false carrier, idle dibits, and a preamble that dies before the SFD: nothing counted
    for rxd in (2, 0, 1):
        for _ in range(30):
            await FallingEdge(dut.eth_clk)
            dut.rmii_crs_dv.value = 1
            dut.rmii_rxd.value = rxd
        await FallingEdge(dut.eth_clk)
        dut.rmii_crs_dv.value = 0
        dut.rmii_rxd.value = 0
        for _ in range(20):
            await FallingEdge(dut.eth_clk)
    assert await counts(dut) == (1, 1) and (await status(dut)) & 2 == 0
    hit('eth:rx:false_carrier')
    # over 2 KB: the RX RAM keeps the first 2 KB, RX_LEN the whole length
    big = bytes((i * 7 + 3) & 0xFF for i in range(3000))
    f = with_fcs(b'\xff' * 6 + b'\x11' * 6 + b'\x88\xb5' + big)
    await send(dut, f)
    assert await rd(dut, REGS + 8) == len(f)
    assert await rd(dut, RXRAM + 2044) == int.from_bytes(f[2044:2048], 'little')
    assert await rd(dut, RXRAM) == 0xFFFFFFFF
    for b in ('over_2k', 'other', 'held'):
        hit(f'eth:rx:{b}')
    hit('eth:mem:rx:first')
    hit('eth:mem:rx:last')
    await wr(dut, REGS, 2)
    hit('eth:rx:release')
    # over 4 KB: RX_LEN stops at 4095 and the byte count doesn't wrap onto the RX RAM again
    f = with_fcs(b'\xff' * 6 + b'\x11' * 6 + b'\x88\xb5' + bytes([0xEE]) * 4200)
    await send(dut, f)
    assert (await status(dut)) & 2 == 2
    assert await rd(dut, REGS + 8) == 4095, 'RX_LEN of an over-long frame'
    assert await rd(dut, RXRAM) == 0xFFFFFFFF, 'byte 4096 wrapped onto the RX RAM'
    hit('eth:rx:over_4k')


@cocotb.test()
async def test_reset_mid_frame(dut):
    await setup(dut)
    t = cocotb.start_soon(send(dut, video_packet(1, 0, bytes(1000))))
    for _ in range(3000):
        await FallingEdge(dut.eth_clk)
    dut.rst_n.value = 0
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    t.kill()
    dut.rmii_crs_dv.value = 0
    for _ in range(20):
        await FallingEdge(dut.eth_clk)
    await FallingEdge(dut.clk)
    assert await counts(dut) == (0, 0) and (await status(dut)) == 0
    await send(dut, video_packet(2, 0, bytes([1, 2, 3, 4])))
    assert await counts(dut) == (1, 0) and await rd(dut, BASE) == 0x04030201
    hit('eth:rx:reset_mid_frame')
    # TX: a reset in the middle of a frame drops TX_EN at once, and the next frame goes out whole
    for i in range(0, 400, 4):
        await wr(dut, TXRAM + i, i)
    await wr(dut, REGS + 12, 400)
    for _ in range(300):
        await FallingEdge(dut.eth_clk)
    assert dut.rmii_tx_en.value == 1
    dut.rst_n.value = 0
    await FallingEdge(dut.clk)
    assert dut.rmii_tx_en.value == 0
    dut.rst_n.value = 1
    await FallingEdge(dut.clk)
    assert (await status(dut)) & 4 == 0
    c = cocotb.start_soon(capture(dut))
    await wr(dut, REGS + 12, 64)
    wire = await c
    assert len(wire) == 8 + 64 + 4 and struct.unpack('<I', wire[-4:])[0] == zlib.crc32(wire[8:-4])
    hit('eth:tx:reset_mid_frame')


@cocotb.test()
async def test_tx_more(dut):
    rng = seed()
    await setup(dut)
    data = bytes(rng.randrange(256) for _ in range(2048))
    for i in range(0, 2048, 4):
        await wr(dut, TXRAM + i, int.from_bytes(data[i:i + 4], 'little'))
    assert await rd(dut, TXRAM) == int.from_bytes(data[:4], 'little')
    assert await rd(dut, TXRAM + 2044) == int.from_bytes(data[2044:], 'little')
    hit('eth:mem:tx:first')
    hit('eth:mem:tx:last')
    for n, b in ((0, 'len0'), (2047, 'max'), (59, 'padded'), (60, '60'), (61, '61')):
        c = cocotb.start_soon(capture(dut))
        await wr(dut, REGS + 12, n)
        if n == 2047:
            await wr(dut, REGS + 12, 100)            # ignored while busy
            hit('eth:reg:tx_len:r')
            assert await rd(dut, REGS + 12) == 2047
            hit('eth:tx:write_while_busy')
        body = (await c)[8:]
        await FallingEdge(dut.clk)               # out of the ReadOnly phase capture() ended in
        fcs = struct.unpack('<I', body[-4:])[0]
        body = body[:-4]
        assert len(body) == max(n, 60) and body[:n] == data[:n] and body[n:] == bytes(len(body) - n), n
        assert fcs == zlib.crc32(body), n
        hit(f'eth:tx:{b}')
        while (await status(dut)) & 4:
            pass
    # back to back: the next TX_LEN as soon as TX_BUSY drops, with a receive at the same time
    c = cocotb.start_soon(capture(dut))
    await wr(dut, REGS + 12, 1000)
    await send(dut, video_packet(9, 0, bytes([5, 6, 7, 8])))
    body = (await c)[8:]
    await FallingEdge(dut.clk)
    assert zlib.crc32(body[:-4]) == struct.unpack('<I', body[-4:])[0] and body[:1000] == data[:1000]
    assert await rd(dut, BASE) == 0x08070605
    hit('eth:tx:back_to_back')
    hit('eth:tx:during_rx')


@cocotb.test()
async def test_regs(dut):
    await setup(dut)
    for off in (0x18, 0x7C, 0x1FFFC):
        assert await rd(dut, REGS + off) == 0
    hit('eth:reg:unmapped:r')
    pins = [dut.mdc, dut.mdio_o, dut.mdio_oe, None, dut.phy_rst_n]
    for bit in (0, 1, 2, 4):
        await wr(dut, REGS + 0x10, 1 << bit)
        for i, p in enumerate(pins):
            if p is not None:
                assert p.value == (i == bit), (bit, i)
        assert (await rd(dut, REGS + 0x10)) & 0x17 == 1 << bit
    hit('eth:reg:phy:r')
    hit('eth:reg:phy_bits')
    for v in (0, 1):
        dut.mdio_i.value = v
        await FallingEdge(dut.clk)
        assert (await rd(dut, REGS + 0x10)) >> 3 & 1 == v
    hit('eth:reg:mdio_in')
    # byte lanes on the frame RAM
    await wr(dut, BASE + 64, 0)
    for sel, want in ((1, 0x000000A1), (2, 0x0000B2A1), (4, 0x00C3B2A1), (8, 0xD4C3B2A1)):
        await xfer(dut, BASE + 64, 1, 0xD4C3B2A1, sel)
        assert await rd(dut, BASE + 64) == want, sel
    await xfer(dut, BASE + 64, 1, 0, 0xC)
    assert await rd(dut, BASE + 64) == 0x0000B2A1
    hit('eth:mem:byte_lanes')
    # the RX RAM is read only from the bus
    before = await rd(dut, RXRAM + 100)
    await wr(dut, RXRAM + 100, ~before & 0xFFFFFFFF)
    assert await rd(dut, RXRAM + 100) == before
    hit('eth:mem:rx_write_dropped')


SRC = REGS + 0x18                        # SRC_MAC, SRC_PORT, SRC_IP of the frame's last packet


def udp_packet(sport, dport, payload, src_ip=bytes([192, 168, 7, 1]), dst_ip=bytes([224, 0, 0, 251]),
               src_mac=b'\x11\x22\x33\x44\x55\x66', dst_mac=b'\x01\x00\x5e\x00\x00\xfb'):
    udp = struct.pack('>HHHH', sport, dport, 8 + len(payload), 0) + payload
    ip = bytes([0x45, 0]) + struct.pack('>H', 20 + len(udp)) + bytes(5) + bytes([17]) + bytes(2) + \
        src_ip + dst_ip + udp
    return eth(dst_mac, src_mac, b'\x08\x00', ip)


async def sender(dut):
    b = b''
    for i in range(3):
        b += (await rd(dut, SRC + 4 * i)).to_bytes(4, 'little')
    return b[0:6], b[6:8], b[8:12]


@cocotb.test()
async def test_sender_with_chatter(dut):
    """the reply address of a frame is its video packets' sender, even when other traffic from the
    PC (mDNS, IPv6, an ARP refresh: a Windows PC on a direct cable sends all of these) arrives
    in the middle of the frame or after it. The RX RAM can't be trusted for that: a non-video
    frame takes it over."""
    rng = seed()
    await setup(dut)
    px = bytes(rng.randrange(128) for _ in range(FRAME_BYTES))
    offs = list(range(0, FRAME_BYTES, 1400))
    for k, off in enumerate(offs):
        await send(dut, video_packet(11, off, px[off:off + 1400]))
        if k == 5:                       # mDNS from the same PC, then firmware handles RX_VALID
            await send(dut, udp_packet(5353, 5353, bytes(40)))
            assert (await rd(dut, REGS)) & 2 == 2
            hit('eth:not_video:mdns')
            await wr(dut, REGS, 2)
        if k == 20:                      # an IPv6 multicast, left pending as firmware would
            await send(dut, eth(b'\x33\x33\x00\x00\x00\x16', b'\x11\x22\x33\x44\x55\x66', b'\x86\xdd',
                                bytes(range(60))))
    # and one more after the frame, while firmware is busy with it
    await send(dut, udp_packet(137, 137, bytes(50), dst_ip=bytes([192, 168, 7, 255])))
    assert (await rd(dut, REGS)) & 1 == 1, 'frame not ready'
    mac, port, ip = await sender(dut)
    assert mac == b'\x11\x22\x33\x44\x55\x66', mac.hex()
    assert port == struct.pack('>H', 6000), f'sender port {port.hex()}'
    assert ip == bytes([192, 168, 7, 1]), ip.hex()
    hit('eth:not_video:ipv6')
    hit('eth:video:sender_with_chatter')


@cocotb.test()
async def test_long_frame(dut):
    """a frame past the 12 bit byte counter (a broken sender, or noise with CRS_DV stuck) must not
    wrap the counter and write over the start of the RX RAM"""
    await setup(dut)
    body = bytes((i * 7) & 0xFF for i in range(4200))
    await send(dut, eth(b'\xff' * 6, b'\x11\x22\x33\x44\x55\x66', b'\x08\x06', body))
    assert (await rd(dut, RXRAM)) == 0xFFFFFFFF, 'RX RAM start overwritten by bytes past 4096'
    assert (await rd(dut, RXRAM + 4)) == 0x2211FFFF
    assert (await rd(dut, REGS + 8)) >= 2048, 'RX_LEN wrapped'


@cocotb.test()
async def test_same_id_again(dut):
    """after a frame completes, a frame with the same id (a restarted sender, a re-sent frame) is a
    new frame, not 57600 more bytes of the old one"""
    rng = seed()
    await setup(dut)
    px = bytes(rng.randrange(128) for _ in range(FRAME_BYTES))
    await send_frame(dut, 3, px)
    assert (await rd(dut, REGS)) & 1 == 1
    await wr(dut, REGS, 1)
    await send_frame(dut, 3, px[::-1])
    assert (await rd(dut, REGS)) & 1 == 1, 'second frame with the same id never completed'
    assert (await rd(dut, BASE)) == int.from_bytes(px[::-1][:4], 'little')
    hit('eth:video:same_id_again')


# ---- closing the last holes (fast PHY model, dv/tb/video_eth_tb.sv) ---------------------------

def vpkt(frame_id, off, px, src_mac=b'\x11\x22\x33\x44\x55\x66', src_ip=bytes([192, 168, 7, 1]),
         sport=6000, ulen=None, frag=b'\0\0', ihl=0x45, tail=b'', good=True):
    """a video packet with every header field the receiver looks at under the test's control;
    ulen overrides the UDP length (a lying sender), tail goes after the datagram"""
    app = b'VF' + struct.pack('<HI', frame_id, off) + px
    udp = struct.pack('>HHHH', sport, 5005, 8 + len(app) if ulen is None else ulen, 0) + app
    ip = bytes([ihl, 0]) + struct.pack('>H', (20 + len(udp)) & 0xFFFF) + bytes(2) + frag + bytes([64, 17]) + \
        bytes(2) + src_ip + bytes([192, 168, 7, 2]) + udp
    return eth(b'\xaa' * 6, src_mac, b'\x08\x00', ip + tail, good)


async def wait_st(dut, mac, state):
    """to an eth_clk edge where u_dut.<mac>.st == state, then 1 ns into it"""
    st = getattr(dut.u_dut, mac).st
    for _ in range(400000):
        await RisingEdge(dut.eth_clk)
        await ReadOnly()
        if st.value.integer == state:
            await Timer(1, units='ns')
            return
    assert False, f'{mac} never reached state {state}'


async def pulse_reset(dut):
    dut.rst_n.value = 0
    await FallingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    dut.stb.value = 0
    await FallingEdge(dut.clk)


async def clk_mhz(dut):
    await RisingEdge(dut.clk)
    t0 = cocotb.utils.get_sim_time('ns')
    await RisingEdge(dut.clk)
    return round(1000 / (cocotb.utils.get_sim_time('ns') - t0))


@cocotb.test()
async def test_sender_bits(dut):
    """SRC and FRAME_ID with every bit 0 and 1: two whole frames from opposite senders"""
    await setup(dut)
    if not fast(dut):
        return
    hit(f'eth:clk:{await clk_mhz(dut)}')
    for mac, ip, port, fid in ((b'\xff' * 6, b'\xff' * 4, 0xFFFF, 0xFFFF), (b'\0' * 6, b'\0' * 4, 0, 0),
                               (bytes([0xA5, 0x5A, 0xC3, 0x3C, 0x96, 0x69]), bytes([0x0F, 0xF0, 0x55, 0xAA]),
                                0x1234, 0x8421)):
        for off in range(0, FRAME_BYTES, 1400):
            await send(dut, vpkt(fid, off, bytes(min(1400, FRAME_BYTES - off)), src_mac=mac, src_ip=ip,
                                 sport=port))
        assert (await status(dut)) & 1 == 1
        assert await rd(dut, REGS + 4) == fid
        m, p, i = await sender(dut)
        assert (m, p, i) == (mac, struct.pack('>H', port), ip), (m.hex(), p.hex(), i.hex())
        await wr(dut, REGS, 1)
    hit('eth:reg:src:r')


@cocotb.test()
async def test_big_packets(dut):
    """one 57600-pixel datagram is a whole frame; past FRAME_BYTES the count sticks until the
    next id; a datagram past 64 KB (UDP length 0xFFFF, junk after it) still stops at the frame end"""
    rng = seed()
    await setup(dut)
    if not fast(dut):
        return
    px = bytes(rng.randrange(128) for _ in range(FRAME_BYTES))
    await send(dut, vpkt(1, 0, px))
    assert (await status(dut)) & 1 == 1, 'single-packet frame'
    assert await read_frame(dut) == px
    await wr(dut, REGS, 1)
    hit('eth:video:single_packet_frame')
    # overshoot: 1400 bytes, then the whole frame again with the same id: 59000 > 57600, never ready,
    # and a second whole frame on top doesn't wrap the count back to 57600
    await send(dut, vpkt(2, 0, px[:1400]))
    await send(dut, vpkt(2, 0, px))
    await send(dut, vpkt(2, 0, px))
    await send(dut, vpkt(2, 0, px[:6536]))      # 1400 + 2 * 57600 + 6536 = 57600 + 65536
    assert (await status(dut)) & 1 == 0, 'overshot frame completed'
    hit('eth:video:overshoot_sticks')
    await send(dut, vpkt(3, 0, px[::-1]))
    assert (await status(dut)) & 1 == 1 and await rd(dut, REGS + 4) == 3
    await wr(dut, REGS, 1)
    # UDP length 0xFFFF and 70000 payload bytes on the wire: the payload counter saturates,
    # pixels stop at FRAME_BYTES, RX RAM untouched by the payload
    await wr(dut, RXRAM, 0)            # dropped: the RX RAM isn't writable from the bus
    hit('eth:mem:rx_write_dropped')
    junk = bytes((i * 13) & 0x7F for i in range(70000 - 8))
    await send(dut, vpkt(4, 0, junk, ulen=0xFFFF))
    assert (await status(dut)) & 3 == 1, 'past-64 KB datagram'
    got = await read_frame(dut)
    assert got == junk[:FRAME_BYTES]
    hit('eth:video:over_64k')
    await wr(dut, REGS, 1)


@cocotb.test()
async def test_datagram_checks(dut):
    """the IP checks: options, fragments (MF, offset in either byte), DF allowed; and a UDP
    length longer than what arrived: its pixels land but count nothing"""
    await setup(dut)
    await wr(dut, BASE, 0)
    for name, kw in (('ihl', dict(ihl=0x46)), ('frag_mf', dict(frag=b'\x20\x00')),
                     ('frag_off_hi', dict(frag=b'\x01\x00')), ('frag_off_lo', dict(frag=b'\x00\x01'))):
        f = vpkt(1, 0, bytes([0x42] * 16), **kw)
        await send(dut, f)
        assert (await status(dut)) & 2 == 2, f'{name}: not an ordinary frame'
        assert await rd(dut, BASE) == 0, f'{name}: wrote the frame RAM'
        await wr(dut, REGS, 2)
        hit(f'eth:not_video:{name}')
    await send(dut, vpkt(1, 0, bytes([1, 2, 3, 4]) + bytes(FRAME_BYTES - 4), frag=b'\x40\x00'))
    assert (await status(dut)) & 3 == 1, 'DF set must still be video'
    assert await rd(dut, BASE) == 0x04030201
    await wr(dut, REGS, 1)
    hit('eth:video:df_set')
    # truncated: UDP says 1400 pixels, 700 arrive (good FCS): written, not counted
    px = bytes(range(100)) * 14
    await send(dut, vpkt(5, 0, px[:700], ulen=16 + 1400))
    for off in range(1400, FRAME_BYTES, 1400):
        await send(dut, vpkt(5, off, bytes(min(1400, FRAME_BYTES - off))))
    assert await rd(dut, BASE + 696) == int.from_bytes(px[696:700], 'little')
    assert (await status(dut)) & 1 == 0, 'a truncated datagram counted'
    await send(dut, vpkt(5, 0, px))   # sent again whole: now the frame is complete
    assert (await status(dut)) & 1 == 1
    await wr(dut, REGS, 1)
    hit('eth:video:truncated_datagram')
    # a UDP length under 16 (no room for our header) with another id, mid-frame: ignored,
    # it doesn't restart the frame
    for off in range(0, FRAME_BYTES, 1400):
        await send(dut, vpkt(7, off, bytes(min(1400, FRAME_BYTES - off))))
        if off == 7000:
            await send(dut, vpkt(8, 0, bytes(8), ulen=15))
    assert (await status(dut)) & 3 == 1, 'a short-UDP-length packet restarted the frame'
    await wr(dut, REGS, 1)
    hit('eth:video:short_ulen_mid_frame')
    # a bad-FCS packet in the middle, sent again: the resend completes the frame
    for off in range(0, FRAME_BYTES, 1400):
        await send(dut, vpkt(6, off, bytes(min(1400, FRAME_BYTES - off)), good=off != 2800))
    assert (await status(dut)) & 1 == 0
    await send(dut, vpkt(6, 2800, bytes(1400)))
    assert (await status(dut)) & 1 == 1
    await wr(dut, REGS, 1)
    hit('eth:video:bad_then_resent')


@cocotb.test()
async def test_preamble(dut):
    """the receiver needs one dibit of preamble before the SFD's last one (the IDLE state takes the
    first dibit of CRS_DV; a PHY always gives it 00s or 01s first): 2 dibits, 32, 250; and the gap
    between frames down to the shortest one that still separates them"""
    await setup(dut)
    if not fast(dut):
        return
    f = with_fcs(bytes(range(60)))
    for pre, name in ((2, 'short_preamble'), (32, None), (250, 'long_preamble')):
        g0, _ = await counts(dut)
        await phy_send(dut, f, pre=pre)
        assert (await counts(dut))[0] == g0 + 1, f'preamble {pre}'
        if name:
            hit(f'eth:rx:{name}')
    await wr(dut, REGS, 2)
    # back to back, 2 copies with g idle dibits between: from the gap that works, each frame counts
    best = None
    for g in range(0, 8):
        await pulse_reset(dut)
        await phy_send(dut, f, pre=8, reps=2, gap=g)
        if (await counts(dut))[0] == 2:
            best = g if best is None else best
        elif best is not None:
            assert False, f'gap {g} lost a frame, gap {best} did not'
    assert best is not None and best <= 4, f'needs {best + 1} idle dibits between frames (Ethernet gives 48)'
    hit('eth:rx:gap_min')


@cocotb.test()
async def test_count_wrap(dut):
    """COUNT's two 16-bit halves wrap: 65537 good frames and 65537 bad ones, 2-dibit preamble
    and the minimum gap so it takes a few seconds"""
    await setup(dut)
    if not fast(dut):
        return
    good, bad = with_fcs(b''), with_fcs(b'', good=False)
    await phy_send(dut, good, pre=2, reps=65537, gap=4)
    assert await counts(dut) == (1, 0), 'good count after 65537'
    hit('eth:rx:count_wrap_good')
    await phy_send(dut, bad, pre=2, reps=65537, gap=4)
    assert await counts(dut) == (1, 1), 'bad count after 65537'
    hit('eth:rx:count_wrap_bad')
    assert (await status(dut)) & 2 == 2 and await rd(dut, REGS + 8) == 4    # the first one held


async def clear_in_set_cycle(dut, frame, tgl, bit):
    """send frame and write STATUS = bit at each clk cycle from just before the eth side toggles
    tgl, until one write lands on the very edge where the bus side picks the toggle up
    (tgl_q changes on it). Returns STATUS after that one."""
    q = getattr(dut.u_dut, tgl + '_q')
    for d in range(8):
        await wr(dut, REGS, 3)
        t = cocotb.start_soon(phy_send(dut, frame))
        await wait_st(dut, 'u_rx_mac', 3)          # DRAIN: the toggle comes on the next eth edge
        await FallingEdge(dut.clk)
        for _ in range(d):
            await FallingEdge(dut.clk)
        q0 = q.value.integer
        dut.adr.value, dut.we.value, dut.dat_w.value, dut.sel.value, dut.stb.value = REGS, 1, bit, 0xF, 1
        await RisingEdge(dut.clk)
        await ReadOnly()
        same = q.value.integer != q0
        await FallingEdge(dut.clk)
        dut.stb.value = 0
        await t
        if same:
            return await status(dut)
    assert False, f'never cleared in the cycle {tgl} was seen'


@cocotb.test()
async def test_status_races(dut):
    """firmware clearing STATUS in the very cycle a new frame sets it: the set wins. And RX_VALID
    cleared while a frame is arriving: that frame was already shut out, the next one lands"""
    await setup(dut)
    if not fast(dut):
        return
    arp = eth(b'\xff' * 6, b'\x11' * 6, b'\x08\x06', bytes(28))
    assert (await clear_in_set_cycle(dut, arp, 'other_tgl', 2)) & 2 == 2, 'clear in the same cycle lost RX_VALID'
    hit('eth:reg:set_wins_rx')
    one = vpkt(1, 0, bytes(FRAME_BYTES))
    assert (await clear_in_set_cycle(dut, one, 'frame_tgl', 1)) & 1 == 1, 'clear in the same cycle lost FRAME_READY'
    hit('eth:reg:set_wins_frame')
    await wr(dut, REGS, 3)
    # held, a frame starts, firmware releases the RX RAM halfway through it
    await send(dut, arp)
    assert (await status(dut)) & 2 == 2
    other = eth(b'\xff' * 6, b'\x99' * 6, b'\x08\x06', bytes(range(200)))
    t = cocotb.start_soon(phy_send(dut, other))
    await wait_st(dut, 'u_rx_mac', 2)
    for _ in range(200):
        await FallingEdge(dut.clk)
    await wr(dut, REGS, 2)
    await t
    assert (await status(dut)) & 2 == 0, 'the frame that began while held was taken'
    assert (await rd(dut, RXRAM + 8)) & 0xFFFF == 0x1111
    await send(dut, other)
    assert (await status(dut)) & 2 == 2 and (await rd(dut, RXRAM + 8)) & 0xFFFF == 0x9999
    hit('eth:rx:release_mid_frame')


@cocotb.test()
async def test_reset_every_state(dut):
    """a reset in each receive and transmit state; afterwards both MACs work"""
    await setup(dut)
    if not fast(dut):
        return
    f = vpkt(1, 0, bytes(range(100)))
    for st, name in ((1, 'PRE'), (2, 'DATA'), (3, 'DRAIN')):
        t = cocotb.start_soon(phy_send(dut, f, pre=200 if st == 1 else 32))
        await wait_st(dut, 'u_rx_mac', st)
        await pulse_reset(dut)
        await t
        assert await counts(dut) == (0, 0) and await status(dut) == 0, name
        await send(dut, f)
        assert await counts(dut) == (1, 0) and await rd(dut, BASE + 96) == 0x63626160, name
        await pulse_reset(dut)
        hit(f'eth:rx:reset_in:{name}')
    for i in range(0, 64, 4):
        await wr(dut, TXRAM + i, 0x01010101 * i)
    for st, name in ((1, 'FETCH'), (2, 'PRE'), (3, 'BODY'), (4, 'FCS'), (5, 'GAP')):
        w = cocotb.start_soon(wait_st(dut, 'u_tx_mac', st))   # FETCH is one cycle: watch from before
        await wr(dut, REGS + 12, 64)
        await w
        await pulse_reset(dut)
        assert dut.rmii_tx_en.value == 0 and (await status(dut)) & 4 == 0, name
        c = cocotb.start_soon(capture(dut))
        await wr(dut, REGS + 12, 64)
        wire = await c
        await FallingEdge(dut.clk)
        assert len(wire) == 76 and struct.unpack('<I', wire[-4:])[0] == zlib.crc32(wire[8:-4]), name
        while (await status(dut)) & 4:
            pass
        hit(f'eth:tx:reset_in:{name}')
    # the holes between the windows read 0, not a register
    await wr(dut, REGS + 0x10, 0x17)
    for adr in (BASE + 0x40000, BASE + 0x7FFFC, BASE + 0xE0000 + 0x10, BASE + 0xFFFFC):
        assert await xfer(dut, adr) == 0 and await xfer(dut, adr) == 0, hex(adr)
    hit('eth:reg:hole:r')
    # PHY register: every bit both ways
    for v in (0x1F, 0x00, 0x08, 0x00):
        await wr(dut, REGS + 0x10, v)
        assert (await rd(dut, REGS + 0x10)) & 0x17 == v & 0x17
    hit('eth:reg:phy_all_bits')


RX_ST = ['IDLE', 'PRE', 'DATA', 'DRAIN']
TX_ST = ['IDLE', 'FETCH', 'PRE', 'BODY', 'FCS', 'GAP']
RX_TR = ['IDLE>IDLE', 'IDLE>PRE', 'PRE>PRE', 'PRE>IDLE', 'PRE>DATA', 'DATA>DATA', 'DATA>DRAIN',
         'DRAIN>IDLE']
TX_TR = ['IDLE>IDLE', 'IDLE>FETCH', 'FETCH>PRE', 'PRE>PRE', 'PRE>BODY', 'BODY>BODY', 'BODY>FCS',
         'FCS>FCS', 'FCS>GAP', 'GAP>GAP', 'GAP>IDLE']


@cocotb.test()
async def test_fsm_transitions(dut):
    """last: every legal transition of both MACs was taken by the tests above, and no other"""
    await setup(dut)
    if not fast(dut):
        return
    for arr, names, legal, mac in ((dut.rx_tr, RX_ST, RX_TR, 'rx'), (dut.tx_tr, TX_ST, TX_TR, 'tx')):
        for i in range(64):
            n = arr[i].value.integer
            a, b = i >> 3, i & 7
            if not n:
                continue
            assert a < len(names) and b < len(names), f'{mac}: state {a} or {b} out of range'
            tr = f'{names[a]}>{names[b]}'
            assert tr in legal, f'{mac}: illegal transition {tr} ({n} times)'
            hit(f'eth:fsm:{mac}:{tr}')

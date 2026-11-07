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
"""
import random
import struct
import zlib

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, ReadOnly

from common import seed
from fcov import cov

BASE, REGS, RXRAM, TXRAM = 0x15000000, 0x15080000, 0x150A0000, 0x150C0000
FRAME_BYTES = 57600


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units='ns').start())
    cocotb.start_soon(Clock(dut.eth_clk, 20, units='ns').start())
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
    dut.adr.value = adr
    dut.we.value = we
    dut.dat_w.value = data
    dut.sel.value = sel
    dut.stb.value = 1
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.stb.value = 0
    assert dut.ack.value == 1
    v = dut.dat_r.value.integer
    # the bus address is a don't-care between transfers, and the core's changes every cycle
    dut.adr.value = _junk.randrange(1 << 32)
    return v


_junk = random.Random(5)


async def rd(dut, adr):
    if not REGS <= adr < RXRAM:
        await xfer(dut, adr)             # memories answer one read late (video_eth.sv)
        cov().hit('eth:mem:adr_between_reads')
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


async def send(dut, frame, toggle_end=False):
    """dibits on the eth_clk falling edge, as the PHY's outputs change away from our sampling edge"""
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

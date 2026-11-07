"""video_eth against a bit-level RMII model of the PHY: real frames in, real frames out.

  test_video_frame    a whole frame in packets lands in the RAM, FRAME_READY fires once
  test_bad_fcs        a corrupted packet is counted bad and its frame never completes
  test_toggling_dv    CRS_DV toggling at the end of a frame, as the LAN8720 does
  test_other_frame    a non-video frame (ARP) waits in the RX RAM until cleared
  test_tx             TX RAM out on the wire with preamble, padding and a correct FCS
  test_bus            frame RAM read/write from the bus, the PHY management register
"""
import random
import struct
import zlib

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, ReadOnly

from common import seed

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
    return dut.dat_r.value.integer


async def rd(dut, adr):
    if not REGS <= adr < RXRAM:
        await xfer(dut, adr)             # memories answer one read late (video_eth.sv)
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


@cocotb.test()
async def test_toggling_dv(dut):
    await setup(dut)
    await send(dut, video_packet(3, 0, bytes(range(100))), toggle_end=True)
    assert (await rd(dut, REGS + 0x14)) == 1, 'toggling CRS_DV broke the frame'
    assert (await rd(dut, BASE)) == 0x03020100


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

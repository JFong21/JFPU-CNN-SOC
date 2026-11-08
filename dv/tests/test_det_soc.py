"""The whole detector SoC running fw/detect.c: real frames over RMII, real replies back.

Covers what the board can't show without a cable: ARP, a video frame in UDP packets through the
MAC, firmware and accelerator, and a UDP reply whose grid must equal the integer model exactly.
uart_and_back_to_back (the same boot) adds the UART commands (a frame, a bad checksum, a timeout, MDIO, an
unknown command) and two Ethernet frames back to back.
"""
import os
import random
import struct
import zlib

import numpy as np
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, Timer

import det_export as de
import det_netdef as nd
from test_video_eth import send, capture, eth

PC_MAC = b'\x11\x22\x33\x44\x55\x66'
PC_IP = bytes([192, 168, 7, 1])
BOARD_IP = bytes([192, 168, 7, 2])
DIV = 16


async def boot(dut):
    cocotb.start_soon(Clock(dut.clk, 10, units='ns').start())
    cocotb.start_soon(Clock(dut.eth_clk, 20, units='ns').start())
    dut.rst_n.value = 0
    dut.sw.value = 0
    dut.btn.value = 0
    dut.uart_rxd.value = 1
    dut.rmii_crs_dv.value = 0
    dut.rmii_rxd.value = 0
    dut.mdio_i.value = 1
    for _ in range(5):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    # the power-up self-test ends with the PHY coming out of reset
    for _ in range(40000):
        await Timer(2, 'us')
        if dut.phy_rst_n.value == 1:
            break
    assert dut.phy_rst_n.value == 1, 'firmware never finished booting'
    assert dut.leds.value.integer & 0xC000 == 0x8000, f'golden self-test failed, LEDs {dut.leds.value.integer:#x}'


async def uart_send(dut, b):
    for bit in [0] + [(b >> i) & 1 for i in range(8)] + [1]:
        dut.uart_rxd.value = bit
        for _ in range(DIV):
            await RisingEdge(dut.clk)


async def uart_recv(dut):
    while dut.uart_txd.value == 1:
        await RisingEdge(dut.clk)
    for _ in range(DIV // 2):
        await RisingEdge(dut.clk)
    v = 0
    for i in range(8):
        for _ in range(DIV):
            await RisingEdge(dut.clk)
        v |= int(dut.uart_txd.value) << i
    for _ in range(DIV):
        await RisingEdge(dut.clk)
    return v


def check_fcs(wire):
    assert wire[:8] == b'\x55' * 7 + b'\xd5'
    body = wire[8:-4]
    assert struct.unpack('<I', wire[-4:])[0] == zlib.crc32(body), 'FCS'
    return body


def ip_sum(h):
    s = sum(struct.unpack('>10H', h))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return s


@cocotb.test()
async def test_system(dut):
    await boot(dut)

    # UART alongside Ethernet
    t = cocotb.start_soon(_recv_n(dut, 5))
    await uart_send(dut, ord('P'))
    assert bytes(await t) == b'pDET1'

    # ARP: who has 192.168.7.2?
    arp = bytes([0, 1, 8, 0, 6, 4, 0, 1]) + PC_MAC + PC_IP + bytes(6) + BOARD_IP
    c = cocotb.start_soon(capture(dut))
    await send(dut, eth(b'\xff' * 6, PC_MAC, b'\x08\x06', arp))
    b = check_fcs(await c)
    assert b[:6] == PC_MAC and b[12:14] == b'\x08\x06', b[:14].hex()
    assert b[20:22] == b'\x00\x02', 'not an ARP reply'
    assert b[28:32] == BOARD_IP and b[32:38] == PC_MAC and b[38:42] == PC_IP
    board_mac = b[22:28]
    assert b[6:12] == board_mac
    dut._log.info(f'ARP reply ok, board MAC {board_mac.hex()}')

    # an ARP for someone else gets no answer: the next thing on the wire is the video reply
    await send(dut, eth(b'\xff' * 6, PC_MAC, b'\x08\x06', arp[:24] + bytes([192, 168, 7, 99])))

    # a frame in packets
    rng = np.random.default_rng(1)
    frame = rng.integers(0, 128, (nd.IMG_C, nd.IMG_H, nd.IMG_W)).astype(np.int8)
    want = de.run_int(de.load_q(), frame)[-1]
    raw = frame.astype(np.uint8).tobytes()
    c = cocotb.start_soon(capture(dut))
    for off in range(0, len(raw), 1400):
        app = b'VF' + struct.pack('<HI', 42, off) + raw[off:off + 1400]
        udp = struct.pack('>HHHH', 6000, 5005, 8 + len(app), 0) + app
        ip = bytes([0x45, 0]) + struct.pack('>H', 20 + len(udp)) + bytes(5) + bytes([17]) + bytes(2) + PC_IP + BOARD_IP + udp
        await send(dut, eth(board_mac, PC_MAC, b'\x08\x00', ip))
    b = check_fcs(await c)
    assert b[:6] == PC_MAC and b[6:12] == board_mac and b[12:14] == b'\x08\x00'
    ip = b[14:34]
    assert ip[0] == 0x45 and ip[9] == 17 and ip[12:16] == BOARD_IP and ip[16:20] == PC_IP, ip.hex()
    assert ip_sum(ip) == 0xFFFF, 'IP header checksum'
    assert struct.unpack('>H', ip[2:4])[0] == 20 + 8 + 1 + nd.GRID_BYTES + 4
    sport, dport, ulen, _ = struct.unpack('>HHHH', b[34:42])
    assert (sport, dport, ulen) == (5005, 6000, 8 + 1 + nd.GRID_BYTES + 4)
    assert b[42] == ord('R')
    grid = np.frombuffer(b[43:43 + nd.GRID_BYTES], dtype=np.int8).reshape(nd.GRID_C, nd.GRID_H, nd.GRID_W)
    assert (grid == want).all(), f'{(grid != want).sum()} grid bytes differ from the integer model'
    cyc = struct.unpack('<I', b[43 + nd.GRID_BYTES:47 + nd.GRID_BYTES])[0]
    dut._log.info(f'video frame over RMII: reply bit-exact, {cyc} cycles')
    from fcov import cov
    for n in ('boot', 'arp', 'arp_other_ip', 'eth_frame', 'uart:ping'):
        cov().hit(f'det:{n}')
    cov().save()
    await FallingEdge(dut.clk)
    await uart_and_back_to_back(dut)


async def _recv_n(dut, n):
    return [await uart_recv(dut) for _ in range(n)]


@cocotb.test()
async def test_reply_with_chatter(dut):
    """A Windows PC on a direct cable keeps talking while it streams: mDNS, IPv6 neighbour
    discovery, NetBIOS, ARP refreshes. The reply to a frame must still go to the port and IP the
    video came from, not to whatever frame last landed in the RX RAM."""
    from test_video_eth import udp_packet
    await boot(dut)
    rng = np.random.default_rng(2)
    frame = rng.integers(0, 128, (nd.IMG_C, nd.IMG_H, nd.IMG_W)).astype(np.int8)
    want = de.run_int(de.load_q(), frame)[-1]
    raw = frame.astype(np.uint8).tobytes()
    board_mac = bytes([0x02, 0x4A, 0x46, 0x50, 0x55, 0x01])
    c = cocotb.start_soon(capture(dut))
    for k, off in enumerate(range(0, len(raw), 1400)):
        app = b'VF' + struct.pack('<HI', 77, off) + raw[off:off + 1400]
        udp = struct.pack('>HHHH', 6001, 5005, 8 + len(app), 0) + app
        ip = bytes([0x45, 0]) + struct.pack('>H', 20 + len(udp)) + bytes(5) + bytes([17]) + bytes(2) + PC_IP + BOARD_IP + udp
        await send(dut, eth(board_mac, PC_MAC, b'\x08\x00', ip))
        if k == 40:      # mDNS just before the last packet
            await send(dut, udp_packet(5353, 5353, bytes(40), src_mac=PC_MAC))
    # NetBIOS broadcast while the board works on the frame
    await send(dut, udp_packet(137, 137, bytes(50), src_mac=PC_MAC, dst_ip=bytes([192, 168, 7, 255]),
                               dst_mac=b'\xff' * 6))
    b = check_fcs(await c)
    assert b[:6] == PC_MAC, b[:6].hex()
    ip = b[14:34]
    assert ip[16:20] == PC_IP, f'reply to IP {ip[16:20].hex()}'
    sport, dport, ulen, _ = struct.unpack('>HHHH', b[34:42])
    assert dport == 6001, f'reply to port {dport}, the video came from 6001'
    assert ip_sum(ip) == 0xFFFF
    grid = np.frombuffer(b[43:43 + nd.GRID_BYTES], dtype=np.int8).reshape(nd.GRID_C, nd.GRID_H, nd.GRID_W)
    assert (grid == want).all()
# ---- the UART command path and back-to-back Ethernet frames (fcov group det) -------------------

async def uart_send_fast(dut, data):
    """bits on a timer instead of counting clocks: a whole frame is 576k bit times"""
    for b in data:
        for bit in [0] + [(b >> i) & 1 for i in range(8)] + [1]:
            dut.uart_rxd.value = bit
            await Timer(10 * DIV, 'ns')


def frame_packets(fid, raw, board_mac):
    out = []
    for off in range(0, len(raw), 1400):
        app = b'VF' + struct.pack('<HI', fid, off) + raw[off:off + 1400]
        udp = struct.pack('>HHHH', 6000, 5005, 8 + len(app), 0) + app
        ip = bytes([0x45, 0]) + struct.pack('>H', 20 + len(udp)) + bytes(5) + bytes([17]) + bytes(2) + PC_IP + BOARD_IP + udp
        out.append(eth(board_mac, PC_MAC, b'\x08\x00', ip))
    return out


def reply_grid(b):
    return np.frombuffer(b[43:43 + nd.GRID_BYTES], dtype=np.int8).reshape(nd.GRID_C, nd.GRID_H, nd.GRID_W)


async def uart_and_back_to_back(dut):
    """after test_system, on the same boot: the golden self-test only passes on the power-up
    frame RAM, and test_system's frame has overwritten it"""
    from fcov import cov
    c = cov()
    q = de.load_q()
    rng = np.random.default_rng(2)

    async def cmd(data, n):
        t = cocotb.start_soon(_recv_n(dut, n))
        await uart_send_fast(dut, data)
        return bytes(await t)

    assert await cmd(b'P', 5) == b'pDET1'
    c.hit('det:uart:ping')
    assert await cmd(b'Q', 2) == b'E\x04', 'unknown command'
    c.hit('det:uart:unknown')
    # MDIO read of register 1: nothing drives MDIO here, so the bits read back as 1s
    assert await cmd(b'M\x01', 3) == b'm\xff\xff'
    c.hit('det:uart:mdio')

    # a frame over the UART: 'F', the pixels, their 8-bit sum; 'R', the grid, RUN_CYCLES back
    frame = rng.integers(0, 128, (nd.IMG_C, nd.IMG_H, nd.IMG_W)).astype(np.int8)
    raw = frame.astype(np.uint8).tobytes()
    want = de.run_int(q, frame)[-1]
    r = await cmd(b'F' + raw + bytes([sum(raw) & 0xFF]), 1 + nd.GRID_BYTES + 4)
    assert r[0] == ord('R'), r[:4]
    grid = np.frombuffer(r[1:1 + nd.GRID_BYTES], dtype=np.int8).reshape(want.shape)
    assert (grid == want).all(), f'{(grid != want).sum()} grid bytes differ over the UART'
    c.hit('det:uart:frame')
    # a bad checksum: E1, and no inference
    assert await cmd(b'F' + raw + bytes([(sum(raw) + 1) & 0xFF]), 2) == b'E\x01'
    c.hit('det:uart:bad_sum')
    # a frame that stops short: E2 after the firmware's timeout (10M cycles)
    t = cocotb.start_soon(_recv_n(dut, 2))
    await uart_send_fast(dut, b'F' + raw[:50])
    assert bytes(await t) == b'E\x02'
    c.hit('det:uart:timeout')
    c.save()

    # two Ethernet frames back to back: both get a bit-exact reply, in order
    arp = bytes([0, 1, 8, 0, 6, 4, 0, 1]) + PC_MAC + PC_IP + bytes(6) + BOARD_IP
    cap = cocotb.start_soon(capture(dut))
    await send(dut, eth(b'\xff' * 6, PC_MAC, b'\x08\x06', arp))
    board_mac = check_fcs(await cap)[22:28]
    await FallingEdge(dut.clk)
    c.hit('det:arp')
    frames = [rng.integers(0, 128, (nd.IMG_C, nd.IMG_H, nd.IMG_W)).astype(np.int8) for _ in range(2)]
    replies = []

    async def collect():
        for _ in range(2):
            replies.append(check_fcs(await capture(dut)))
    col = cocotb.start_soon(collect())
    for i, f in enumerate(frames):
        for p in frame_packets(100 + i, f.astype(np.uint8).tobytes(), board_mac):
            await send(dut, p)
    await col
    await FallingEdge(dut.clk)
    for i, (f, b) in enumerate(zip(frames, replies)):
        want = de.run_int(q, f)[-1]
        got = reply_grid(b)
        assert (got == want).all(), f'frame {i}: {(got != want).sum()} grid bytes differ'
    c.hit('det:eth_frame')
    c.hit('det:eth_back_to_back')
    c.save()

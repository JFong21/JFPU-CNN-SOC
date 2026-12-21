"""cocotb test of the Nexys A7 top (board/nexys_a7_net_top.sv) with the Xilinx primitives
stubbed (xilinx_stubs.sv): the 100 MHz input clock through the MMCM, the PHY reset pulse,
the address switches, ping and echo through the board's pins, the LEDs and the display's
counter selection. Short PHY reset and LED flash times are passed as parameters.

    make -C netstack/dv board
"""
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

from scapy.layers.l2 import Ether, ARP

import netbfm as B
import fcov


async def setup(dut, sw=0):
    cocotb.start_soon(Clock(dut.CLK100MHZ, 10, "ns").start())
    dut.SW.value = sw
    dut.CPU_RESETN.value = 0
    phy = B.PhyDriver(dut, clk=dut.eth_clk, crs_dv=dut.ETH_CRSDV, rxd=dut.ETH_RXD)
    mon = B.PhyMonitor(dut, clk=dut.eth_clk, tx_en=dut.ETH_TXEN, txd=dut.ETH_TXD)
    await ClockCycles(dut.CLK100MHZ, 10)
    dut.CPU_RESETN.value = 1
    cocotb.start_soon(fcov.sampler(dut.u_net.u_stack, dut.eth_clk))
    return phy, mon


@cocotb.test()
async def test_board(dut):
    phy, mon = await setup(dut)
    # the PHY is held in reset until the MMCM locks and the count runs out
    assert int(dut.ETH_RSTN.value) == 0
    for _ in range(400):
        await RisingEdge(dut.eth_clk)
        if int(dut.ETH_RSTN.value):
            break
    assert int(dut.ETH_RSTN.value) == 1, "PHY reset never released"
    assert int(dut.ETH_MDC.value) == 0
    assert (int(dut.LED.value) >> 8) == 10, "LED15..8 = the IP's last octet"

    await phy.send(B.wire(B.arp_request()))
    got = await mon.get()
    assert got == B.want_arp_reply(), got.hex()
    assert int(dut.LED.value) & 3 == 3, "LED0 (rx) and LED1 (tx) flash"
    req = B.ping(b"board")
    await phy.send(B.wire(req))
    got = await mon.get()
    assert got == B.want_ping_reply(req, B.ip_id_of(got))
    await phy.send(B.wire(B.udp(b"echo me", sport=4321)))
    got = await mon.get()
    assert got == B.want_udp(b"echo me", B.PC_IP, 4321, 7, B.ip_id_of(got))
    # the flashes end (FLASH_CYCLES = 5000 in this build)
    await ClockCycles(dut.eth_clk, 5100)
    assert int(dut.LED.value) & 3 == 0
    # display: SW15..14 = 00 shows pings answered | UDP sent, 01 frames ok | bad,
    # 11 UDP received | UDP dropped
    await ClockCycles(dut.eth_clk, 4)
    assert int(dut.shown.value) == (1 << 16) | 1, hex(int(dut.shown.value))
    dut.SW.value = 0x4000
    await ClockCycles(dut.eth_clk, 6)
    assert int(dut.shown.value) == (3 << 16) | 0, hex(int(dut.shown.value))
    dut.SW.value = 0xC000
    await ClockCycles(dut.eth_clk, 6)
    assert int(dut.shown.value) == (1 << 16) | 0, hex(int(dut.shown.value))
    mon.check()


@cocotb.test()
async def test_board_address_switches(dut):
    """SW7..0 = 42: the board is 192.168.7.42 with MAC ...:00:2a, and no longer .10"""
    phy, mon = await setup(dut, sw=42)
    await ClockCycles(dut.eth_clk, 100)
    mac, ip = "02:4a:46:50:00:2a", "192.168.7.42"
    await phy.send(B.wire(B.arp_request(target_ip=B.MY_IP)))
    assert await mon.get(timeout_us=30) is None
    await phy.send(B.wire(B.arp_request(target_ip=ip)))
    got = await mon.get()
    want = B.pad60(bytes(Ether(dst=B.PC_MAC, src=mac) /
                         ARP(op=2, hwsrc=mac, psrc=ip, hwdst=B.PC_MAC, pdst=B.PC_IP)))
    assert got == want, got.hex()
    assert (int(dut.LED.value) >> 8) == 42
    mon.check()


SEG_HEX = {0x3F: 0, 0x06: 1, 0x5B: 2, 0x4F: 3, 0x66: 4, 0x6D: 5, 0x7D: 6, 0x07: 7,
           0x7F: 8, 0x6F: 9, 0x77: 0xA, 0x7C: 0xB, 0x39: 0xC, 0x5E: 0xD, 0x79: 0xE, 0x71: 0xF}


async def read_display(dut):
    """the eight hex digits the display shows, read off the pins over one full scan
    (SCAN_LOG2 = 2 in this build: a digit every 4 clocks)"""
    digits = {}
    for _ in range(8 * 4 + 8):
        await RisingEdge(dut.eth_clk)
        an = int(dut.AN.value)
        seg = sum(int(getattr(dut, "C" + s).value) << k for k, s in enumerate("ABCDEFG"))
        assert int(dut.DP.value) == 1, "DP stays dark"
        lit = [d for d in range(8) if not (an >> d) & 1]
        assert len(lit) == 1, f"AN = {an:08b}: exactly one digit at a time"
        digits[lit[0]] = SEG_HEX[~seg & 0x7F]
    assert len(digits) == 8
    return sum(digits[d] << (4 * d) for d in range(8))


@cocotb.test()
async def test_board_display(dut):
    """the 7-segment display through its pins: every counter pair SW15..14 selects, and every
    hex glyph (sixteen pings walk the low digit of 'pings answered' through 0..F). The
    switches also walk every address bit both ways, live, and LED15..8 follow."""
    phy, mon = await setup(dut)
    for _ in range(400):
        await RisingEdge(dut.eth_clk)
        if int(dut.ETH_RSTN.value):
            break
    await phy.send(B.wire(B.arp_request()))
    assert await mon.get() == B.want_arp_reply()
    seen = set()
    for k in range(17):
        req = B.ping(b"glyph %d" % k, seq=k)
        await phy.send(B.wire(req))
        got = await mon.get()
        assert got == B.want_ping_reply(req, B.ip_id_of(got))
        await ClockCycles(dut.eth_clk, 4)
        shown = await read_display(dut)
        assert shown == ((k + 1) << 16), hex(shown)     # pings answered | UDP sent
        seen |= {(shown >> (4 * d)) & 0xF for d in range(8)}
    # fifteen echoes (UDP sent counts 1..15 on the display meanwhile), one bad frame, a
    # datagram to a port nobody listens on, and one more echo
    for k in range(15):
        await phy.send(B.wire(B.udp(b"e%d" % k, sport=2000 + k)))
        assert await mon.get() == B.want_udp(b"e%d" % k, B.PC_IP, 2000 + k, 7, 17 + k)
    bad = bytearray(B.wire(B.ping(b"bad")))
    bad[-1] ^= 0xFF
    await phy.send(bytes(bad))
    await phy.send(B.wire(B.udp(b"x", dport=9)))
    await phy.send(B.wire(B.udp(b"echo", sport=1234)))
    assert await mon.get() is not None
    await ClockCycles(dut.eth_clk, 20)
    want = {0: (17 << 16) | 16,                # pings answered | UDP sent
            1: (35 << 16) | 1,                 # frames ok (ARP + 17 pings + 17 UDP) | bad FCS
            2: (0 << 16) | 1,                  # ignored | ARP sent (our one ARP reply)
            3: (17 << 16) | 0}                 # UDP received | dropped
    for sel, v in want.items():
        dut.SW.value = sel << 14
        await ClockCycles(dut.eth_clk, 6)
        shown = await read_display(dut)
        assert shown == v, (sel, hex(shown), hex(v))
        seen |= {(shown >> (4 * d)) & 0xF for d in range(8)}
    assert seen == set(range(16)), sorted(seen)
    # every address switch both ways, read live: the LEDs show the octet (0 means .10)
    for sw in (0x55, 0xAA, 0xFF, 0x00):
        dut.SW.value = sw
        await ClockCycles(dut.eth_clk, 6)
        assert (int(dut.LED.value) >> 8) == (sw or 10), (hex(sw), hex(int(dut.LED.value)))
    mon.check()

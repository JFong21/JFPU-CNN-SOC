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


async def setup(dut, sw=0):
    cocotb.start_soon(Clock(dut.CLK100MHZ, 10, "ns").start())
    dut.SW.value = sw
    dut.CPU_RESETN.value = 0
    phy = B.PhyDriver(dut, clk=dut.eth_clk, crs_dv=dut.ETH_CRSDV, rxd=dut.ETH_RXD)
    mon = B.PhyMonitor(dut, clk=dut.eth_clk, tx_en=dut.ETH_TXEN, txd=dut.ETH_TXD)
    await ClockCycles(dut.CLK100MHZ, 10)
    dut.CPU_RESETN.value = 1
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

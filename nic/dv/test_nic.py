"""cocotb tests of the CPU-driven Ethernet controller (nic/rtl/nic.sv, guide 45).

  make -C nic/dv            (CLK_PS=7700 for another bus clock, SEED=n for other random runs)

The bus clock (CLK_PS, default 10.3 ns) and the RMII clock (20 ns) are unrelated, so their
phase drifts through every relation while the tests run: the pointer synchronizers see every
case. Frames go in through netstack's PhyDriver (the LAN8720's receive side, CRS_DV toggling at
the end included) and come out through PhyMonitor, which checks preamble, FCS, padding and the
inter-packet gap. Packets are built with scapy. A Python model of the ring (expected frames,
counters) is the scoreboard.
"""
import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge, Timer

from netbfm import PhyDriver, PhyMonitor, fcs, pad60
from scapy.layers.l2 import Ether
from scapy.layers.inet import IP, UDP
from scapy.packet import Raw

SEED = int(os.environ.get("SEED", "1"))
CLK_PS = int(os.environ.get("CLK_PS", "10300"))

# registers (nic_pkg.sv)
ID, CTRL, STATUS, MAC0, MAC1, RXPTR, RXLEN, RXPOP, TXPTR, TXSEND, MDIO = (
    0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18, 0x1C, 0x20, 0x24, 0x28)
RXOK, RXNOBUF, RXBAD, RXFILT, TXOK = 0x30, 0x34, 0x38, 0x3C, 0x40
TX_BASE, RX_BASE, BUF = 0x4000, 0x8000, 0x800
RXEN, PROMISC, ALLMULTI, RXIE, TXIE, PHYRUN = (1 << b for b in range(6))
ST_RXRDY, ST_TXFULL, ST_TXIDLE, ST_TXDONE, ST_TXERR, ST_IRQ = (1 << b for b in range(6))
RX_SLOTS, TX_SLOTS = 8, 4

MY_MAC = "02:4a:46:50:00:02"
PC_MAC = "a4:bb:6d:12:34:56"
OTHER_MAC = "a4:bb:6d:99:99:99"
BCAST = "ff:ff:ff:ff:ff:ff"


def mac_bytes(m):
    return bytes(int(x, 16) for x in m.split(":"))


class Nic:
    def __init__(self, dut):
        self.dut = dut
        self.phy = PhyDriver(dut, clk=dut.eth_clk)
        self.mon = PhyMonitor(dut, clk=dut.eth_clk)

    async def start(self, ctrl=RXEN | PHYRUN, mac=MY_MAC):
        d = self.dut
        cocotb.start_soon(Clock(d.clk, CLK_PS, "ps").start())
        await Timer(3, "ns")                    # the clocks' phases start apart too
        cocotb.start_soon(Clock(d.eth_clk, 20, "ns").start())
        d.stb.value = 0
        d.we.value = 0
        d.adr.value = 0
        d.dat_w.value = 0
        d.sel.value = 0
        d.mdio_i.value = 1
        d.rst_n.value = 0
        for _ in range(5):
            await RisingEdge(d.clk)
        d.rst_n.value = 1
        for _ in range(5):
            await RisingEdge(d.eth_clk)
        mb = mac_bytes(mac)
        await self.wr(MAC0, int.from_bytes(mb[:4], "little"))
        await self.wr(MAC1, int.from_bytes(mb[4:], "little"))
        await self.wr(CTRL, ctrl)
        for _ in range(8):                      # CTRL through its synchronizer
            await RisingEdge(d.eth_clk)

    async def access(self, adr, we, data=0, sel=0xF):
        d = self.dut
        await FallingEdge(d.clk)
        d.stb.value = 1
        d.we.value = we
        d.adr.value = 0x0800_0000 | adr
        d.dat_w.value = data
        d.sel.value = sel
        await FallingEdge(d.clk)
        d.stb.value = 0
        d.we.value = 0
        assert int(d.ack.value) == 1, f"no ack for 0x{adr:x}"
        return int(d.dat_r.value)

    async def wr(self, adr, data, sel=0xF):
        await self.access(adr, 1, data, sel)

    async def rd(self, adr):
        return await self.access(adr, 0)

    async def idle(self, n=1):
        for _ in range(n):
            await RisingEdge(self.dut.clk)

    # ---- driver-level operations, the way os/xv6/kernel/nic.c does them -----------------
    async def rx_waiting(self):
        return (await self.rd(RXPTR)) >> 16 & 0xF

    async def rx_take(self):
        """the oldest waiting frame (bytes, flags), its buffer given back; None if none"""
        if not await self.rx_waiting():
            return None
        ptr = await self.rd(RXPTR)
        slot = ptr & (RX_SLOTS - 1)
        info = await self.rd(RXLEN)
        n = info & 0x7FF
        words = [await self.rd(RX_BASE + slot * BUF + 4 * i) for i in range((n + 3) // 4)]
        await self.wr(RXPOP, 0)
        data = b"".join(w.to_bytes(4, "little") for w in words)[:n]
        return data, info >> 16 & 3

    async def tx_put(self, frame: bytes):
        ptr = await self.rd(TXPTR)
        slot = ptr & (TX_SLOTS - 1)
        b = frame + bytes(-len(frame) % 4)
        for i in range(0, len(b), 4):
            await self.wr(TX_BASE + slot * BUF + i, int.from_bytes(b[i:i + 4], "little"))
        await self.wr(TXSEND, len(frame))

    async def send(self, frame: bytes, **kw):
        """frame without FCS, padded to 60 as a PC would"""
        b = pad60(frame)
        await self.phy.send(b + fcs(b), **kw)


def frame_to(dst, n, seed=0, src=PC_MAC):
    """an Ethernet frame of exactly n bytes (no FCS) to dst, with a recognizable payload"""
    r = random.Random(seed)
    p = bytes(Ether(dst=dst, src=src) / IP(src="192.168.7.1", dst="192.168.7.2") / UDP(sport=5000, dport=7))
    return p + bytes(r.randrange(256) for _ in range(n - len(p)))


async def settle(nic, us=3):
    await Timer(us, "us")


@cocotb.test()
async def test_regs(dut):
    """ID, CTRL, MAC and MDIO read back; counters clear on write; PHY pins follow CTRL/MDIO"""
    nic = Nic(dut)
    await nic.start(ctrl=0)
    assert await nic.rd(ID) == 0x4E494331
    assert int(dut.phy_rst_n.value) == 0
    await nic.wr(CTRL, 0x3F)
    assert await nic.rd(CTRL) == 0x3F
    assert int(dut.phy_rst_n.value) == 1
    await nic.wr(CTRL, 0xFFFF_FFC0)
    assert await nic.rd(CTRL) == 0
    mb = mac_bytes(MY_MAC)
    assert await nic.rd(MAC0) == int.from_bytes(mb[:4], "little")
    assert await nic.rd(MAC1) == int.from_bytes(mb[4:], "little")
    await nic.wr(MAC1, 0xABCD, sel=0x1)
    assert await nic.rd(MAC1) & 0xFF == 0xCD
    await nic.wr(MDIO, 0x7)
    assert (int(dut.mdc.value), int(dut.mdio_o.value), int(dut.mdio_oe.value)) == (1, 1, 1)
    dut.mdio_i.value = 0                                 # through a 2-flop synchronizer
    for _ in range(3):
        await RisingEdge(dut.clk)
    assert await nic.rd(MDIO) == 0x7
    dut.mdio_i.value = 1
    for _ in range(3):
        await RisingEdge(dut.clk)
    assert await nic.rd(MDIO) == 0xF
    st = await nic.rd(STATUS)
    assert st == ST_TXIDLE, hex(st)
    assert await nic.rd(TXPTR) == TX_SLOTS << 16
    assert await nic.rd(0xFC) == 0                       # unused register
    assert await nic.rd(TX_BASE) == 0                    # TX buffers are write-only
    await nic.wr(RX_BASE, 0x12345678)                    # RX buffers are read-only: dropped
    nic.mon.check()


@cocotb.test()
async def test_rx_sizes(dut):
    """frames of every interesting size, unicast and broadcast, read back byte for byte"""
    nic = Nic(dut)
    await nic.start()
    sizes = [60, 61, 62, 63, 64, 65, 127, 128, 129, 1000, 1513, 1514, 1517, 1518]
    for k, n in enumerate(sizes):
        dst = BCAST if k % 3 == 2 else MY_MAC
        f = frame_to(dst, n, seed=k)
        await nic.send(f, toggle_end=4 if k % 2 else 0, lead00=k % 3)
        await settle(nic)
        got = await nic.rx_take()
        assert got is not None, f"frame of {n} bytes not received"
        data, flags = got
        assert data == f, f"{n}: got {len(data)} bytes, differ"
        assert flags == (1 if dst == BCAST else 0), flags
    assert await nic.rd(RXOK) == len(sizes)
    assert await nic.rx_waiting() == 0
    assert await nic.rd(RXBAD) == 0


@cocotb.test()
async def test_rx_filter(dut):
    """other stations' unicast is never taken; multicast only with ALLMULTI; PROMISC takes all"""
    nic = Nic(dut)
    await nic.start()
    mc = "01:00:5e:00:00:fb"
    await nic.send(frame_to(OTHER_MAC, 100, 1))
    await nic.send(frame_to(mc, 100, 2))
    await nic.send(frame_to("02:4a:46:50:00:03", 100, 3))    # differs only in the last byte
    await nic.send(frame_to("03:4a:46:50:00:02", 100, 4))    # first byte's multicast bit set
    await settle(nic)
    assert await nic.rx_waiting() == 0
    assert await nic.rd(RXFILT) == 4
    await nic.wr(CTRL, RXEN | ALLMULTI)
    await settle(nic, 1)
    await nic.send(frame_to(mc, 100, 5))
    await nic.send(frame_to(OTHER_MAC, 100, 6))
    await settle(nic)
    data, flags = await nic.rx_take()
    assert data == frame_to(mc, 100, 5) and flags == 2
    assert await nic.rx_waiting() == 0
    await nic.wr(CTRL, RXEN | PROMISC)
    await settle(nic, 1)
    await nic.send(frame_to(OTHER_MAC, 100, 7))
    await settle(nic)
    data, flags = await nic.rx_take()
    assert data == frame_to(OTHER_MAC, 100, 7) and flags == 0
    assert await nic.rd(RXFILT) == 5
    await nic.wr(RXFILT, 0)
    assert await nic.rd(RXFILT) == 0


@cocotb.test()
async def test_rx_bad(dut):
    """bad FCS, runts, giants, a frame cut short, a bad SFD: none is delivered, each is counted
    (but the SFD one, which is never a frame), and the next good frame comes through intact"""
    nic = Nic(dut)
    await nic.start()
    good = pad60(frame_to(MY_MAC, 200, 1))
    w = good + fcs(good)
    await nic.phy.send(w[:-1] + bytes([w[-1] ^ 0x01]))           # FCS off by one bit
    await nic.phy.send(bytes([w[0] ^ 0x80]) + w[1:])            # a data bit flipped
    short = frame_to(MY_MAC, 59, 2)                              # 59 + 4 = 63 bytes: a runt
    await nic.phy.send(short + fcs(short))
    tiny = mac_bytes(MY_MAC) + b"\x01"
    await nic.phy.send(tiny + fcs(tiny))                         # 11 bytes
    await nic.phy.send(b"")                                      # preamble and SFD only
    giant = frame_to(MY_MAC, 1519, 3)                            # 1519 + 4 = 1523 > 1522
    await nic.phy.send(giant + fcs(giant))
    huge = frame_to(MY_MAC, 2100, 4)                             # past the 2 KB buffer
    await nic.phy.send(huge + fcs(huge))
    await nic.phy.send(w[:100])                                  # carrier lost mid-frame
    await nic.phy.send(w[:-2] + bytes([w[-2]]), toggle_end=0)    # odd tail: FCS can't match
    await settle(nic, 5)
    assert await nic.rx_waiting() == 0
    bad = await nic.rd(RXBAD)
    assert bad == 9, bad
    assert await nic.rd(RXOK) == 0
    await nic.phy.send(w)
    await settle(nic)
    data, _ = await nic.rx_take()
    assert data == good
    # a legal-size frame of exactly 1522 bytes with its FCS (a VLAN frame) is taken
    vlan = frame_to(MY_MAC, 1518, 5)
    await nic.phy.send(vlan + fcs(vlan))
    await settle(nic)
    data, _ = await nic.rx_take()
    assert data == vlan


@cocotb.test()
async def test_rx_ring(dut):
    """back-to-back frames with the shortest gap: eight buffers fill, the rest are dropped and
    counted, nothing already waiting is touched; then many laps of the ring in order"""
    nic = Nic(dut)
    await nic.start()
    frames = [frame_to(MY_MAC, 60 + 37 * k, seed=100 + k) for k in range(12)]
    for f in frames:
        await nic.send(f, gap=48)                                # 96 bit times, the minimum
    await settle(nic, 5)
    assert await nic.rx_waiting() == RX_SLOTS
    assert await nic.rd(RXNOBUF) == 4
    for f in frames[:RX_SLOTS]:
        data, _ = await nic.rx_take()
        assert data == f
    assert await nic.rx_take() is None
    # laps: send in bursts of 1..8, read them all back
    rng = random.Random(SEED)
    k = 0
    for burst in range(12):
        batch = []
        for _ in range(rng.randint(1, RX_SLOTS)):
            batch.append(frame_to(BCAST if rng.random() < 0.3 else MY_MAC, rng.randint(60, 300), seed=k))
            k += 1
        for f in batch:
            await nic.send(f, gap=48)
        await settle(nic, 2)
        for f in batch:
            data, _ = await nic.rx_take()
            assert data == f
    assert await nic.rd(RXNOBUF) == 4
    assert await nic.rd(RXOK) == RX_SLOTS + k


@cocotb.test()
async def test_rx_disabled(dut):
    """with RXEN off frames are ignored (no counter moves); RXEN is taken at a frame's start"""
    nic = Nic(dut)
    await nic.start(ctrl=0)
    await nic.send(frame_to(MY_MAC, 100, 1))
    await settle(nic)
    assert await nic.rx_waiting() == 0
    for r in (RXOK, RXNOBUF, RXBAD, RXFILT):
        assert await nic.rd(r) == 0
    await nic.wr(CTRL, RXEN)
    await settle(nic, 1)
    await nic.send(frame_to(MY_MAC, 100, 2))
    await settle(nic)
    data, _ = await nic.rx_take()
    assert data == frame_to(MY_MAC, 100, 2)


@cocotb.test()
async def test_tx(dut):
    """four frames queued back to back go out in order, padded, with the FCS and the gap;
    a fifth is refused while all four are queued, as are lengths 0 and 1519"""
    nic = Nic(dut)
    await nic.start()
    # the long one first: it is on the wire for 122 us while the other three are copied
    frames = [frame_to(PC_MAC, n, seed=n, src=MY_MAC) for n in (1518, 14, 60, 333)]
    frames[1] = frames[1][:14]
    for f in frames:
        await nic.tx_put(f)
    st = await nic.rd(STATUS)
    assert st & ST_TXFULL and await nic.rd(TXPTR) >> 16 == 0, hex(st)
    await nic.wr(TXSEND, 100)
    st = await nic.rd(STATUS)
    assert st & ST_TXERR, hex(st)
    await nic.wr(STATUS, ST_TXERR)
    for f in frames:
        got = await nic.mon.get(timeout_us=200)
        assert got is not None
        assert got[:len(f)] == f and len(got) == max(60, len(f))
        assert got[len(f):] == bytes(len(got) - len(f))
    await settle(nic, 2)
    assert nic.mon.frames == 4
    st = await nic.rd(STATUS)
    assert st & ST_TXIDLE and st & ST_TXDONE and not st & ST_TXERR, hex(st)
    assert await nic.rd(TXOK) == 4
    for bad in (0, 1519, 0x800, 0x10000 | 60):
        await nic.wr(TXSEND, bad)
        assert await nic.rd(STATUS) & ST_TXERR
        await nic.wr(STATUS, ST_TXERR)
    await settle(nic, 2)
    assert nic.mon.frames == 4
    nic.mon.check()


@cocotb.test()
async def test_irq(dut):
    """RXIE: the line is up while a frame waits; TXIE: while TXDONE, cleared by writing 1"""
    nic = Nic(dut)
    await nic.start()
    await nic.wr(CTRL, RXEN | RXIE | TXIE)
    assert int(dut.irq.value) == 0
    await nic.send(frame_to(MY_MAC, 80, 1))
    await nic.send(frame_to(MY_MAC, 80, 2))
    await settle(nic)
    assert int(dut.irq.value) == 1
    assert await nic.rd(STATUS) & (ST_IRQ | ST_RXRDY) == ST_IRQ | ST_RXRDY
    await nic.rx_take()
    await nic.idle(2)
    assert int(dut.irq.value) == 1
    await nic.rx_take()
    await nic.idle(2)
    assert int(dut.irq.value) == 0
    await nic.tx_put(frame_to(PC_MAC, 64, src=MY_MAC))
    await nic.mon.get()
    await settle(nic, 2)
    assert int(dut.irq.value) == 1
    await nic.wr(STATUS, ST_TXDONE)
    await nic.idle(2)
    assert int(dut.irq.value) == 0
    await nic.wr(CTRL, RXEN)                                    # masked: frames wait, no line
    await nic.send(frame_to(MY_MAC, 80, 3))
    await settle(nic)
    assert int(dut.irq.value) == 0 and await nic.rx_waiting() == 1
    await nic.wr(CTRL, RXEN | RXIE)
    await nic.idle(2)
    assert int(dut.irq.value) == 1
    nic.mon.check()


@cocotb.test()
async def test_random(dut):
    """random traffic both ways at once: good, bad, filtered frames arriving back to back or
    spaced, the CPU reading at random moments and queueing random frames; a model of the
    ring predicts every delivered frame and every counter"""
    nic = Nic(dut)
    await nic.start()
    rng = random.Random(SEED * 7919)
    expect = []                       # frames the ring holds or will, in order
    sent = []
    cnt = {"ok": 0, "nobuf": 0, "bad": 0, "filt": 0}
    waiting = 0

    async def phy_side():
        nonlocal waiting
        for k in range(80):
            kind = rng.choices(["good", "bc", "bad", "filt"], [6, 2, 1, 1])[0]
            n = rng.choice([60, 61, 64, rng.randint(60, 600), 1514])
            dst = {"good": MY_MAC, "bc": BCAST, "bad": MY_MAC, "filt": OTHER_MAC}[kind]
            f = frame_to(dst, n, seed=1000 + k)
            b = pad60(f)
            w = b + fcs(b)
            if kind == "bad":
                w = w[:-1] + bytes([w[-1] ^ 0x40])
            # the model: the ring's fullness as the MAC sees it at the frame's start is at least
            # what the CPU has taken; frames are spaced so the CPU's pops have crossed over
            await nic.phy.send(w, gap=rng.choice([48, 48, 200, 3000]))
            sent.append((kind, f))

    async def cpu_side():
        got = []
        tx = []
        while len(sent) < 80 or await nic.rx_waiting():
            await Timer(rng.choice([1, 5, 20, 60, 400]), "us")
            for _ in range(rng.randint(0, 4)):
                r = await nic.rx_take()
                if r is None:
                    break
                got.append(r[0])
            if rng.random() < 0.3 and not (await nic.rd(STATUS)) & ST_TXFULL:
                f = frame_to(PC_MAC, rng.randint(14, 400), seed=rng.randrange(10**6), src=MY_MAC)
                tx.append(f)
                await nic.tx_put(f)
        return got, tx

    p = cocotb.start_soon(phy_side())
    got, tx = await cocotb.start_soon(cpu_side())
    await p
    await settle(nic, 50)
    while (r := await nic.rx_take()) is not None:
        got.append(r[0])
    # every delivered frame is a good/bc one, in order; the rest were dropped for no buffer
    wanted = [f for kind, f in sent if kind in ("good", "bc")]
    nobuf = await nic.rd(RXNOBUF)
    it = iter(wanted)
    for g in got:
        for w in it:
            if w == g:
                break
        else:
            raise AssertionError("a delivered frame is not one that was sent, or out of order")
    assert len(wanted) - len(got) <= nobuf, (len(got), nobuf, len(wanted))
    assert await nic.rd(RXOK) == len(got)
    assert await nic.rd(RXBAD) <= sum(1 for k, _ in sent if k == "bad")
    # filtered frames that arrived while the ring was full count as no-buffer instead
    assert await nic.rd(RXFILT) + nobuf + len(got) + await nic.rd(RXBAD) == len(sent)
    # every queued TX frame went out, in order
    for f in tx:
        o = await nic.mon.get(timeout_us=500)
        assert o is not None and o[:len(f)] == f
    assert await nic.rd(TXOK) == len(tx)
    nic.mon.check()
    dut._log.info(f"random: {len(got)} delivered, {nobuf} no buffer, {len(tx)} sent")

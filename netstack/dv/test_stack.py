"""cocotb tests of net_stack with the app side driven directly: what an app other than the
echo would do. Covers sending to any IP (ARP lookup, broadcast), payloads longer than one
datagram can carry, an app that is slow to take received data (tready low), and the AXI-Stream
rules on m_* (tvalid holds until tready, data and tuser stay still).

    make -C netstack/dv stack
"""
import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly

from scapy.layers.inet import UDP

import netbfm as B
import fcov

SEED = int(os.environ.get("SEED", "1"))
ARP_TIMEOUT = int(os.environ.get("ARP_TIMEOUT", "3000"))   # dv/Makefile builds with this


class App:
    """drives s_* (datagrams to send) and takes m_* (datagrams received)"""

    def __init__(self, dut, rng, ready_prob=1.0):
        self.dut = dut
        self.rng = rng
        self.ready_prob = ready_prob
        self.rx = []                  # (sip, sport, dport, len, payload)
        self.errors = []
        dut.s_tvalid.value = 0
        dut.s_tlast.value = 0
        dut.s_tdata.value = 0
        dut.s_tuser.value = 0
        dut.m_tready.value = 0
        cocotb.start_soon(self._rx())

    async def _rx(self):
        # drive tready after a falling edge, then sample both sides once they settle in
        # that half cycle: a beat moves on the next rising edge when both were high
        dut = self.dut
        cur = []
        held = None                   # (data, last, user) offered but not taken yet
        while True:
            await FallingEdge(dut.clk)
            dut.m_tready.value = int(self.rng.random() < self.ready_prob)
            await ReadOnly()
            v = int(dut.m_tvalid.value)
            r = int(dut.m_tready.value)
            if held is not None and not v:
                self.errors.append("m_tvalid dropped before tready")
            if v:
                beat = (int(dut.m_tdata.value), int(dut.m_tlast.value), int(dut.m_tuser.value))
                if held is not None and beat != held:
                    self.errors.append(f"m_* changed while waiting for tready: {held} -> {beat}")
                held = None if r else beat
                if r:
                    cur.append(beat[0])
                    if beat[1]:
                        u = beat[2]
                        self.rx.append((u >> 43, (u >> 27) & 0xFFFF, (u >> 11) & 0xFFFF,
                                        u & 0x7FF, bytes(cur)))
                        cur = []
            else:
                held = None

    async def send(self, dip, dport, sport, payload, gaps=False):
        dut = self.dut
        user = (B.ip_int(dip) << 32) | (dport << 16) | sport
        await FallingEdge(dut.clk)
        for k, b in enumerate(payload):
            while gaps and self.rng.random() < 0.3:     # tvalid may go low between beats
                dut.s_tvalid.value = 0
                await FallingEdge(dut.clk)
            dut.s_tvalid.value = 1
            dut.s_tdata.value = b
            dut.s_tlast.value = int(k == len(payload) - 1)
            dut.s_tuser.value = user
            while True:                  # the beat moves at the next rising edge if tready
                await ReadOnly()
                ready = int(dut.s_tready.value)
                await FallingEdge(dut.clk)
                if ready:
                    break
        dut.s_tvalid.value = 0
        dut.s_tlast.value = 0


async def setup(dut, ready_prob=1.0):
    cocotb.start_soon(Clock(dut.clk, 20, "ns").start())
    dut.my_mac.value = B.mac_int(B.MY_MAC)
    dut.my_ip.value = B.ip_int(B.MY_IP)
    phy = B.PhyDriver(dut)
    mon = B.PhyMonitor(dut)
    app = App(dut, random.Random(SEED), ready_prob)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    cocotb.start_soon(fcov.sampler(dut, dut.clk))
    return phy, mon, app


@cocotb.test()
async def test_send_broadcast(dut):
    """255.255.255.255 needs no ARP: straight out to ff:ff:ff:ff:ff:ff"""
    phy, mon, app = await setup(dut)
    await app.send("255.255.255.255", 5006, 4000, b"hello, everyone")
    got = await mon.get()
    assert got == B.want_udp(b"hello, everyone", "255.255.255.255", 5006, 4000, 0, dst_mac=B.BCAST), got.hex()
    mon.check()


@cocotb.test()
async def test_send_arp_then_cached(dut):
    """first datagram to a host: ARP request, reply, datagram. The second goes straight out."""
    phy, mon, app = await setup(dut)
    rng = random.Random(SEED)
    host_mac, host_ip = "00:0e:c6:aa:bb:cc", "192.168.7.200"
    p1 = B.rand_payload(rng, 100)
    cocotb.start_soon(app.send(host_ip, 9000, 1111, p1, gaps=True))
    got = await mon.get()
    assert got == B.want_arp_request(host_ip), got.hex()
    await phy.send(B.wire(B.arp_reply_to_board(host_mac, host_ip)))
    got = await mon.get()
    assert got == B.want_udp(p1, host_ip, 9000, 1111, B.ip_id_of(got), dst_mac=host_mac)
    p2 = B.rand_payload(rng, 1)
    await app.send(host_ip, 9001, 1112, p2)
    got = await mon.get()
    assert got == B.want_udp(p2, host_ip, 9001, 1112, B.ip_id_of(got), dst_mac=host_mac)
    assert B.stats(dut)["arp_tx"] == 1
    mon.check()


@cocotb.test()
async def test_send_too_long(dut):
    """the app streams more than 1472 bytes: the datagram carries the first 1472"""
    phy, mon, app = await setup(dut)
    pay = bytes(range(256)) * 7                  # 1792 bytes
    await app.send("255.255.255.255", 7, 7, pay)
    got = await mon.get()
    assert got == B.want_udp(pay[:1472], "255.255.255.255", 7, 7, 0, dst_mac=B.BCAST)
    mon.check()


@cocotb.test()
async def test_receive_slow_app(dut):
    """the app takes received bytes when it likes (tready random): every datagram arrives
    whole, with its sender's IP/ports and length, and m_* obeys AXI-Stream"""
    phy, mon, app = await setup(dut, ready_prob=0.3)
    rng = random.Random(SEED + 1)
    sent = []
    for k in range(12):
        pay = B.rand_payload(rng, rng.choice([1, 2, 17, 100, 1472]))
        ip = f"192.168.7.{rng.randint(2, 250)}"
        sp, dp = rng.randint(1, 65535), rng.randint(1, 65535)
        await phy.send(B.wire(B.udp(pay, dport=dp, sport=sp, src_ip=ip)))
        sent.append((B.ip_int(ip), sp, dp, len(pay), pay))
    for _ in range(200):
        if len(app.rx) == len(sent):
            break
        await ClockCycles(dut.clk, 1000)
    # two buffers: a datagram arriving while both still wait for the slow app is dropped
    dropped = B.stats(dut)["rx_drop"]
    assert len(app.rx) + dropped == len(sent)
    k = 0
    for r in app.rx:
        while sent[k] != r:
            k += 1
        k += 1
    assert not app.errors, app.errors[:5]
    assert await mon.get(timeout_us=20) is None
    mon.check()


@cocotb.test()
async def test_send_while_receiving(dut):
    """the app sends (slowly, with gaps) while datagrams arrive. Sending goes first, so
    received datagrams wait in the two buffers and later ones can be dropped (rx_drop):
    every sent datagram goes out, and the received ones that were kept arrive in order"""
    phy, mon, app = await setup(dut, ready_prob=0.5)
    rng = random.Random(SEED + 2)
    ins = [B.rand_payload(rng, rng.randint(1, 200)) for _ in range(6)]
    outs = [B.rand_payload(rng, rng.randint(1, 200)) for _ in range(6)]

    async def sender():
        for p in outs:
            await app.send("255.255.255.255", 5, 6, p, gaps=True)
    task = cocotb.start_soon(sender())
    for p in ins:
        await phy.send(B.wire(B.udp(p, dport=1, sport=2)), gap=400)
    await task
    for k, p in enumerate(outs):
        got = await mon.get()
        assert got is not None, f"datagram {k} not sent"
        assert got == B.want_udp(p, "255.255.255.255", 5, 6, k, dst_mac=B.BCAST), k
    await ClockCycles(dut.clk, 2000)
    got = [r[4] for r in app.rx]
    it = iter(ins)
    assert all(any(g == p for p in it) for g in got), "received out of order"
    assert len(got) + B.stats(dut)["rx_drop"] == len(ins)
    dut._log.info(f"{len(got)} of {len(ins)} received datagrams kept")
    assert not app.errors, app.errors[:5]
    mon.check()


@cocotb.test()
async def test_app_cannot_starve_rx(dut):
    """an app that sends nonstop (tvalid never drops between datagrams) still lets ARP and
    ping through: after each app datagram, a waiting received frame goes first"""
    phy, mon, app = await setup(dut)
    stop = False

    async def flood():
        k = 0
        while not stop:
            await app.send("255.255.255.255", 9, 9, bytes([k & 0xFF]) * 200)
            k += 1
    cocotb.start_soon(flood())
    req = B.ping(b"are you there")
    await phy.send(B.wire(req))
    await phy.send(B.wire(B.arp_request()))
    seen = set()
    for _ in range(20):
        got = await mon.get()
        assert got is not None
        if got[12:14] == b"\x08\x06":
            assert got == B.want_arp_reply()
            seen.add("arp")
        elif got[23] == 1:
            assert got == B.want_ping_reply(req, B.ip_id_of(got))
            seen.add("ping")
        if len(seen) == 2:
            break
    stop = True
    assert seen == {"arp", "ping"}, seen
    mon.check()


@cocotb.test()
async def test_ping_overtakes_held_udp(dut):
    """the app waits to send to a host that hasn't answered ARP yet (s_tvalid up). A datagram
    arrives, then a ping: the datagram has to wait (nothing is delivered while the app waits
    to send), but the newer ping must not wait behind it. When the ARP reply comes, the app's
    datagram goes out, and only then is the held datagram delivered."""
    phy, mon, app = await setup(dut)
    host_mac, host_ip = "00:0e:c6:01:02:03", "192.168.7.77"
    n0 = fcov.cov().bins["eng:pick:newer_overtakes"]     # the count runs over the whole module
    out = b"to a new host"
    task = cocotb.start_soon(app.send(host_ip, 4000, 4001, out))
    assert await mon.get() == B.want_arp_request(host_ip)
    held = b"held behind the app"
    await phy.send(B.wire(B.udp(held, dport=3000, sport=3001)))
    req = B.ping(b"me first")
    await phy.send(B.wire(req))
    got = await mon.get()
    assert got == B.want_ping_reply(req, B.ip_id_of(got)), "the ping didn't overtake"
    assert app.rx == [], "a datagram was delivered while the app waited to send"
    assert fcov.cov().bins["eng:pick:newer_overtakes"] > n0, "the ping wasn't picked over the older slot"
    await phy.send(B.wire(B.arp_reply_to_board(host_mac, host_ip)))
    await task
    got = await mon.get()
    assert got == B.want_udp(out, host_ip, 4000, 4001, B.ip_id_of(got), dst_mac=host_mac)
    await ClockCycles(dut.clk, 500)
    assert [r[4] for r in app.rx] == [held]
    assert not app.errors, app.errors[:5]
    mon.check()


@cocotb.test()
async def test_arp_reply_beats_timeout(dut):
    """the ARP timer runs out while the engine is busy (here: copying a long ping), and the
    host's ARP reply has arrived meanwhile. Back in IDLE the reply must be learned first, so
    the datagram goes out to the host instead of another request (or a give-up)."""
    phy, mon, app = await setup(dut)
    host_mac, host_ip = "00:0e:c6:04:05:06", "192.168.7.78"
    out = b"answer arrived late"
    n0 = fcov.cov().bins["eng:app:answer_first"]
    task = cocotb.start_soon(app.send(host_ip, 4000, 0xF05E, out))
    assert await mon.get() == B.want_arp_request(host_ip)
    # Time a 1000-byte ping so that it ends ~650 clocks before the timer's *second* run-out:
    # the engine copies it for 1000 clocks, the ARP reply right behind it lands ~300 clocks
    # in, and the timer runs out during the copy. (The first run-out, while the ping is
    # still arriving, just sends the second request.)
    await FallingEdge(dut.clk)
    left = int(dut.u_engine.arp_tmr.value)
    req = B.ping(bytes(1000))
    wire = B.wire(req)
    dur = (8 + len(wire)) * 4 + 1                 # PhyDriver: one dibit a clock
    await ClockCycles(dut.clk, left + ARP_TIMEOUT + 45 - 650 - dur)
    await phy.send(wire, gap=12)
    await phy.send(B.wire(B.arp_reply_to_board(host_mac, host_ip)))
    await task
    frames = []
    while (got := await mon.get(timeout_us=200)) is not None:
        frames.append(got)
    reqs = [f for f in frames if f == B.want_arp_request(host_ip)]
    pings = [f for f in frames if f[23] == 1 and f == B.want_ping_reply(req, B.ip_id_of(f))]
    outs = [f for f in frames if f == B.want_udp(out, host_ip, 4000, 0xF05E, B.ip_id_of(f),
                                                 dst_mac=host_mac)]
    assert len(reqs) + len(pings) + len(outs) == len(frames), [f[:42].hex() for f in frames]
    assert len(pings) == 1 and len(outs) == 1, [f[:42].hex() for f in frames]
    # one request after the first (the first run-out's); another would mean the run-out
    # during the copy asked again although the answer was waiting
    assert len(reqs) == 1 and frames[-1] in outs, [f[:42].hex() for f in frames]
    assert fcov.cov().bins["eng:app:answer_first"] > n0, "the timer didn't run out first"
    s = B.stats(dut)
    assert s["arp_tx"] == 1 + len(reqs) and s["udp_drop"] == 0, s
    mon.check()


@cocotb.test()
async def test_give_up_many(dut):
    """fifteen datagrams in a row to a host that never answers: each gets ARP_TRIES requests,
    is then taken from the app and dropped (udp_drop counts 1..15), and the stack still
    answers a ping afterwards"""
    phy, mon, app = await setup(dut)
    ghost = "192.168.7.250"
    for k in range(15):
        await app.send(ghost, 1000 + k, 2000 + k, bytes([k]) * (k + 1))
        assert B.stats(dut)["udp_drop"] == k + 1
    reqs = []
    while (got := await mon.get(timeout_us=5)) is not None:
        reqs.append(got)
    assert reqs == [B.want_arp_request(ghost)] * 45, len(reqs)
    s = B.stats(dut)
    assert s["arp_tx"] == 45 and s["udp_tx"] == 0, s
    await phy.send(B.wire(B.arp_request()))
    assert await mon.get() == B.want_arp_reply()
    req = B.ping(b"still here")
    await phy.send(B.wire(req))
    got = await mon.get()
    assert got == B.want_ping_reply(req, B.ip_id_of(got))
    mon.check()

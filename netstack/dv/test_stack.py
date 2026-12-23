"""cocotb tests of net_stack with the app side driven directly: what an app other than the
echo would do. Covers sending to any IP (ARP lookup, broadcast), payloads longer than one
datagram can carry, an app that is slow to take received data (tready low), and the AXI-Stream
rules on m_* (tvalid holds until tready, data and tuser stay still). Built with TCP_EN = 1:
the TCP app's streams (tm_*, ts_*) are driven directly too (TcpApp, the test_tcp_* tests).

    make -C netstack/dv stack
"""
import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly

from scapy.layers.inet import IP, TCP, UDP
from scapy.layers.l2 import Ether
from scapy.packet import Raw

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


TCP_RX_F = [("smac", 48), ("sip", 32), ("sport", 16), ("dport", 16), ("seq", 32), ("ack", 32),
            ("flags", 6), ("len", 11)]
TCP_TX_F = [("dmac", 48), ("dip", 32), ("dport", 16), ("sport", 16), ("seq", 32), ("ack", 32),
            ("flags", 6), ("win", 16), ("mss", 1), ("nodata", 1)]


def unpack(v, fields):
    out = {}
    for name, w in reversed(fields):
        out[name] = v & ((1 << w) - 1)
        v >>= w
    return out


def pack(d, fields):
    v = 0
    for name, w in fields:
        v = (v << w) | (d[name] & ((1 << w) - 1))
    return v


tcp_app = None                            # this test's TcpApp (setup makes it)


class TcpApp:
    """drives ts_* (segments to send) and takes tm_* (segments received), like App"""

    def __init__(self, dut, rng, ready_prob=1.0):
        self.dut = dut
        self.rng = rng
        self.ready_prob = ready_prob
        self.hold = False                 # keep tm_tready low (busy)
        self.rx = []                      # (meta dict, payload)
        self.errors = []
        dut.ts_tvalid.value = 0
        dut.ts_tlast.value = 0
        dut.ts_tdata.value = 0
        dut.ts_tuser.value = 0
        dut.tm_tready.value = 1
        cocotb.start_soon(self._rx())

    async def _rx(self):
        dut = self.dut
        cur = []
        held = None
        while True:
            await FallingEdge(dut.clk)
            dut.tm_tready.value = int(not self.hold and self.rng.random() < self.ready_prob)
            await ReadOnly()
            v = int(dut.tm_tvalid.value)
            r = int(dut.tm_tready.value)
            if held is not None and not v:
                self.errors.append("tm_tvalid dropped before tready")
            if v:
                beat = (int(dut.tm_tdata.value), int(dut.tm_tlast.value), int(dut.tm_tuser.value))
                if held is not None and beat != held:
                    self.errors.append(f"tm_* changed while waiting for tready: {held} -> {beat}")
                held = None if r else beat
                if r:
                    cur.append(beat[0])
                    if beat[1]:
                        m = unpack(beat[2], TCP_RX_F)
                        pay = bytes(cur) if m["len"] else b""
                        if m["len"] == 0 and len(cur) != 1:
                            self.errors.append("a segment without payload must be one beat")
                        self.rx.append((m, pay))
                        cur = []
            else:
                held = None

    async def send(self, meta, payload, gaps=False):
        """meta: TCP_TX_F fields (nodata is set from the payload); payload b"" sends one beat.
        gaps: tvalid goes low between beats now and then"""
        dut = self.dut
        meta = dict({"mss": 0}, **meta, nodata=int(len(payload) == 0))
        user = pack(meta, TCP_TX_F)
        beats = payload or bytes([0xEE])  # the nodata beat's data must be ignored
        await FallingEdge(dut.clk)
        for k, b in enumerate(beats):
            while gaps and k and self.rng.random() < 0.3:
                dut.ts_tvalid.value = 0
                await FallingEdge(dut.clk)
            dut.ts_tvalid.value = 1
            dut.ts_tdata.value = b
            dut.ts_tlast.value = int(k == len(beats) - 1)
            dut.ts_tuser.value = user
            while True:
                await ReadOnly()
                ready = int(dut.ts_tready.value)
                await FallingEdge(dut.clk)
                if ready:
                    break
        dut.ts_tvalid.value = 0
        dut.ts_tlast.value = 0


async def setup(dut, ready_prob=1.0, tcp_ready_prob=1.0):
    cocotb.start_soon(Clock(dut.clk, 20, "ns").start())
    dut.my_mac.value = B.mac_int(B.MY_MAC)
    dut.my_ip.value = B.ip_int(B.MY_IP)
    phy = B.PhyDriver(dut)
    mon = B.PhyMonitor(dut)
    app = App(dut, random.Random(SEED), ready_prob)
    global tcp_app
    tcp_app = TcpApp(dut, random.Random(SEED + 100), tcp_ready_prob)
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


# ---- crossed coverage: everything at once ----------------------------------------------------
HOSTS = {f"192.168.7.{100 + k}": f"00:0e:c6:10:00:{k:02x}" for k in range(6)}   # answer ARP
HOSTS[B.PC_IP] = B.PC_MAC
GHOSTS = ["192.168.7.240", "192.168.7.241"]                                       # never answer
EXTRA = {f"192.168.7.{150 + k}": f"00:0e:c6:20:00:{k:02x}" for k in range(4)}    # talk, never asked
TALKERS = {**HOSTS, **EXTRA}
EVIL = "66:66:66:66:66:66"


def size_pick(rng, top):
    """a payload size, biased to the edges: 1, padded, middle, exactly the maximum, beyond"""
    k = rng.random()
    if k < 0.25:
        return rng.randint(1, 17)
    if k < 0.35:
        return top
    if k < 0.40:
        return rng.randint(top + 1, top + 100)
    if k < 0.5:
        return rng.randint(top - 30, top)
    return rng.randint(18, 400)


class Board:
    """The scoreboard: every frame the stack sends must be explained by something it was sent
    or asked to do, in order where order is defined; drops only where the stack may drop."""

    def __init__(self, dut, mon, app, rng):
        self.dut, self.mon, self.app, self.rng = dut, mon, app, rng
        self.arp_asked = {}          # want_arp_reply bytes -> count (requests sent to us)
        self.pings = []              # echo requests sent to us, not answered yet
        self.outs = []               # the app's datagrams in order: [dip, dport, sport, pay,
                                     # ARP requests seen for it]
        self.sent_udp = []           # UDP payloads sent to us (in order), (sip, sport, dport, pay)
        self.n = {"arp_rep": 0, "arp_req": 0, "ping": 0, "udp": 0, "dropped": 0, "bad_fcs": 0,
                  "good": 0, "not_us": 0, "arp_in": 0}
        self.ip_id = None            # IPv4 frames out carry ids counting up by one
        self.errors = []
        self.replies = []            # ARP replies to send (host answers), priority over traffic
        cocotb.start_soon(self._run())

    def drop_ok(self, d):
        """only a datagram whose ARP got ARP_TRIES requests unanswered (never a broadcast)"""
        return d[0] != "255.255.255.255" and d[4] == 3

    async def _run(self):
        while True:
            f = await self.mon.get(timeout_us=10 ** 6)
            if f is None:
                continue
            self.check(f)

    def check(self, f):
        et = f[12:14]
        if et == b"\x08\x06":
            if f[20:22] == b"\x00\x02":                       # the board answering a request
                if self.arp_asked.get(f, 0) > 0:
                    self.arp_asked[f] -= 1
                    self.n["arp_rep"] += 1
                    return
            else:
                ip = ".".join(str(x) for x in f[38:42])
                # for a datagram the app has offered and that hasn't gone out: a retry can
                # leave after the app moved on (it waited in SEND behind a long frame)
                d = next((d for d in self.outs if d[0] == ip and d[4] < 3), None)
                if d is not None and f == B.want_arp_request(ip):
                    d[4] += 1
                    self.n["arp_req"] += 1
                    if ip in HOSTS:                           # it answers, soon
                        self.replies.append(B.wire(B.arp_reply_to_board(HOSTS[ip], ip)))
                    return
        if et == b"\x08\x00":
            iid = B.ip_id_of(f)
            if self.ip_id is not None and iid != (self.ip_id + 1) & 0xFFFF:
                self.errors.append(f"IP id {iid} after {self.ip_id}")
            self.ip_id = iid
        if et == b"\x08\x06":
            pass
        elif et == b"\x08\x00" and f[23] == 1:
            for k, req in enumerate(self.pings):
                if f == B.want_ping_reply(req, B.ip_id_of(f)):
                    del self.pings[k]
                    self.n["ping"] += 1
                    return
        elif et == b"\x08\x00" and f[23] == 17:
            for k, (dip, dport, sport, pay, _) in enumerate(self.outs):
                mac = B.BCAST if dip == "255.255.255.255" else HOSTS.get(dip, "?")
                if f == B.want_udp(pay[:1472], dip, dport, sport, B.ip_id_of(f), dst_mac=mac):
                    skipped = self.outs[:k]
                    if not all(self.drop_ok(d) for d in skipped):
                        self.errors.append(f"datagram dropped without 3 unanswered ARP "
                                           f"requests: {[d[:3] + [d[4]] for d in skipped]}")
                    self.n["dropped"] += len(skipped)
                    del self.outs[:k + 1]
                    self.n["udp"] += 1
                    return
        self.errors.append(f"unexplained frame {f[:48].hex()}")


async def app_sender(app, board, rng, plan, stop):
    for dip, size, gaps in plan:
        if stop[0]:
            break
        pay = B.rand_payload(rng, size)
        dport, sport = rng.randrange(1, 65536), rng.randrange(1, 65536)
        board.outs.append([dip, dport, sport, pay, 0])
        await app.send(dip, dport, sport, pay, gaps=gaps)
        await ClockCycles(app.dut.clk, rng.choice((0, 0, 5, 200, 3000)))


async def phy_sender(phy, board, rng, n_frames, mood):
    """random received traffic; host ARP answers jump the queue"""
    sent = 0
    while sent < n_frames or board.replies:
        if board.replies:
            await ClockCycles(phy.clk, rng.randrange(0, 600))
            board.n["good"] += 1
            board.n["arp_in"] += 1
            await phy.send(board.replies.pop(0), gap=rng.choice((12, 48)))
            continue
        sent += 1
        k = rng.random()
        if mood.get("no_udp") and 0.45 <= k < 0.85:          # pings instead of datagrams
            k = rng.uniform(0.2, 0.45)
        ip = rng.choice(list(TALKERS))
        mac = TALKERS[ip]
        gap = rng.choice((12, 12, 48, 400, mood["gap"]))
        if k < 0.12:                                             # ARP request to us
            if rng.random() < 0.15:
                mac, ip = EVIL, rng.choice(("0.0.0.0", "224.0.0.251", B.MY_IP))
            pkt = B.arp_request(src_mac=mac, src_ip=ip)
            w = B.want_arp_reply(mac, ip)
            board.arp_asked[w] = board.arp_asked.get(w, 0) + 1
        elif k < 0.2:                                            # an ARP reply nobody asked for
            if rng.random() < 0.3:
                ip = rng.choice(("0.0.0.0", B.MY_IP, "239.1.2.3"))
            pkt = B.arp_reply_to_board(mac, ip)
            board.n["arp_in"] += 1
        elif k < 0.45:                                           # ping
            pkt = B.ping(B.rand_payload(rng, size_pick(rng, 1472) % 1473), ident=rng.randrange(65536),
                         seq=rng.randrange(65536), src_mac=mac, src_ip=ip)
            if rng.random() < 0.1:
                pkt = B.ping(b"", ident=rng.randrange(65536), src_mac=mac, src_ip=ip)
            board.pings.append(pkt)
        elif k < 0.85:                                           # a datagram to us
            pay = B.rand_payload(rng, min(size_pick(rng, 1472), 1472))
            sp, dp = rng.randrange(1, 65536), rng.randrange(1, 65536)
            pkt = B.udp(pay, dport=dp, sport=sp, src_mac=mac, src_ip=ip)
            board.sent_udp.append((B.ip_int(ip), sp, dp, pay))
        elif k < 0.92:                                           # not for us
            from scapy.layers.inet import IP
            from scapy.layers.l2 import Ether
            pkt = (Ether(dst=B.MY_MAC, src=mac) / IP(src=ip, dst="192.168.7.99") /
                   UDP(sport=1, dport=2) / b"not for you")
            board.n["not_us"] += 1
        else:                                                    # damaged on the wire
            w = bytearray(B.wire(B.ping(b"damaged", src_mac=mac, src_ip=ip)))
            w[-1] ^= 0x5A
            board.n["bad_fcs"] += 1
            await phy.send(bytes(w), gap=gap)
            continue
        board.n["good"] += 1
        await phy.send(B.wire(pkt), gap=gap)


@cocotb.test(timeout_time=400, timeout_unit="ms")
async def test_cross_traffic(dut):
    """Everything at once, in moods: received ARP (good and poisoned), pings and datagrams of
    every size class, frames for someone else and damaged ones, at line rate or spread out,
    while the app sends to broadcast, to hosts that answer ARP (some cached, some not, more
    hosts than the cache holds) and to ones that never do, and takes received data fast or
    slowly. A scoreboard (Board) explains every transmitted frame; at the end the stack's
    counters must agree with it."""
    phy, mon, app = await setup(dut)
    rng = random.Random(SEED + 77)
    board = Board(dut, mon, app, rng)
    moods = [dict(gap=48, ready=1.0, n=30, sends=12), dict(gap=12, ready=0.2, n=40, sends=10),
             dict(gap=2000, ready=0.7, n=25, sends=15), dict(gap=12, ready=1.0, n=40, sends=6),
             dict(gap=300, ready=0.05, n=30, sends=12), dict(gap=12, ready=0.5, n=40, sends=20)]
    # and: the app alone on the wire (nothing sent to it); the app sending big datagrams to
    # hosts that never answer (dropped while it streams them in) and to broadcast, in traffic
    moods += [dict(gap=12, ready=1.0, n=40, sends=0),
              dict(gap=12, ready=0.6, n=60, sends=14, dests=GHOSTS * 3 + ["255.255.255.255"],
                   big=True),
              dict(gap=48, ready=1.0, n=60, sends=10, dests=GHOSTS, big=True, no_udp=True),
              dict(gap=12, ready=1.0, n=60, sends=10, dests=GHOSTS, big=True, no_udp=True)]
    dests = ["255.255.255.255"] * 3 + list(HOSTS) * 2 + GHOSTS
    # the first datagram is a broadcast, looked up with the ARP cache still empty
    board.outs.append(["255.255.255.255", 1, 2, b"first", 0])
    await app.send("255.255.255.255", 1, 2, b"first")
    while board.n["udp"] == 0:
        await ClockCycles(dut.clk, 100)
    for m in moods:
        app.ready_prob = m["ready"]
        plan = [(rng.choice(m.get("dests", dests)),
                 rng.randint(1300, 1600) if m.get("big") else size_pick(rng, 1472),
                 rng.random() < 0.3) for _ in range(m["sends"])]
        stop = [False]
        t = cocotb.start_soon(app_sender(app, board, rng, plan, stop))
        await phy_sender(phy, board, rng, m["n"], m)
        await t
        while board.replies:
            await phy_sender(phy, board, rng, 0, m)
        app.ready_prob = 1.0
        await ClockCycles(dut.clk, 20000)                     # drain
        assert not board.errors, board.errors[:5]
    s = B.stats(dut)
    n = board.n
    dut._log.info(f"scoreboard {n}, stats {s}, {len(app.rx)} datagrams delivered")
    # every app datagram went out or was given up (never a broadcast)
    assert all(board.drop_ok(d) for d in board.outs), board.outs[:3]
    dropped = n["dropped"] + len(board.outs)
    assert n["udp"] == s["udp_tx"] and dropped == s["udp_drop"], (n, s)
    assert n["arp_rep"] + n["arp_req"] == s["arp_tx"] and n["ping"] == s["icmp_tx"], (n, s)
    assert s["rx_bad"] == n["bad_fcs"], (n, s)
    # received frames: each good one is counted; one that got no answer and wasn't delivered
    # was dropped (counted in rx_drop). An ARP reply is learned with no trace, so up to all of
    # them may also have been dropped (the ARP descriptor busy).
    assert s["rx_ok"] == n["good"], (n, s)
    base = (len(board.pings) + sum(board.arp_asked.values()) + len(board.sent_udp) - len(app.rx)
            + n["not_us"])
    assert base <= s["rx_drop"] <= base + n["arp_in"], (base, n, s)

    # delivered datagrams: in order, a subsequence of those sent to us
    assert s["udp_rx"] == len(app.rx)
    it = iter(board.sent_udp)
    for sip, sp, dp, ln, pay in app.rx:
        assert any((sip, sp, dp, pay) == x for x in it), "delivered out of order or altered"
        assert ln == len(pay)
    assert not app.errors, app.errors[:5]
    mon.check()


@cocotb.test()
async def test_arrive_during_sink(dut):
    """Each kind of frame (ARP request, ARP reply, ping, datagram) arriving while the engine
    throws away a datagram the app is still streaming in (SINK, after ARP gave up), with 0, 1
    and 2 received datagrams held in the slots (held because the app was waiting to send).
    Afterwards: the ARP request and the ping are answered, the reply is learned, the new
    datagram is delivered (or dropped when both slots were full), the held ones are delivered
    in order."""
    phy, mon, app = await setup(dut)
    rng = random.Random(SEED + 5)
    e = dut.u_engine
    host_mac, host_ip = "00:0e:c6:33:44:55", "192.168.7.180"
    for kind in ("arp_req", "arp_rep", "icmp", "udp"):
        for occ in (0, 1, 2):
            n_rx0, drop0 = len(app.rx), B.stats(dut)["rx_drop"]
            out = B.rand_payload(rng, 2500)          # long: SINK takes it in over 2500 clocks
            task = cocotb.start_soon(app.send(GHOSTS[0], 9, 9, out))
            held = [B.rand_payload(rng, rng.randint(20, 60)) for _ in range(occ)]
            for p in held:
                await phy.send(B.wire(B.udp(p, dport=5, sport=6)), gap=12)
            while int(e.st.value) != 8:              # SINK
                await FallingEdge(dut.clk)
            ping = B.ping(b"during the sink", ident=rng.randrange(65536))
            new = b"arrived during the sink"
            pkt = {"arp_req": B.arp_request(), "arp_rep": B.arp_reply_to_board(host_mac, host_ip),
                   "icmp": ping, "udp": B.udp(new, dport=7, sport=8)}[kind]
            await phy.send(B.wire(pkt), gap=12)
            assert int(e.st.value) == 8, f"{kind}/{occ}: SINK over before the frame ended"
            await task
            frames = []
            while (got := await mon.get(timeout_us=100)) is not None:
                frames.append(got)
            reqs = [f for f in frames if f == B.want_arp_request(GHOSTS[0])]
            rest = [f for f in frames if f not in reqs]
            assert len(reqs) == 3, (kind, occ, len(reqs))
            if kind == "arp_req":
                assert rest == [B.want_arp_reply()], (kind, occ, rest)
            elif kind == "icmp" and occ < 2:
                assert len(rest) == 1 and rest[0] == B.want_ping_reply(ping, B.ip_id_of(rest[0])), \
                    (kind, occ, [f[:40].hex() for f in rest])
            else:
                assert rest == [], (kind, occ, rest)
            await ClockCycles(dut.clk, 1000)
            got = [r[4] for r in app.rx[n_rx0:]]
            want = held + ([new] if kind == "udp" and occ < 2 else [])
            assert got == want, (kind, occ, got, want)
            if kind == "arp_rep":                    # learned: a datagram to it needs no ARP
                await app.send(host_ip, 1, 2, b"x")
                got = await mon.get()
                assert got == B.want_udp(b"x", host_ip, 1, 2, B.ip_id_of(got), dst_mac=host_mac)
                await phy.send(B.wire(B.arp_reply_to_board("00:0e:c6:33:44:56", "192.168.7.181")))
                host_mac, host_ip = "00:0e:c6:33:44:56", "192.168.7.181"   # (a different one)
            # both slots full: a ping or datagram has nowhere to go (ARP has its own descriptor)
            assert B.stats(dut)["rx_drop"] - drop0 == int(kind in ("udp", "icmp") and occ == 2)
    assert not app.errors, app.errors[:5]
    mon.check()


# ---- TCP: the engine only carries segments; tcp_server's rules are tested in test_web.py ----
def tcp_seg(payload=b"", sip=B.PC_IP, smac=B.PC_MAC, sport=40000, dport=80, seq=1, ack=2,
            flags="A", opts=None, window=1000):
    return (Ether(dst=B.MY_MAC, src=smac) / IP(src=sip, dst=B.MY_IP) /
            TCP(sport=sport, dport=dport, seq=seq, ack=ack, flags=flags, window=window,
                options=opts or []) / Raw(payload))


def want_tcp(m, payload, ip_id):
    return B.pad60(bytes(
        Ether(dst=":".join(f"{(m['dmac'] >> (8 * k)) & 0xFF:02x}" for k in range(5, -1, -1)),
              src=B.MY_MAC) /
        IP(src=B.MY_IP, dst=f"{m['dip'] >> 24}.{(m['dip'] >> 16) & 255}.{(m['dip'] >> 8) & 255}.{m['dip'] & 255}",
           ttl=64, flags="DF", id=ip_id, tos=0) /
        TCP(sport=m["sport"], dport=m["dport"], seq=m["seq"], ack=m["ack"], flags=m["flags"],
            window=m["win"], options=[("MSS", 1460)] if m.get("mss") else []) /
        Raw(payload[:1456 if m.get("mss") else 1460])))


def rand_opts(rng):
    """TCP options of 0..40 bytes (a header of 20..60)"""
    return rng.choice([[], [("MSS", 1460)], [("NOP", None), ("NOP", None), ("Timestamp", (1, 2))],
                       [("MSS", 536), ("SAckOK", b""), ("Timestamp", (7, 0)), ("NOP", None),
                        ("WScale", 7)],
                       [("NOP", None)] * 40])


@cocotb.test()
async def test_tcp_receive(dut):
    """segments with every kind of header (options up to 40 bytes), flags and payload (none,
    padded, up to 1460 bytes) reach the TCP app with their fields, and the payload alone;
    the app takes them slowly"""
    phy, mon, app = await setup(dut, tcp_ready_prob=0.4)
    rng = random.Random(SEED + 20)
    tcp = tcp_app
    for k in range(24):
        n = rng.choice([0, 0, 1, 5, 100, 1000, 1460 - 40])
        opts = rand_opts(rng)
        f = rng.getrandbits(6)
        sip = f"192.168.7.{rng.randint(1, 9)}"
        smac = f"02:00:00:00:00:{rng.randint(1, 255):02x}"
        p = tcp_seg(B.rand_payload(rng, n), sip=sip, smac=smac, sport=rng.randint(1, 65535),
                    dport=rng.randint(1, 65535), seq=rng.getrandbits(32), ack=rng.getrandbits(32),
                    flags=f, opts=opts if n <= 1420 else [])
        await phy.send(B.wire(p))
        for _ in range(100):
            if len(tcp.rx) == k + 1:
                break
            await ClockCycles(dut.clk, 200)
        assert len(tcp.rx) == k + 1, f"segment {k} not delivered"
        m, pay = tcp.rx[-1]
        t = p[TCP]
        want = {"smac": B.mac_int(smac), "sip": B.ip_int(sip), "sport": t.sport, "dport": t.dport,
                "seq": t.seq, "ack": t.ack, "flags": f & 0x3F, "len": n}
        assert m == want and pay == bytes(t.payload), (k, m, want)
    assert int(dut.tcp_rx.value) == 24
    assert not tcp.errors, tcp.errors[:5]
    assert await mon.get(timeout_us=5) is None
    mon.check()


@cocotb.test()
async def test_tcp_send(dut):
    """the TCP app's segments: no payload (one beat, ignored), padded, middling, 1460 bytes
    and more (cut at 1460), any flags and window, some with gaps between beats: each frame
    as scapy builds it, straight to the MAC in tuser (no ARP)"""
    phy, mon, app = await setup(dut)
    rng = random.Random(SEED + 21)
    tcp = tcp_app
    for k, n in enumerate([0, 1, 5, 6, 300, 1459, 1460, 1500, 0]):
        m = {"dmac": rng.getrandbits(48) & ~(1 << 40), "dip": B.ip_int("192.168.7.3"),
             "dport": rng.randint(1, 65535), "sport": 80, "seq": rng.getrandbits(32),
             "ack": rng.getrandbits(32), "flags": rng.getrandbits(6), "win": rng.getrandbits(16),
             "mss": k % 3 == 0}
        pay = B.rand_payload(rng, n)
        await tcp.send(m, pay, gaps=k % 2 == 1)
        got = await mon.get()
        assert got is not None, k
        w = want_tcp(m, pay, B.ip_id_of(got))
        assert got == w, (k, n, Ether(got).summary(), got[:60].hex(), w[:60].hex())
    assert int(dut.tcp_tx.value) == 9 and B.stats(dut)["arp_tx"] == 0
    mon.check()


@cocotb.test()
async def test_tcp_and_udp_apps(dut):
    """both apps send nonstop: they take turns, frame for frame; meanwhile UDP and TCP
    arrive and are delivered between the sends (never to an app that waits to send)"""
    phy, mon, app = await setup(dut, ready_prob=0.7, tcp_ready_prob=0.7)
    rng = random.Random(SEED + 22)
    tcp = tcp_app
    N = 8
    tm = [{"dmac": 0x020000000001, "dip": B.ip_int("192.168.7.3"), "dport": 5000 + k, "sport": 80,
           "seq": k, "ack": 0, "flags": 0x18, "win": 100} for k in range(N)]
    tp = [B.rand_payload(rng, rng.randint(1, 300)) for _ in range(N)]
    up = [B.rand_payload(rng, rng.randint(1, 300)) for _ in range(N)]

    async def tsend():
        for m, p in zip(tm, tp):
            await tcp.send(m, p)

    async def usend():
        for k, p in enumerate(up):
            await app.send("255.255.255.255", 6000 + k, 7, p)
    t1 = cocotb.start_soon(tsend())
    t2 = cocotb.start_soon(usend())
    for k in range(3):
        await phy.send(B.wire(tcp_seg(b"in %d" % k, seq=k)), gap=300)
        await phy.send(B.wire(B.udp(b"udp in %d" % k, dport=99)), gap=300)
    await t1
    await t2
    frames = []
    while (got := await mon.get(timeout_us=50)) is not None:
        frames.append(got)
    kinds = ["tcp" if f[23] == 6 else "udp" for f in frames]
    assert kinds.count("tcp") == N and kinds.count("udp") == N, kinds
    # while both are waiting they alternate: no app gets two frames in a row before the
    # other has sent all of its own
    last_t = max(i for i, k in enumerate(kinds) if k == "tcp")
    last_u = max(i for i, k in enumerate(kinds) if k == "udp")
    both = kinds[:min(last_t, last_u)]
    assert all(a != b for a, b in zip(both, both[1:])), kinds
    ti = ui = 0
    for f in frames:
        if f[23] == 6:
            assert f == want_tcp(tm[ti], tp[ti], B.ip_id_of(f)), ti
            ti += 1
        else:
            assert f == B.want_udp(up[ui], "255.255.255.255", 6000 + ui, 7, B.ip_id_of(f),
                                   dst_mac=B.BCAST), ui
            ui += 1
    await ClockCycles(dut.clk, 3000)
    got_t = [p for _, p in tcp.rx]
    got_u = [r[4] for r in app.rx]
    drops = B.stats(dut)["rx_drop"]
    assert len(got_t) + len(got_u) + drops == 6, (got_t, got_u, drops)
    assert not tcp.errors and not app.errors, (tcp.errors[:3], app.errors[:3])
    mon.check()


@cocotb.test()
async def test_tcp_app_busy(dut):
    """the TCP app holds tm_tready low (busy): a segment waits in its slot, a ping that comes
    after it is answered meanwhile, and the segment is delivered once the app is ready"""
    phy, mon, app = await setup(dut)
    tcp = tcp_app
    tcp.hold = True
    n0 = fcov.cov().bins["eng:tcp:held_busy"]
    await phy.send(B.wire(tcp_seg(b"wait for me", flags="PA")))
    req = B.ping(b"go ahead")
    await phy.send(B.wire(req))
    got = await mon.get()
    assert got == B.want_ping_reply(req, B.ip_id_of(got))
    assert tcp.rx == [] and int(dut.u_net_rx.pend.value) != 0
    assert fcov.cov().bins["eng:tcp:held_busy"] > n0
    tcp.hold = False
    await ClockCycles(dut.clk, 200)
    assert [p for _, p in tcp.rx] == [b"wait for me"]
    assert not tcp.errors, tcp.errors[:5]
    mon.check()

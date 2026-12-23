"""cocotb tests of net_echo (the stack + the UDP echo app) through its RMII pins.

Every request is built by scapy, sent as dibits by a PHY model, and every reply is compared
byte for byte with the one scapy builds: so the FCS, both IPv4/ICMP/UDP checksums and every
header field are checked against an independent implementation.

    make -C netstack/dv            (all of these and test_stack.py)
    make -C netstack/dv net TESTCASE=test_ping_sizes
"""
import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

from scapy.layers.l2 import ARP, Ether
from scapy.layers.inet import IP, UDP, TCP

import netbfm as B
import fcov

SEED = int(os.environ.get("SEED", "1"))
ARP_TIMEOUT = int(os.environ.get("ARP_TIMEOUT", "3000"))   # dv/Makefile builds with this


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 20, "ns").start())
    dut.my_mac.value = B.mac_int(B.MY_MAC)
    dut.my_ip.value = B.ip_int(B.MY_IP)
    phy = B.PhyDriver(dut)
    mon = B.PhyMonitor(dut)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    cocotb.start_soon(fcov.sampler(dut.u_stack, dut.clk))
    if os.environ.get("TRACE"):
        cocotb.start_soon(trace(dut))
    return phy, mon


async def trace(dut):
    """TRACE=1: log the engine's state, the pending slots and the handshakes as they change"""
    e = dut.u_stack.u_engine
    last = None
    while True:
        await FallingEdge(dut.clk)
        cur = dict(st=int(e.st.value), pend=int(e.pend.value), s_tvalid=int(e.s_tvalid.value),
                   tx_busy=int(e.tx_busy.value), m_tvalid=int(e.m_tvalid.value))
        if cur != last:
            dut._log.info(" ".join(f"{k}={v}" for k, v in cur.items()))
            last = cur


async def expect(mon, want: bytes, what=""):
    got = await mon.get()
    assert got is not None, f"no reply {what}"
    assert got == want, f"{what}\n got  {got.hex()}\n want {want.hex()}\n{Ether(got).show(dump=True)}"
    return got


async def expect_none(mon, us=60):
    got = await mon.get(timeout_us=us)
    assert got is None, f"unexpected frame {got.hex()}\n{Ether(got).show(dump=True)}"


async def learn_pc(phy, mon):
    """the PC asks for the board's MAC, as it would before its first packet"""
    await phy.send(B.wire(B.arp_request()))
    await expect(mon, B.want_arp_reply(), "ARP reply")


@cocotb.test()
async def test_arp(dut):
    """ARP who-has my_ip -> is-at, broadcast or unicast. Other targets and malformed ARP get
    nothing."""
    phy, mon = await setup(dut)
    await phy.send(B.wire(B.arp_request()))
    await expect(mon, B.want_arp_reply(), "ARP reply to broadcast request")
    # a unicast request (Linux re-checks its cache this way)
    await phy.send(B.wire(B.arp_request(dst=B.MY_MAC)))
    await expect(mon, B.want_arp_reply(), "ARP reply to unicast request")
    # another host's request from another PC
    other_mac, other_ip = "00:11:22:33:44:55", "192.168.7.77"
    await phy.send(B.wire(B.arp_request(src_mac=other_mac, src_ip=other_ip)))
    await expect(mon, B.want_arp_reply(other_mac, other_ip), "ARP reply to another host")
    # not us: target IP .11, and a request sent to another MAC
    await phy.send(B.wire(B.arp_request(target_ip="192.168.7.11")))
    await phy.send(B.wire(B.arp_request(dst="02:00:00:00:00:01")))
    bad = B.arp_request()
    bad[B.ARP].hwlen = 8
    await phy.send(B.wire(bad))
    await expect_none(mon)
    s = B.stats(dut)
    assert s["arp_tx"] == 3 and s["rx_ok"] == 6 and s["rx_drop"] == 3, s
    mon.check()


@cocotb.test()
async def test_ping_sizes(dut):
    """ping with 0..1472 bytes of data: the reply is the request with addresses swapped,
    type 0, new checksums; the IP id counts up"""
    phy, mon = await setup(dut)
    rng = random.Random(SEED)
    ip_id = None
    for k, n in enumerate([0, 1, 2, 3, 17, 18, 19, 56, 100, 255, 1000, 1471, 1472]):
        req = B.ping(B.rand_payload(rng, n), ident=rng.getrandbits(16), seq=k)
        await phy.send(B.wire(req))
        got = await mon.get()
        assert got is not None, f"no ping reply for {n} bytes"
        if ip_id is None:
            ip_id = B.ip_id_of(got)
        await_want = B.want_ping_reply(req, ip_id)
        assert got == await_want, f"{n} bytes\n got  {got.hex()}\n want {await_want.hex()}"
        ip_id = (ip_id + 1) & 0xFFFF
    s = B.stats(dut)
    assert s["icmp_tx"] == 13 and s["rx_drop"] == 0, s
    mon.check()


@cocotb.test()
async def test_udp_echo(dut):
    """UDP to port 7 comes back from port 7 to the sender's port, every size 1..1472,
    with and without a UDP checksum in the request"""
    phy, mon = await setup(dut)
    rng = random.Random(SEED + 1)
    await learn_pc(phy, mon)
    sizes = [1, 2, 3, 7, 8, 9, 18, 19, 64, 511, 1024, 1471, 1472] + [rng.randint(1, 1472) for _ in range(6)]
    ip_id = None
    for k, n in enumerate(sizes):
        pay = B.rand_payload(rng, n)
        sport = rng.randint(1024, 65535)
        req = B.udp(pay, sport=sport)
        if k % 3 == 2:
            req[UDP].chksum = 0             # "no checksum" is legal in IPv4
        await phy.send(B.wire(req))
        got = await mon.get()
        assert got is not None, f"no echo for {n} bytes"
        if ip_id is None:
            ip_id = B.ip_id_of(got)
        want = B.want_udp(pay, B.PC_IP, sport, 7, ip_id)
        assert got == want, f"{n} bytes\n got  {got.hex()}\n want {want.hex()}"
        ip_id = (ip_id + 1) & 0xFFFF
    assert int(dut.echoed.value) == len(sizes)
    mon.check()


@cocotb.test()
async def test_udp_checksum_ffff(dut):
    """a datagram whose checksum computes to 0 is sent with FFFF (RFC 768). Searched for
    with scapy: vary the last two payload bytes until the echo's checksum comes out 0."""
    phy, mon = await setup(dut)
    await learn_pc(phy, mon)
    base = b"zero checksum!"
    # the echo's own checksum depends on the IP id the board will use: the first IP packet
    # after reset has id 0
    for x in range(65536):
        pay = base + x.to_bytes(2, "big")
        rep = Ether(B.want_udp(pay, B.PC_IP, 40000, 7, 0))
        if rep[UDP].chksum == 0xFFFF:
            break
    await phy.send(B.wire(B.udp(pay, sport=40000)))
    got = await expect(mon, B.want_udp(pay, B.PC_IP, 40000, 7, 0), "echo with checksum FFFF")
    assert got[40:42] == b"\xff\xff"
    mon.check()


@cocotb.test()
async def test_arp_resolve(dut):
    """the board doesn't know the sender's MAC: it asks (ARP request), the test answers,
    the echo goes out"""
    phy, mon = await setup(dut)
    await phy.send(B.wire(B.udp(b"hello", sport=1234)))
    await expect(mon, B.want_arp_request(B.PC_IP), "ARP request for the PC")
    await phy.send(B.wire(B.arp_reply_to_board()))
    got = await mon.get()
    assert got == B.want_udp(b"hello", B.PC_IP, 1234, 7, B.ip_id_of(got)), got.hex()
    s = B.stats(dut)
    assert s["arp_tx"] == 1 and s["udp_tx"] == 1, s
    mon.check()


@cocotb.test()
async def test_arp_timeout(dut):
    """no ARP answer: ARP_TRIES requests ARP_TIMEOUT apart, then the datagram is dropped
    and the stack carries on (a ping still works, and the next datagram ARPs again)"""
    phy, mon = await setup(dut)
    timeout = ARP_TIMEOUT
    await phy.send(B.wire(B.udp(b"lost", sport=999)))
    for k in range(3):
        await expect(mon, B.want_arp_request(B.PC_IP), f"ARP request {k + 1}")
    await expect_none(mon, us=timeout * 20 / 1000 * 2)
    s = B.stats(dut)
    assert s["udp_drop"] == 1 and s["arp_tx"] == 3, s
    req = B.ping(b"still alive")
    await phy.send(B.wire(req))
    got = await mon.get()
    assert got == B.want_ping_reply(req, B.ip_id_of(got))
    # the next datagram tries again, and this time gets an answer
    await phy.send(B.wire(B.udp(b"second", sport=999)))
    await expect(mon, B.want_arp_request(B.PC_IP), "ARP request, second datagram")
    await phy.send(B.wire(B.arp_reply_to_board()))
    got = await mon.get()
    assert got == B.want_udp(b"second", B.PC_IP, 999, 7, B.ip_id_of(got))
    mon.check()


@cocotb.test()
async def test_arp_reply_buffers_full(dut):
    """found in review: the board doesn't know the PC, and three datagrams arrive before the
    PC answers the board's ARP request. The 2nd and 3rd fill both receive buffers (they can't
    go to the app while it waits to send the 1st). The ARP reply must still get in: ARP has
    its own descriptor. All three are echoed, in order."""
    phy, mon = await setup(dut)
    pays = [b"first", b"second", b"third"]
    for k, p in enumerate(pays):
        await phy.send(B.wire(B.udp(p, sport=6000 + k)))
    got = await mon.get()
    assert got == B.want_arp_request(B.PC_IP), got.hex()
    await phy.send(B.wire(B.arp_reply_to_board()))
    for k, p in enumerate(pays):
        got = await mon.get()
        assert got is not None, f"echo {k} missing"
        assert got == B.want_udp(p, B.PC_IP, 6000 + k, 7, B.ip_id_of(got)), f"echo {k}: {got.hex()}"
    s = B.stats(dut)
    assert s["rx_drop"] == 0 and s["udp_tx"] == 3 and s["arp_tx"] == 1, s
    mon.check()


@cocotb.test()
async def test_arp_poison(dut):
    """ARP packets claiming broadcast, multicast or the board's own IP aren't learned: the
    board still answers them (they ask for its IP) but its cache is unchanged. Nor are
    replies from a broadcast, multicast, zero or the board's own MAC (net_rx already drops
    the broadcast and multicast ones: a group source MAC)"""
    phy, mon = await setup(dut)
    evil = "66:66:66:66:66:66"
    for ip in ["255.255.255.255", "224.0.0.251", B.MY_IP, "0.0.0.0"]:
        await phy.send(B.wire(B.arp_request(src_mac=evil, src_ip=ip)))
        got = await mon.get()
        assert got == B.want_arp_reply(evil, ip), got.hex()
    # a good IP with a MAC no single host owns: broadcast, multicast, zero, the board's own
    for mac in [B.BCAST, "01:00:5e:00:00:fb", "00:00:00:00:00:00", B.MY_MAC]:
        await phy.send(B.wire(B.arp_reply_to_board(src_mac=mac, src_ip="192.168.7.77")))
    await expect_none(mon, us=20)
    assert int(dut.u_stack.u_engine.c_v.value) == 0
    mon.check()


@cocotb.test()
async def test_drops(dut):
    """frames the stack must ignore: each is followed by a good ping, which must be the
    only reply"""
    phy, mon = await setup(dut)
    await learn_pc(phy, mon)
    good = B.ping(b"ok")

    def corrupt_fcs(p):
        w = bytearray(B.wire(p))
        w[-1] ^= 0x01
        return bytes(w)

    def raw(p):
        return B.wire(p)

    def bad_ip_csum():
        p = B.ping(b"x")
        p[IP].chksum = 0x1234
        return raw(p)

    def bad_icmp_csum():
        p = B.ping(b"x")
        p[B.ICMP].chksum = 0x1234
        return raw(p)

    def bad_udp_csum():
        p = B.udp(b"x")
        p[UDP].chksum = 0x1234
        return raw(p)

    def ip_options():
        return raw(Ether(dst=B.MY_MAC, src=B.PC_MAC) /
                   IP(src=B.PC_IP, dst=B.MY_IP, options=[b"\x01\x01\x01\x00"]) / B.ICMP(type=8) / b"opt")

    def fragment():
        return raw(B.ping(b"frag", flags="MF"))

    def frag_offset():
        return raw(B.udp(b"frag", frag=10))

    def truncated():                      # IP total length says more than the frame holds
        p = B.ping(b"short")
        p[IP].len = 200
        return raw(p)

    def runt():                           # 40 bytes + FCS: below the 64-byte minimum
        b = bytes(B.ping(b""))[:40]
        return b + B.fcs(b)

    def zero_udp():
        return raw(B.udp(b""))

    def ipv6():
        return raw(Ether(dst=B.MY_MAC, src=B.PC_MAC, type=0x86DD) / (b"\x60" + bytes(50)))

    cases = [
        ("bad FCS", corrupt_fcs(B.ping(b"fcs"))),
        ("bad IP checksum", bad_ip_csum()),
        ("bad ICMP checksum", bad_icmp_csum()),
        ("bad UDP checksum", bad_udp_csum()),
        ("other MAC", raw(Ether(dst="02:00:00:00:00:99", src=B.PC_MAC) / IP(src=B.PC_IP, dst=B.MY_IP) / B.ICMP() / b"x")),
        ("broadcast ping", raw(Ether(dst=B.BCAST, src=B.PC_MAC) / IP(src=B.PC_IP, dst=B.MY_IP) / B.ICMP() / b"x")),
        ("other IP", raw(Ether(dst=B.MY_MAC, src=B.PC_MAC) / IP(src=B.PC_IP, dst="192.168.7.99") / B.ICMP() / b"x")),
        ("IP options", ip_options()),
        ("fragment (MF)", fragment()),
        ("fragment offset", frag_offset()),
        ("truncated", truncated()),
        ("runt", runt()),
        ("zero-length UDP", zero_udp()),
        ("IPv6", ipv6()),
        ("echo reply, not request", raw(Ether(dst=B.MY_MAC, src=B.PC_MAC) / IP(src=B.PC_IP, dst=B.MY_IP) / B.ICMP(type=0) / b"x")),
        ("TCP (net_echo is built with TCP_EN = 0)",
         raw(Ether(dst=B.MY_MAC, src=B.PC_MAC) / IP(src=B.PC_IP, dst=B.MY_IP) / TCP(dport=80, flags="S"))),
        ("bad SFD", None),
    ]
    for name, frame in cases:
        if frame is None:
            await phy.send(B.wire(good), sfd=0x55)   # no SFD: the PHY's carrier, no frame
        else:
            await phy.send(frame)
        await phy.send(B.wire(good))
        got = await mon.get()
        assert got is not None, f"after {name}: no reply to the good ping"
        assert got == B.want_ping_reply(good, B.ip_id_of(got)), f"after {name}: {got.hex()}"
        assert mon.q.empty()
        await expect_none(mon, us=10)
    s = B.stats(dut)
    assert s["icmp_tx"] == len(cases), s
    # bad FCS, runt, and the frame with no SFD: the PHY found an 01 11 inside it and
    # framed from there, so its FCS is wrong
    assert s["rx_bad"] == 3 and s["rx_drop"] == 14, s
    mon.check()


@cocotb.test()
async def test_drops_bad_fields(dut):
    """one header field at a time set to a value the stack must refuse (every bit of the
    field flips on the way): a frame that is almost a good ARP request or ping is dropped
    and counted in rx_drop, and the good ping behind it is answered"""
    phy, mon = await setup(dut)
    await learn_pc(phy, mon)
    good = B.ping(b"ok")

    def arp(**kw):
        a = dict(op=1, hwsrc=B.PC_MAC, psrc=B.PC_IP, hwdst="00:00:00:00:00:00", pdst=B.MY_IP)
        a.update(kw)
        return Ether(dst=B.BCAST, src=B.PC_MAC) / ARP(**a)

    def ip(**kw):
        return B.ping(b"x", **kw)

    cases = [
        ("EtherType FFFF", Ether(dst=B.MY_MAC, src=B.PC_MAC, type=0xFFFF) / bytes(46)),
        ("ARP hardware type FFFF", arp(hwtype=0xFFFF)),
        ("ARP hardware length FF", arp(hwlen=0xFF)),
        ("ARP protocol length FF", arp(plen=0xFF)),
        ("ARP operation FFFF", arp(op=0xFFFF)),
        ("ARP operation 3", arp(op=3)),
        ("IP version 8, IHL 8", ip(version=8, ihl=8)),
        ("IP version 4, IHL 15", ip(ihl=15)),
        ("IP total length FFFF", ip(len=0xFFFF)),
        ("IP total length D000", ip(len=0xD000)),
        ("IP reserved flag", ip(flags=4)),
        ("IP all fragment bits", ip(flags=7, frag=0x1FFF)),
        ("IP DF with an offset", ip(flags="DF", frag=0x444)),
        # longer than the IP datagram (and 34 + FFFF passes 2^16 in net_rx's udp_end)
        ("UDP length FFFF", Ether(dst=B.MY_MAC, src=B.PC_MAC) / IP(src=B.PC_IP, dst=B.MY_IP) /
                            UDP(sport=50000, dport=7, len=0xFFFF, chksum=0) / b"x"),
        # a group (multicast) source MAC is never a valid sender: no reply goes to it
        ("ping from a group source MAC", B.ping(b"x", src_mac="03:11:22:33:44:55")),
        ("ARP from a group source MAC",
         Ether(dst=B.BCAST, src="01:00:5e:00:00:01") /
         ARP(op=1, hwsrc=B.PC_MAC, psrc=B.PC_IP, hwdst="00:00:00:00:00:00", pdst=B.MY_IP)),
        ("ARP with a group sender MAC", arp(hwsrc="01:00:5e:00:00:01")),
    ]
    for name, pkt in cases:
        await phy.send(B.wire(pkt))
        await phy.send(B.wire(good))
        got = await mon.get()
        assert got is not None, f"after {name}: no reply to the good ping"
        assert got == B.want_ping_reply(good, B.ip_id_of(got)), f"after {name}: {got.hex()}"
        await expect_none(mon, us=10)
    s = B.stats(dut)
    assert s["icmp_tx"] == len(cases) and s["rx_drop"] == len(cases) and s["arp_tx"] == 1, s
    mon.check()


@cocotb.test()
async def test_udp_other_port(dut):
    """UDP to a port that isn't 7 reaches the app (udp_rx), which drops it: no reply"""
    phy, mon = await setup(dut)
    await learn_pc(phy, mon)
    await phy.send(B.wire(B.udp(b"to port 9", dport=9)))
    await expect_none(mon)
    s = B.stats(dut)
    assert s["udp_rx"] == 1 and s["udp_tx"] == 0 and int(dut.other.value) == 1, s
    mon.check()


@cocotb.test()
async def test_phy_variants(dut):
    """what real PHYs do around a frame: 00 dibits before the preamble, a short preamble,
    CRS_DV toggling over the last bytes"""
    phy, mon = await setup(dut)
    await learn_pc(phy, mon)
    for kw in [dict(lead00=5), dict(pre_bytes=1), dict(pre_bytes=3, toggle_end=24),
               dict(toggle_end=2), dict(lead00=2, toggle_end=48)]:
        req = B.ping(b"phy " + repr(kw).encode())
        await phy.send(B.wire(req), **kw)
        got = await mon.get()
        assert got is not None, kw
        assert got == B.want_ping_reply(req, B.ip_id_of(got)), kw
    mon.check()


@cocotb.test()
async def test_phy_errors(dut):
    """carrier that drops inside the preamble (no SFD: a false carrier), and a jabbering
    frame longer than the byte counter (2047): neither may count as a frame or upset the
    next one"""
    phy, mon = await setup(dut)
    await learn_pc(phy, mon)
    s0 = B.stats(dut)
    for pre in (1, 3, 7):
        await phy.send(b"", pre_bytes=pre, sfd=0x55)          # 01 01 ... then nothing
    req = B.ping(b"after a false carrier")
    await phy.send(B.wire(req))
    got = await mon.get()
    assert got == B.want_ping_reply(req, B.ip_id_of(got))
    s1 = B.stats(dut)
    assert s1["rx_ok"] == s0["rx_ok"] + 1 and s1["rx_bad"] == s0["rx_bad"], (s0, s1)
    # 2100 bytes: a good FCS over them, but no Ethernet frame is that long
    big = bytes(B.ping(bytes(2100 - 42)))
    await phy.send(big + B.fcs(big))
    await expect_none(mon)
    req = B.ping(b"after a jabber")
    await phy.send(B.wire(req))
    got = await mon.get()
    assert got == B.want_ping_reply(req, B.ip_id_of(got))
    s2 = B.stats(dut)
    assert s2["rx_bad"] == s1["rx_bad"] + 1 and s2["rx_ok"] == s1["rx_ok"] + 1, (s1, s2)
    mon.check()


def _inv_mac(mac):
    """every bit flipped, except the group bit (a host's own MAC is never multicast)"""
    v = (~B.mac_int(mac) & (2 ** 48 - 1)) & ~(1 << 40)
    return ":".join(f"{(v >> (8 * k)) & 0xFF:02x}" for k in range(5, -1, -1))


def _inv_ip(ip):
    v = ~B.ip_int(ip) & 0xFFFFFFFF
    return ".".join(str((v >> (8 * k)) & 0xFF) for k in range(3, -1, -1))


@cocotb.test()
async def test_identity(dut):
    """the board's own address and its peers' are data, not constants: the board runs with
    every bit of my_mac / my_ip flipped (192.168.7.10 -> 63.87.248.245), and eight peers
    whose MACs, IPs and ports are bit-complement pairs go through the four-entry ARP cache
    twice over (each entry is replaced by its complement) and through both receive slots.
    (First octets stay in 32..223 both ways: 224 and up is never learned.)
    Every peer gets its ARP reply, its ping reply and its echo."""
    phy, mon = await setup(dut)
    me_mac, me_ip = _inv_mac(B.MY_MAC), _inv_ip(B.MY_IP)
    dut.my_mac.value = B.mac_int(me_mac)
    dut.my_ip.value = B.ip_int(me_ip)
    await ClockCycles(dut.clk, 2)
    base = [("02:11:22:33:44:55", "130.1.2.3", 0x1234),
            ("a4:bb:6d:12:34:56", "192.168.7.1", 0x5A5A),
            ("00:0e:c6:aa:bb:cc", "172.16.99.200", 0x0F0F),
            ("12:34:56:78:9a:bc", "100.64.0.77", 0x3C3C)]
    peers = base + [(_inv_mac(m), _inv_ip(i), ~p & 0xFFFF) for m, i, p in base]
    for k, (mac, ip, port) in enumerate(peers):
        # an ARP request whose (ignored) target MAC is the peer's own MAC, then a ping and
        # an echo; the echo needs the cache entry the request just made
        await phy.send(B.wire(Ether(dst=B.BCAST, src=mac) /
                              ARP(op=1, hwsrc=mac, psrc=ip, hwdst=mac, pdst=me_ip)))
        await expect(mon, B.pad60(bytes(Ether(dst=mac, src=me_mac) /
                                        ARP(op=2, hwsrc=me_mac, psrc=me_ip, hwdst=mac, pdst=ip))),
                     f"ARP reply to peer {k}")
        req = Ether(dst=me_mac, src=mac) / IP(src=ip, dst=me_ip) / B.ICMP(type=8, id=port, seq=k) / b"id"
        await phy.send(B.wire(req))
        got = await mon.get()
        e, i, c = req[Ether], req[IP], req[B.ICMP]
        want = B.pad60(bytes(Ether(dst=mac, src=me_mac) /
                             IP(src=me_ip, dst=ip, ttl=64, flags="DF", id=B.ip_id_of(got), tos=0) /
                             B.ICMP(type=0, id=port, seq=k) / b"id"))
        assert got == want, f"ping reply to peer {k}"
        pay = bytes([k]) * (k + 1)
        await phy.send(B.wire(Ether(dst=me_mac, src=mac) / IP(src=ip, dst=me_ip) /
                              UDP(sport=port, dport=7) / pay))
        got = await mon.get()
        want = B.pad60(bytes(Ether(dst=mac, src=me_mac) /
                             IP(src=me_ip, dst=ip, ttl=64, flags="DF", id=B.ip_id_of(got), tos=0) /
                             UDP(sport=7, dport=port) / pay))
        assert got == want, f"echo to peer {k}"
    # both receive slots: back-to-back pings from complementary peers, both orders
    for a, b in ((0, 4), (5, 1), (2, 6), (7, 3)):
        reqs = []
        for j in (a, b):
            mac, ip, port = peers[j]
            reqs.append((j, Ether(dst=me_mac, src=mac) / IP(src=ip, dst=me_ip) /
                         B.ICMP(type=8, id=port, seq=j) / bytes(300)))
        for _, r in reqs:
            await phy.send(B.wire(r), gap=12)
        for j, r in reqs:
            got = await mon.get()
            mac, ip, port = peers[j]
            want = B.pad60(bytes(Ether(dst=mac, src=me_mac) /
                                 IP(src=me_ip, dst=ip, ttl=64, flags="DF", id=B.ip_id_of(got), tos=0) /
                                 B.ICMP(type=0, id=port, seq=j) / bytes(300)))
            assert got == want, f"back-to-back ping from peer {j}"
    # and back-to-back echoes (from the peers still in the cache), so both slots also hold
    # UDP datagrams, the second slot a long one
    for a, b in ((4, 5), (6, 7)):
        reqs = []
        for j, n in ((a, 300), (b, 600)):
            mac, ip, port = peers[j]
            reqs.append((j, Ether(dst=me_mac, src=mac) / IP(src=ip, dst=me_ip) /
                         UDP(sport=port, dport=7) / (bytes([j]) * n)))
        for _, r in reqs:
            await phy.send(B.wire(r), gap=12)
        for j, r in reqs:
            got = await mon.get()
            mac, ip, port = peers[j]
            want = B.pad60(bytes(Ether(dst=mac, src=me_mac) /
                                 IP(src=me_ip, dst=ip, ttl=64, flags="DF", id=B.ip_id_of(got), tos=0) /
                                 UDP(sport=7, dport=port) / bytes(r[UDP].payload)))
            assert got == want, f"back-to-back echo to peer {j}"
    assert int(dut.echoed.value) == len(peers) + 4
    # and the old identity is gone
    await phy.send(B.wire(B.arp_request()))
    await expect_none(mon, us=20)
    mon.check()


def make_req(rng, t, n, k):
    if t == "ping":
        return B.ping(B.rand_payload(rng, n), seq=k)
    if t == "udp":
        return B.udp(B.rand_payload(rng, max(n, 1)), sport=2000 + k)
    return B.arp_request()


def want_for(t, r, got):
    if t == "ping":
        return B.want_ping_reply(r, B.ip_id_of(got))
    if t == "udp":
        return B.want_udp(bytes(r[UDP].payload), B.PC_IP, r[UDP].sport, 7, B.ip_id_of(got))
    return B.want_arp_reply()


def check_order(reqs, replies):
    """ARP is answered first (it has its own descriptor), so ARP replies may overtake. Every
    other reply answers a later request than the one before it; every ARP reply answers an
    ARP request."""
    arp = [g for g in replies if g[12:14] == b"\x08\x06"]
    assert all(g == B.want_arp_reply() for g in arp)
    assert len(arp) <= sum(t == "arp" for t, _ in reqs)
    k = 0
    others = [(t, r) for t, r in reqs if t != "arp"]
    for got in (g for g in replies if g[12:14] != b"\x08\x06"):
        while k < len(others) and got != want_for(others[k][0], others[k][1], got):
            k += 1
        assert k < len(others), f"reply {got.hex()} answers no remaining request"
        k += 1


async def blast(phy, reqs):
    for _, r in reqs:
        await phy.send(B.wire(r), gap=48)       # the minimum gap: 12 byte times


@cocotb.test()
async def test_line_rate(dut):
    """requests at full line rate (12-byte gaps), each answered by a reply of its own size:
    the TX buffer's two halves let replies go out back to back, so nothing is dropped and
    the replies come in order (ARP replies may overtake: ARP goes first)"""
    phy, mon = await setup(dut)
    rng = random.Random(SEED + 2)
    await learn_pc(phy, mon)
    for n, types in [(200, ["ping", "udp"]), (1472, ["ping", "udp"]), (0, ["ping", "arp"])]:
        reqs = [(t, make_req(rng, t, n, k)) for k, t in enumerate(rng.choice(types) for _ in range(20))]
        before = B.stats(dut)
        cocotb.start_soon(blast(phy, reqs))
        replies = []
        for k in range(len(reqs)):
            got = await mon.get(timeout_us=500)
            assert got is not None, f"{n} bytes: only {k} of {len(reqs)} answered"
            replies.append(got)
        check_order(reqs, replies)
        assert B.stats(dut)["rx_drop"] == before["rx_drop"], n
    mon.check()


@cocotb.test()
async def test_burst(dut):
    """mixed sizes at line rate: a big reply takes longer than the small requests behind it,
    so with two receive buffers some requests are dropped (counted in rx_drop). The replies
    must still be exactly the answers to the requests that were kept, in order (except that
    ARP, which has its own descriptor and goes first, may overtake)."""
    phy, mon = await setup(dut)
    rng = random.Random(SEED + 4)
    await learn_pc(phy, mon)
    reqs = []
    for k in range(40):
        t = rng.choice(["ping", "udp", "arp"])
        reqs.append((t, make_req(rng, t, rng.choice([0, 1, 30, 200, 1472]), k)))
    before = B.stats(dut)
    cocotb.start_soon(blast(phy, reqs))
    replies = []
    while True:
        got = await mon.get(timeout_us=500)
        if got is None:
            break
        replies.append(got)
    check_order(reqs, replies)
    dropped = B.stats(dut)["rx_drop"] - before["rx_drop"]
    dut._log.info(f"{len(replies)} of {len(reqs)} answered, {dropped} dropped for lack of a buffer")
    assert len(replies) + dropped == len(reqs)
    mon.check()


@cocotb.test()
async def test_random_traffic(dut):
    """a random mix of good requests and junk from several hosts, compared with a Python
    model of what the board must answer"""
    phy, mon = await setup(dut)
    rng = random.Random(SEED + 3)
    hosts = [(f"a4:bb:6d:00:00:{k:02x}", f"192.168.7.{100 + k}") for k in range(6)]
    cache = []                    # the board's ARP cache (4 entries), oldest insert first
    for k in range(60):
        mac, ip = rng.choice(hosts)
        t = rng.choice(["arp", "ping", "udp", "junk", "udp_other"])
        if t == "arp":
            await phy.send(B.wire(B.arp_request(src_mac=mac, src_ip=ip)))
            await expect(mon, B.want_arp_reply(mac, ip), f"#{k} ARP")
            if ip not in cache:       # a known host is updated in place
                if len(cache) == 4:
                    cache.pop(0)      # round robin replaces the oldest insert
                cache.append(ip)
        elif t == "ping":
            req = B.ping(B.rand_payload(rng, rng.randint(0, 300)), src_mac=mac, src_ip=ip, seq=k)
            await phy.send(B.wire(req))
            got = await mon.get()
            assert got == B.want_ping_reply(req, B.ip_id_of(got)), f"#{k} ping"
        elif t == "udp":
            pay = B.rand_payload(rng, rng.randint(1, 300))
            await phy.send(B.wire(B.udp(pay, src_mac=mac, src_ip=ip, sport=3000 + k)))
            got = await mon.get()
            if ip not in cache:
                assert got == B.want_arp_request(ip), f"#{k} expected an ARP request for {ip}"
                await phy.send(B.wire(B.arp_reply_to_board(mac, ip)))
                if len(cache) == 4:
                    cache.pop(0)
                cache.append(ip)
                got = await mon.get()
            assert got == B.want_udp(pay, ip, 3000 + k, 7, B.ip_id_of(got), dst_mac=mac), f"#{k} udp"
        elif t == "udp_other":
            await phy.send(B.wire(B.udp(b"nope", dport=rng.randint(8, 60000), src_mac=mac, src_ip=ip)))
            await expect_none(mon, us=20)
        else:
            junk = bytearray(B.wire(B.ping(b"junk", src_mac=mac, src_ip=ip)))
            junk[rng.randint(0, len(junk) - 1)] ^= 1 << rng.randint(0, 7)
            await phy.send(bytes(junk))
            await expect_none(mon, us=20)
    mon.check()

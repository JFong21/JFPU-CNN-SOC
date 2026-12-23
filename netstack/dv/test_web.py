"""cocotb tests of the web server in the board's design (dv/web_tb.sv around net_ptp): a TCP
client made of scapy packets talks to tcp_server through the RMII pins. Every segment the
board sends is compared byte for byte with the one scapy builds from the fields TCP says it
must have, so the checksums, lengths and flags are checked by a stack that knows nothing
about this RTL. The pages are compared with the reference model (http/gen_rom.py).

    make -C netstack/dv web

What is covered: the handshake and SYN cookie, GET of every page, closing, a lost response
(the request again), the server's RSTs, segments it must ignore, TCP options in both the
SYN and the request, the cookie epoch, a bad checksum, several clients at once mixed with
ping and UDP echo, and a client that sends its request in two segments.
"""
import json
import os
import random
import sys

import cocotb
from cocotb.queue import Queue
from cocotb.triggers import ClockCycles, Timer

from scapy.layers.inet import ICMP, IP, TCP, UDP
from scapy.layers.l2 import ARP, Ether
from scapy.packet import Raw

import netbfm as B
import fcov

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "http"))
import gen_rom  # noqa: E402

SEED = int(os.environ.get("SEED", "1"))
EPOCH_LOG2 = 18                           # dv/Makefile builds web_tb with this
WIN = 2920
SW = 0x00A5


class Net:
    """the PC side: sends frames, sorts the board's frames into queues: one per TCP client
    (by its IP and port), and one for everything else"""

    def __init__(self, dut):
        self.dut = dut
        self.drv = B.LineDriver(dut)
        self.mon = B.LineMonitor(dut)
        self.tcp = {}
        self.other = Queue()
        cocotb.start_soon(self._sort())

    async def _sort(self):
        while True:
            f = await self.mon.q.get()
            p = Ether(f)
            if TCP in p:
                self.tcp.setdefault((p[IP].dst, p[TCP].dport), Queue()).put_nowait(f)
            else:
                self.other.put_nowait(f)

    async def send(self, pkt):
        await self.drv.send(B.wire(pkt))

    async def get_tcp(self, ip, port, timeout_us=300):
        q = self.tcp.setdefault((ip, port), Queue())
        return await _get(q, timeout_us)

    async def get_other(self, timeout_us=300):
        return await _get(self.other, timeout_us)


async def _get(q, timeout_us):
    if not q.empty():
        return q.get_nowait()
    from cocotb.triggers import First
    getter = cocotb.start_soon(q.get())
    t = Timer(timeout_us, "us")
    res = await First(getter, t)
    if res is t:
        getter.kill()
        return None
    return getter.result()


async def setup(dut, sw=SW):
    dut.my_mac.value = B.mac_int(B.MY_MAC)
    dut.my_ip.value = B.ip_int(B.MY_IP)
    dut.sw.value = sw
    net = Net(dut)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    cocotb.start_soon(fcov.web_sampler(dut.u, EPOCH_LOG2))
    return net


def seg(cip, cport, seq, ack, flags, payload=b"", dport=80, opts=None, cmac=B.PC_MAC,
        window=64240, chksum=None):
    t = TCP(sport=cport, dport=dport, seq=seq & 0xFFFFFFFF, ack=ack & 0xFFFFFFFF, flags=flags,
            window=window, options=opts or [])
    if chksum is not None:
        t.chksum = chksum
    return Ether(dst=B.MY_MAC, src=cmac) / IP(src=cip, dst=B.MY_IP) / t / Raw(payload)


def want(got, cip, cport, seq, ack, flags, payload=b"", sport=80, cmac=B.PC_MAC, win=WIN):
    """the segment the board must have sent (its IP id taken from what it sent)"""
    return B.pad60(bytes(
        Ether(dst=cmac, src=B.MY_MAC) /
        IP(src=B.MY_IP, dst=cip, ttl=64, flags="DF", id=B.ip_id_of(got), tos=0) /
        TCP(sport=sport, dport=cport, seq=seq & 0xFFFFFFFF, ack=ack & 0xFFFFFFFF, flags=flags,
            window=win, options=[("MSS", 1460)] if flags == "SA" else []) / Raw(payload)))


def check(got, *a, **k):
    assert got is not None, "no reply"
    w = want(got, *a, **k)
    assert got == w, f"\n got  {Ether(got).summary()} {got.hex()}\n want {Ether(w).summary()} {w.hex()}"


def page_values(dut):
    """the 16 numbers of the last response, as http_status converted them (its BCD
    registers), with their signs"""
    h = dut.u.u_http
    bcd = int(h.bcd.value)
    neg = int(h.neg.value)
    vals = []
    for f in range(16):
        b = (bcd >> (40 * f)) & ((1 << 40) - 1)
        v = int(f"{b:010x}")
        if neg >> f & 1:
            v = -v
        vals.append(v & 0xFFFFFFFF)
    return vals


def live(dut):
    """the numbers the page should show now, from the design's own counters"""
    u = dut.u
    st = B.stats(u)
    s32 = lambda x: int(x.value) & 0xFFFFFFFF  # noqa: E731
    ppb = (gen_rom.to_s32(s32(u.rate)) * 763) >> 16
    return {"rx_ok": st["rx_ok"], "rx_bad": st["rx_bad"], "rx_drop": st["rx_drop"],
            "arp_tx": st["arp_tx"], "icmp_tx": st["icmp_tx"], "udp_rx": st["udp_rx"],
            "udp_tx": st["udp_tx"], "tcp_rx": int(u.tcp_rx.value), "tcp_tx": int(u.tcp_tx.value),
            "http": int(u.n_page.value), "ptp_offset": s32(u.offset), "ptp_delay": s32(u.mpd),
            "ptp_ppb": ppb & 0xFFFFFFFF, "ptp_state": int(u.servo.value),
            "uptime": int(u.uptime.value), "sw": int(dut.sw.value)}


def check_page(dut, page, body, sent_since=1):
    """body is what the board sent for page; its numbers must be the converted ones and
    those must be the design's counters (minus the frames sent since: the response itself)"""
    vals = page_values(dut)
    assert body == gen_rom.render(page, vals), (body, gen_rom.render(page, vals))
    now = live(dut)
    for f, name in enumerate(gen_rom.FIELDS):
        want_v = now[name]
        if name == "tcp_tx":
            want_v -= sent_since
        if name == "http" and page != 2:
            want_v -= 1                   # counted as its last byte went out
        if name == "uptime":
            assert want_v - 1 <= vals[f] <= want_v, (name, vals[f], want_v)
        else:
            assert vals[f] == want_v & 0xFFFFFFFF, (name, vals[f], want_v)


class Client:
    """one TCP connection from (ip, port). With retries, a step that gets no answer within
    rto_us is sent again (the board drops frames when both receive slots are full, and a real
    TCP retransmits), and stale answers to earlier tries are skipped"""

    def __init__(self, net, rng, ip=B.PC_IP, port=None, mac=B.PC_MAC, retries=0, rto_us=300):
        self.net, self.ip, self.mac = net, ip, mac
        self.retries, self.rto_us = retries, rto_us
        self.resent = 0
        self.port = port or rng.randint(32768, 60999)
        self.isn = rng.getrandbits(32)
        self.c = None                     # the server's ISN (the cookie)

    async def tx(self, seq, ack, flags, payload=b"", **k):
        await self.net.send(seg(self.ip, self.port, seq, ack, flags, payload, cmac=self.mac, **k))

    async def rx(self, timeout_us=300):
        return await self.net.get_tcp(self.ip, self.port, timeout_us)

    def chk(self, got, seq, ack, flags, payload=b"", **k):
        check(got, self.ip, self.port, seq, ack, flags, payload, cmac=self.mac, **k)

    async def step(self, send, ok):
        """send(), then the first segment ok() accepts; others (late answers to an earlier
        try) are skipped. Retransmits after rto_us, up to retries times"""
        for k in range(self.retries + 1):
            if k:
                self.resent += 1
            await send()
            while True:
                got = await self.rx(timeout_us=self.rto_us)
                if got is None:
                    break
                if ok(Ether(got)[TCP]):
                    return got
                assert self.retries, f"unexpected {Ether(got).summary()}"
        assert False, "no answer"

    async def connect(self, opts=None):
        got = await self.step(lambda: self.tx(self.isn, 0, "S", opts=opts),
                              lambda t: t.flags == "SA")
        self.c = Ether(got)[TCP].seq
        self.chk(got, self.c, self.isn + 1, "SA")
        await self.tx(self.isn + 1, self.c + 1, "A")
        if not self.retries:
            assert await self.rx(timeout_us=30) is None, "the handshake's ACK needs no answer"

    async def get(self, req, opts=None):
        """send the request, return the response body; checks the response segment"""
        got = await self.step(lambda: self.tx(self.isn + 1, self.c + 1, "PA", req, opts=opts),
                              lambda t: "F" in t.flags)
        p = Ether(got)
        body = bytes(p[TCP].payload)
        self.chk(got, self.c + 1, self.isn + 1 + len(req), "FPA", body)
        self.rlen = len(body)
        return body

    async def close(self, req_len):
        """the client's half of the close after a response of rlen bytes"""
        end = self.isn + 1 + req_len
        await self.tx(end, self.c + 2 + self.rlen, "A")     # everything, FIN included
        if not self.retries:
            assert await self.rx(timeout_us=30) is None
        got = await self.step(lambda: self.tx(end, self.c + 2 + self.rlen, "FA"),
                              lambda t: t.flags == "A")
        self.chk(got, self.c + 2 + self.rlen, end + 1, "A")


def split(body):
    head, _, b = body.partition(b"\r\n\r\n")
    return head, b


@cocotb.test()
async def test_get_index(dut):
    """the handshake, GET /, the page byte for byte, the close"""
    net = await setup(dut)
    rng = random.Random(SEED)
    c = Client(net, rng)
    await c.connect()
    req = b"GET / HTTP/1.1\r\nHost: 192.168.7.10\r\nUser-Agent: test\r\nAccept: */*\r\n\r\n"
    body = await c.get(req)
    check_page(dut, 0, body)
    head, html = split(body)
    assert head.startswith(b"HTTP/1.1 200 OK") and b"text/html" in head
    assert f"switches {SW:5d}".encode() in html, html
    await c.close(len(req))
    assert int(dut.u.n_conn.value) == 1 and int(dut.u.n_page.value) == 1
    assert int(dut.u.n_rst.value) == 0
    net.mon.check()


@cocotb.test()
async def test_json_and_404(dut):
    """GET /json parses as JSON with the design's numbers; anything else is a 404"""
    net = await setup(dut, sw=0xBEEF)
    rng = random.Random(SEED + 1)
    c = Client(net, rng)
    await c.connect()
    body = await c.get(b"GET /json HTTP/1.1\r\n\r\n")
    check_page(dut, 1, body)
    d = json.loads(split(body)[1])
    assert d["sw"] == 0xBEEF and d["tcp_rx"] == 3 and d["http"] == 0, d
    await c.close(len(b"GET /json HTTP/1.1\r\n\r\n"))
    for req in (b"GET /favicon.ico HTTP/1.1\r\n\r\n", b"POST / HTTP/1.1\r\n\r\n"):
        c = Client(net, rng)
        await c.connect()
        body = await c.get(req)
        assert body == gen_rom.render(2, page_values(dut)) and body.startswith(b"HTTP/1.1 404")
        await c.close(len(req))
    assert int(dut.u.n_404.value) == 2 and int(dut.u.n_page.value) == 1
    net.mon.check()


@cocotb.test()
async def test_lost_response(dut):
    """the response is lost: the client sends its request again and gets the same bytes
    (the numbers are fixed-width, so the length is the same even if a number changed)"""
    net = await setup(dut)
    rng = random.Random(SEED + 2)
    c = Client(net, rng)
    await c.connect()
    req = b"GET / HTTP/1.1\r\n\r\n"
    b1 = await c.get(req)
    b2 = await c.get(req)
    assert len(b1) == len(b2)
    check_page(dut, 0, b2)
    # a lost FIN-ACK: the client's FIN comes twice and is ACKed twice
    await c.close(len(req))
    await c.close(len(req))
    net.mon.check()


@cocotb.test()
async def test_close_unused(dut):
    """a client that connects and closes without asking: its FIN is answered with FIN+ACK,
    and its last ACK with nothing"""
    net = await setup(dut)
    rng = random.Random(SEED + 9)
    c = Client(net, rng)
    await c.connect()
    await c.tx(c.isn + 1, c.c + 1, "FA")
    c.chk(await c.rx(), c.c + 1, c.isn + 2, "FA")
    await c.tx(c.isn + 2, c.c + 2, "A")
    assert await c.rx(timeout_us=30) is None
    assert int(dut.u.n_page.value) == 0 and int(dut.u.n_404.value) == 0
    net.mon.check()


@cocotb.test()
async def test_resets(dut):
    """RFC 9293's answers for no such connection, and the segments that get none"""
    net = await setup(dut)
    rng = random.Random(SEED + 3)
    ip, port = B.PC_IP, 40000
    async def tx(*a, **k):
        await net.send(seg(ip, port, *a, **k))
    async def rx(t=60):
        return await net.get_tcp(ip, port, t)
    # SYN to a closed port: RST+ACK, seq 0, acknowledging the SYN
    await tx(1000, 0, "S", dport=81)
    check(await rx(), ip, port, 0, 1001, "RA", sport=81, win=0)
    # data to a closed port without ACK: the same, acknowledging the data and the FIN
    await tx(5000, 0, "F", b"hello", dport=8080)
    check(await rx(), ip, port, 0, 5006, "RA", sport=8080, win=0)
    # an ACK that no SYN+ACK of ours ever had: RST with its acknowledgment number
    await tx(2000, 0x12345678, "A", b"GET / ")
    check(await rx(), ip, port, 0x12345678, 2006, "R", win=0)
    # a SYN+ACK sent to a server: RST
    await tx(3000, 777, "SA")
    check(await rx(), ip, port, 777, 3001, "R", win=0)
    # an ACK to a closed port: RST with its number
    await tx(4000, 999, "A", dport=22)
    check(await rx(), ip, port, 999, 4000, "R", sport=22, win=0)
    # never answered: a RST (to any port), a segment with no ACK, SYN or RST
    for flags, dport in (("R", 80), ("RA", 80), ("R", 81), ("", 80), ("P", 80), ("F", 80)):
        await tx(6000, 1, flags, b"x" if "P" in flags else b"", dport=dport)
        assert await rx(30) is None, flags
    assert int(dut.u.n_rst.value) == 5
    # a real connection still works after all that
    c = Client(net, rng)
    await c.connect()
    await c.get(b"GET / ")
    net.mon.check()


@cocotb.test()
async def test_options(dut):
    """a Linux-style SYN with MSS, SACK, timestamps and window scale: the SYN+ACK carries only
    its own MSS (so none of the others are in use); a request with a timestamp option: the payload after it"""
    net = await setup(dut)
    rng = random.Random(SEED + 4)
    c = Client(net, rng)
    await c.connect(opts=[("MSS", 1460), ("SAckOK", b""), ("Timestamp", (12345, 0)),
                          ("NOP", None), ("WScale", 7)])
    req = b"GET /json HTTP/1.1\r\n\r\n"
    body = await c.get(req, opts=[("NOP", None), ("NOP", None), ("Timestamp", (12346, 1))])
    check_page(dut, 1, body)
    net.mon.check()


@cocotb.test()
async def test_cookie_epoch(dut):
    """a cookie is good in its epoch and the next one (2^EPOCH_LOG2 clocks each here), and
    not after: then the request gets a RST"""
    net = await setup(dut)
    rng = random.Random(SEED + 5)
    ep_ns = (1 << EPOCH_LOG2) * B.CLK_NS
    c = Client(net, rng)
    await c.connect()
    await Timer(ep_ns, "ns")              # one epoch later: in the next one, still good
    await c.get(b"GET / ")
    c2 = Client(net, rng)
    await c2.connect()
    await Timer(2 * ep_ns, "ns")          # two epochs on: too old
    await c2.tx(c2.isn + 1, c2.c + 1, "PA", b"GET / ")
    check(await c2.rx(), c2.ip, c2.port, c2.c + 1, c2.isn + 7, "R", win=0)
    # the same address and port again gets a fresh cookie
    c2.isn += 1000
    await c2.connect()
    await c2.get(b"GET / ")
    net.mon.check()


@cocotb.test()
async def test_bad_segments(dut):
    """a bad TCP checksum, a segment to another IP, a header length past the datagram: all
    dropped and counted (rx_drop), never answered"""
    net = await setup(dut)
    rng = random.Random(SEED + 6)
    ip, port = B.PC_IP, 41000
    p = seg(ip, port, 1, 0, "S")
    good = bytes(p)
    await net.send(Ether(good[:-1] + bytes([good[-1] ^ 1])) if len(p[TCP].payload) else
                   seg(ip, port, 1, 0, "S", chksum=0x1234))
    pk = seg(ip, port, 1, 0, "S")
    pk[IP].dst = "192.168.7.11"
    await net.send(pk)
    raw = bytearray(bytes(seg(ip, port, 1, 0, "S")))
    raw[14 + 20 + 12] = 0xF0              # data offset 15: 60 bytes, but only 20 are there
    pk = Ether(bytes(raw))
    del pk[TCP].chksum
    await net.send(Ether(bytes(pk)))
    # a source IP no host can have: broadcast, multicast, 0
    for sip in ("255.255.255.255", "224.0.0.5", "0.0.0.0"):
        await net.send(seg(sip, port, 1, 0, "S"))
    assert await net.get_tcp(ip, port, 60) is None
    await ClockCycles(dut.clk, 100)
    st = B.stats(dut.u)
    assert st["rx_drop"] == 6 and int(dut.u.tcp_rx.value) == 0, st
    net.mon.check()


@cocotb.test()
async def test_split_request(dut):
    """a request in two segments: the server answers the first (it only reads the request
    line), and the second, which arrives after its FIN... before the client saw it, gets the
    response again (same seq), which the client drops as a duplicate"""
    net = await setup(dut)
    rng = random.Random(SEED + 7)
    c = Client(net, rng)
    await c.connect()
    p1, p2 = b"GET / HTTP/1.1\r\n", b"Host: x\r\n\r\n"
    body = await c.get(p1)
    assert body.startswith(b"HTTP/1.1 200")
    await c.tx(c.isn + 1 + len(p1), c.c + 1, "PA", p2)
    got = await c.rx()
    # the second segment doesn't start with GET: a 404 at the same seq, which the client
    # discards (it already has those bytes); its ACK covers both segments
    b2 = bytes(Ether(got)[TCP].payload)
    c.chk(got, c.c + 1, c.isn + 1 + len(p1) + len(p2), "FPA", b2)
    # after the client got the response, more data is just ACKed
    await c.tx(c.isn + 1 + len(p1) + len(p2), c.c + 2 + len(body), "PA", b"more")
    c.chk(await c.rx(), c.c + 2 + len(body), c.isn + 1 + len(p1) + len(p2) + 4, "A")
    net.mon.check()


@cocotb.test()
async def test_many_clients(dut):
    """eight clients on two hosts at once, their segments interleaved at random, with pings
    and UDP echo in between: every client gets its page and the UDP and ping traffic is
    answered as before. Bursts overflow the two receive slots, so frames get dropped and
    the clients retransmit, as TCP does (a ping or echo that got no answer is sent again)"""
    net = await setup(dut)
    rng = random.Random(SEED + 8)
    hosts = [(B.PC_IP, B.PC_MAC), ("192.168.7.33", "00:11:22:33:44:55")]
    clients = [Client(net, rng, ip=hosts[k % 2][0], mac=hosts[k % 2][1], retries=8, rto_us=500)
               for k in range(8)]
    reqs = [rng.choice([b"GET / HTTP/1.1\r\n\r\n", b"GET /json HTTP/1.1\r\n\r\n", b"GET /x "])
            for _ in clients]
    done = []

    async def run(c, req):
        await Timer(rng.randint(0, 200), "us")
        await c.connect()
        body = await c.get(req)
        page = 0 if req.startswith(b"GET / ") else 1 if req.startswith(b"GET /json ") else 2
        assert body[:12] in (b"HTTP/1.1 200", b"HTTP/1.1 404")
        assert (page == 2) == body.startswith(b"HTTP/1.1 404"), (req, body[:20])
        assert len(body) == len(gen_rom.render(page, [0] * 16))
        await c.close(len(req))
        done.append(c)

    answered = set()

    async def noise():
        for k in range(6):
            await Timer(rng.randint(20, 120), "us")
            for _ in range(8):
                if k % 2:
                    await net.send(B.ping(b"abcd" * 8, seq=k))
                else:
                    await net.send(B.udp(b"echo me %d" % k, dport=7))
                f = await net.get_other(timeout_us=500)
                while f is not None:
                    p = Ether(f)
                    if ARP in p:                  # the echo needs the PC's MAC: answer
                        await net.send(B.arp_reply_to_board())
                        f = await net.get_other(timeout_us=500)
                        continue
                    answered.add(p[ICMP].seq if ICMP in p else int(bytes(p[UDP].payload)[8:p[UDP].len - 8]))
                    f = None if k in answered else await net.get_other(timeout_us=500)
                if k in answered:
                    break

    tasks = [cocotb.start_soon(run(c, r)) for c, r in zip(clients, reqs)]
    tasks.append(cocotb.start_soon(noise()))
    for t in tasks:
        await t
    assert len(done) == 8 and answered == set(range(6)), (len(done), answered)
    resent = sum(c.resent for c in clients)
    dut._log.info(f"{resent} TCP retransmissions, {B.stats(dut.u)['rx_drop']} frames dropped")
    assert int(dut.u.n_conn.value) >= 8 and int(dut.u.n_rst.value) == 0
    net.mon.check()

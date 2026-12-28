"""wg_engine (the data plane) against the Python WireGuard model.

The test plays the PC side with wgpeer/wgref: it installs keypairs through the engine's
registers the way fw/wg.c does after a handshake, sends transport messages into the engine's
receive stream, and decrypts what comes out of its transmit stream with the model. Every reply
must be byte for byte the model's (wgpeer.board_reply), and every hostile message must be dropped
with the right counter and leave no trace (no reply, window unmoved).

    make -C wg/dv engine [SEED=n]
"""
import os
import random
import struct
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, ReadOnly, FallingEdge

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'model'))
import wgref as W                       # noqa: E402
import wgpeer as P                      # noqa: E402

SEED = int(os.environ.get('SEED', '1'))
N_FUZZ = int(os.environ.get('N_FUZZ', '300'))

PEER_IP, BOARD_IP = '10.7.0.1', '10.7.0.2'
OUTER_PEER = 0xC0A80701                  # 192.168.7.1
PEER_PORT = 40000
LISTEN = 51820

# register offsets (wg_engine.sv)
R_ID, R_CTRL, R_STATUS, R_EVENTS = 0x00, 0x04, 0x08, 0x0C
R_MYIP, R_NET, R_MASK, R_PORTS = 0x10, 0x14, 0x18, 0x1C
R_EPIP, R_EPPORT, R_SEND, R_NEXT = 0x20, 0x24, 0x28, 0x2C
R_CMD, R_TXDIP, R_TXDPORT, R_MRINFO, R_MRSIP, R_MRSPORT, R_RXDONE = 0x30, 0x34, 0x38, 0x3C, 0x40, 0x44, 0x48
STATS = ['rx', 'data_ok', 'auth', 'replay', 'bad', 'hs', 'hs_drop', 'tx', 'nokey', 'in_drop',
         'in_cpu', 'echo', 'keepalive', 'cpu_drop', 'toobig']
SLOT = 0x400
MB_RX, MB_TX, KEYS = 0x800, 0x1000, 0x100


def ip2i(a):
    return int.from_bytes(P.ip4(a), 'big')


class TB:
    def __init__(self, dut):
        self.dut = dut
        self.rxq = []                    # bytes (data, last) still to give the engine
        self.tx = []                     # datagrams the engine sent: (dip, dport, sport, payload)
        self.cur = []
        self.rng = random.Random(SEED)
        self.backpressure = True

    async def start(self):
        d = self.dut
        cocotb.start_soon(Clock(d.clk, 10, units='ns').start())
        d.rst_n.value = 0
        d.stb.value = 0
        d.we.value = 0
        d.sel.value = 0xF
        d.rx_valid.value = 0
        d.tx_full.value = 0
        await ClockCycles(d.clk, 3)
        d.rst_n.value = 1
        cocotb.start_soon(self.rx_driver())
        cocotb.start_soon(self.tx_monitor())
        await ClockCycles(d.clk, 2)

    async def rx_driver(self):
        """A show-ahead FIFO: drive the head between edges, sample rx_pop before the edge."""
        d = self.dut
        await FallingEdge(d.clk)
        while True:
            if self.rxq:
                b, last = self.rxq[0]
                d.rx_valid.value = 1
                d.rx_data.value = b
                d.rx_last.value = last
            else:
                d.rx_valid.value = 0
            await ReadOnly()
            pop = bool(self.rxq) and d.rx_pop.value == 1
            await RisingEdge(d.clk)
            if pop:
                self.rxq.pop(0)
            await FallingEdge(d.clk)

    async def tx_monitor(self):
        d = self.dut
        while True:
            await FallingEdge(d.clk)
            full = self.backpressure and self.rng.random() < 0.2
            d.tx_full.value = int(full)
            await ReadOnly()
            if d.tx_push.value and not full:
                self.cur.append(int(d.tx_data.value))
                if d.tx_last.value:
                    m = bytes(self.cur)
                    self.cur = []
                    dip, dport, sport = struct.unpack('>IHH', m[:8])
                    self.tx.append((dip, dport, sport, m[8:]))

    async def wr(self, adr, val):
        d = self.dut
        await FallingEdge(d.clk)
        d.stb.value = 1
        d.we.value = 1
        d.adr.value = adr
        d.dat_w.value = val & 0xFFFFFFFF
        await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.stb.value = 0
        d.we.value = 0

    async def rd(self, adr):
        d = self.dut
        await FallingEdge(d.clk)
        d.stb.value = 1
        d.we.value = 0
        d.adr.value = adr
        await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.stb.value = 0
        await ReadOnly()
        assert d.ack.value == 1
        return int(d.dat_r.value)

    async def stats(self):
        return {k: await self.rd(0x80 + 4 * i) for i, k in enumerate(STATS)}

    def send(self, payload, sip=OUTER_PEER, sport=PEER_PORT, dport=LISTEN):
        meta = struct.pack('>IHHH', sip, sport, dport, len(payload))
        for i, b in enumerate(meta):
            self.rxq.append((b, 0))
        for i, b in enumerate(payload):
            self.rxq.append((b, int(i == len(payload) - 1)))

    async def idle(self, n=40000):
        """Wait until the engine has eaten its input and gone quiet."""
        for _ in range(n // 50):
            await ClockCycles(self.dut.clk, 50)
            if not self.rxq and int(self.dut.st.value) == 0 and not int(self.dut.cmd_pend.value):
                await ClockCycles(self.dut.clk, 20)
                if not self.rxq and int(self.dut.st.value) == 0:
                    return
        raise AssertionError(f'engine never went idle: st {int(self.dut.st.value)} rxq {len(self.rxq)} n {int(self.dut.n.value)} mode {int(self.dut.mode.value)}')

    async def install(self, slot, local, remote, send_key, recv_key, conf=True):
        for i in range(8):
            await self.wr(KEYS + 64 * slot + 4 * i, struct.unpack_from('<I', send_key, 4 * i)[0])
            await self.wr(KEYS + 64 * slot + 32 + 4 * i, struct.unpack_from('<I', recv_key, 4 * i)[0])
        await self.wr(SLOT + 32 * slot + 4, local)
        await self.wr(SLOT + 32 * slot + 8, remote)
        await self.wr(SLOT + 32 * slot, 1 | 2 | (4 if conf else 0))

    async def config(self):
        await self.wr(R_MYIP, ip2i(BOARD_IP))
        await self.wr(R_NET, ip2i(PEER_IP) & 0xFFFFFF00)
        await self.wr(R_MASK, 0xFFFFFF00)
        await self.wr(R_PORTS, LISTEN | (7 << 16))
        await self.wr(R_CTRL, 1)


class PcSide:
    """The PC's half of keypairs the test installs in the engine."""

    def __init__(self, rng):
        self.rng = rng
        self.kps = {}

    def new(self, slot):
        send, recv = self.rng.randbytes(32), self.rng.randbytes(32)
        local, remote = self.rng.getrandbits(32), self.rng.getrandbits(32)
        kp = P.Keypair(remote, local, recv, send, True)   # PC: local = board's remote
        kp.slot = slot
        self.kps[slot] = kp
        # the board's view: local idx, remote idx, its send key = PC recv, its recv key = PC send
        return local, remote, kp.recv, kp.send

    def seal(self, slot, pkt, ctr=None):
        kp = self.kps[slot]
        c = kp.send_ctr if ctr is None else ctr
        if ctr is None:
            kp.send_ctr += 1
        return W.data_message(kp.remote, c, kp.send, pkt)

    def open(self, msg):
        """Open a message from the board: (slot, counter, plaintext) or None."""
        idx = struct.unpack_from('<I', msg, 4)[0]
        for s, kp in self.kps.items():
            if kp.local == idx:
                r = W.open_data(msg, kp.recv)
                if r is None:
                    return None
                return s, r[1], r[2]
        return None


def ping(ident, seq, n, src=PEER_IP, dst=BOARD_IP, rng=None):
    data = bytes((rng or random).getrandbits(8) for _ in range(n))
    return P.icmp_echo(src, dst, ident, seq, data)


def expect_reply(pkt):
    return P.board_reply(pkt + W.pad16(pkt), ip2i(BOARD_IP), ip2i(PEER_IP) & 0xFFFFFF00, 0xFFFFFF00)


async def setup(dut):
    tb = TB(dut)
    await tb.start()
    assert await tb.rd(R_ID) == 0x31304757
    await tb.config()
    pc = PcSide(tb.rng)
    await tb.install(0, *pc.new(0))
    await tb.wr(R_SEND, 0x100 | 0)
    return tb, pc


async def check_echo(tb, pc, pkt, slot=0):
    n_tx = len(tb.tx)
    tb.send(pc.seal(slot, pkt))
    await tb.idle()
    assert len(tb.tx) == n_tx + 1, 'no reply'
    dip, dport, sport, msg = tb.tx[-1]
    assert (dip, dport, sport) == (OUTER_PEER, PEER_PORT, LISTEN)
    r = pc.open(msg)
    assert r is not None, 'reply does not authenticate'
    want = expect_reply(pkt)
    assert r[2] == want + W.pad16(want), 'reply differs from the model'
    return r


@cocotb.test()
async def test_echo(dut):
    """Ping and UDP echo inside the tunnel, every size from 28 to 1440 bytes by steps."""
    tb, pc = await setup(dut)
    rng = tb.rng
    for i, n in enumerate([0, 1, 15, 16, 17, 56, 100, 255, 1000, 1412]):
        await check_echo(tb, pc, ping(0x1234, i, n, rng=rng))
    for n in [0, 1, 5, 64, 999, 1412]:
        await check_echo(tb, pc, P.udp(PEER_IP, BOARD_IP, 5555, 7, rng.randbytes(n)))
    s = await tb.stats()
    assert s['echo'] == 16 and s['tx'] == 16 and s['data_ok'] == 16 and s['auth'] == 0, s
    # the counters the board used are 0, 1, 2, ...: read the slot's send counter
    assert await tb.rd(SLOT + 12) == 16
    assert await tb.rd(SLOT + 20) == 16          # packets received on slot 0
    dut._log.info(f'16 echoes match the model: {s}')


@cocotb.test()
async def test_to_cpu(dut):
    """Handshake messages and inner packets the hardware doesn't answer go to MB_RX."""
    tb, pc = await setup(dut)
    rng = tb.rng
    init = rng.randbytes(148)
    init = b'\x01\0\0\0' + init[4:]
    tb.send(init, sip=0x0A000001, sport=1234)
    await tb.idle()
    st = await tb.rd(R_STATUS)
    assert st & 1, 'MB_RX should be full'
    info = await tb.rd(R_MRINFO)
    assert info & 0x7FF == 148 and not (info >> 16) & 1
    assert await tb.rd(R_MRSIP) == 0x0A000001 and await tb.rd(R_MRSPORT) == 1234
    got = b''
    for i in range(37):
        got += struct.pack('<I', await tb.rd(MB_RX + 4 * i))
    assert got == init
    # while it is full, a second handshake is dropped
    tb.send(b'\x02\0\0\0' + rng.randbytes(88))
    await tb.idle()
    s = await tb.stats()
    assert s['hs'] == 1 and s['hs_drop'] == 1
    await tb.wr(R_RXDONE, 1)
    assert not (await tb.rd(R_STATUS)) & 1
    # an inner UDP datagram to another port: the CPU's (kind 1, slot 0)
    pkt = P.udp(PEER_IP, BOARD_IP, 5555, 9999, b'for the firmware')
    tb.send(pc.seal(0, pkt))
    await tb.idle()
    info = await tb.rd(R_MRINFO)
    assert (info >> 16) & 1 == 1 and (info >> 17) & 3 == 0
    n = info & 0x7FF
    got = b''
    for i in range((n + 3) // 4):
        got += struct.pack('<I', await tb.rd(MB_RX + 4 * i))
    assert got[:len(pkt)] == pkt
    await tb.wr(R_RXDONE, 1)
    s = await tb.stats()
    assert s['in_cpu'] == 1 and s['tx'] == 0


@cocotb.test()
async def test_hostile(dut):
    """Forged, replayed, truncated, misaddressed and spoofed messages: dropped, counted, no
    reply, and the replay window doesn't move."""
    tb, pc = await setup(dut)
    rng = tb.rng
    good = pc.seal(0, ping(1, 1, 32, rng=rng))
    tb.send(good)
    await tb.idle()
    assert len(tb.tx) == 1
    expect = {k: 0 for k in STATS}
    expect.update(rx=1, data_ok=1, echo=1, tx=1)

    async def drop(msg, why, **kw):
        n_tx = len(tb.tx)
        tb.send(msg, **kw)
        await tb.idle()
        expect['rx'] += 1
        expect[why] += 1
        s = await tb.stats()
        assert s == expect, (why, s, expect)
        assert len(tb.tx) == n_tx, f'{why}: a reply went out'

    await drop(good, 'replay')                                     # the same message again
    for pos in [0 + 16, 40, len(good) - 1, len(good) - 16]:        # a bit flipped: ciphertext, tag
        bad = bytearray(pc.seal(0, ping(1, 2, 32, rng=rng)))
        bad[pos] ^= 0x10
        await drop(bytes(bad), 'auth')
    bad = bytearray(pc.seal(0, ping(1, 3, 32, rng=rng)))
    bad[8] ^= 1                                                    # the counter (nonce) changed
    await drop(bytes(bad), 'auth')
    m = pc.seal(0, ping(1, 4, 32, rng=rng))
    for cut in [len(m) - 1, len(m) - 16, 40, 32]:                  # truncated: tag fails
        await drop(m[:cut], 'auth')
    for cut in [31, 16, 4, 1]:                                     # shorter than any message
        await drop(m[:cut], 'bad')
    m = bytearray(pc.seal(0, ping(1, 5, 32, rng=rng)))
    m[4] ^= 0xFF                                                   # unknown receiver index
    await drop(bytes(m), 'bad')
    m = bytearray(pc.seal(0, ping(1, 6, 32, rng=rng)))
    m[1] = 1                                                       # reserved bytes not zero
    await drop(bytes(m), 'bad')
    await drop(b'\x05\0\0\0' + bytes(60), 'bad')                   # unknown type
    await drop(pc.seal(0, ping(1, 7, 32, rng=rng)), 'bad', dport=51821)   # not our port
    # a counter far below the window (2048 behind the highest seen)
    pc.kps[0].send_ctr = 5000
    tb.send(pc.seal(0, ping(1, 8, 8, rng=rng)))
    await tb.idle()
    expect.update(rx=expect['rx'] + 1, data_ok=expect['data_ok'] + 1, echo=expect['echo'] + 1,
                  tx=expect['tx'] + 1)
    assert len(tb.tx) == 2
    await drop(pc.seal(0, ping(1, 9, 8, rng=rng), ctr=5000 - 64), 'replay')
    # inside the window, never seen: accepted once
    tb.send(pc.seal(0, ping(1, 10, 8, rng=rng), ctr=5000 - 63))
    await tb.idle()
    assert len(tb.tx) == 3
    expect.update(rx=expect['rx'] + 1, data_ok=expect['data_ok'] + 1, echo=expect['echo'] + 1,
                  tx=expect['tx'] + 1)
    await drop(pc.seal(0, ping(1, 10, 8, rng=rng), ctr=5000 - 63), 'replay')
    # authentic but spoofed inside: a source outside the allowed IPs, or not to my tunnel IP
    tb.tx = tb.tx[:1]
    for p in [ping(1, 11, 8, src='10.8.0.1', rng=rng), ping(1, 12, 8, dst='10.7.0.3', rng=rng)]:
        tb.send(pc.seal(0, p))
        await tb.idle()
        expect.update(rx=expect['rx'] + 1, data_ok=expect['data_ok'] + 1, in_drop=expect['in_drop'] + 1)
        assert await tb.stats() == expect
        assert len(tb.tx) == 1
    # a bad inner IP header checksum
    p = bytearray(ping(1, 13, 8, rng=rng))
    p[10] ^= 1
    tb.send(pc.seal(0, bytes(p)))
    await tb.idle()
    expect.update(rx=expect['rx'] + 1, data_ok=expect['data_ok'] + 1, in_drop=expect['in_drop'] + 1)
    assert await tb.stats() == expect
    # IP options (header length 6 words): the source is still checked before the CPU sees it
    def with_options(src):
        p = bytearray(ping(1, 14, 8, src=src, rng=rng))
        p = bytearray(p[:20]) + b'\x01\x01\x01\x00' + p[20:]         # NOP NOP NOP EOL
        p[0] = 0x46
        p[2:4] = struct.pack('!H', len(p))
        p[10:12] = b'\0\0'
        p[10:12] = struct.pack('!H', P.csum(bytes(p[:24])))
        return bytes(p)
    tb.send(pc.seal(0, with_options('10.8.0.1')))                  # outside the allowed IPs
    await tb.idle()
    expect.update(rx=expect['rx'] + 1, data_ok=expect['data_ok'] + 1, in_drop=expect['in_drop'] + 1)
    assert await tb.stats() == expect
    assert not (await tb.rd(R_STATUS)) & 1, 'a spoofed packet with IP options reached the CPU'
    tb.send(pc.seal(0, with_options(PEER_IP)))                     # allowed: the CPU's
    await tb.idle()
    expect.update(rx=expect['rx'] + 1, data_ok=expect['data_ok'] + 1, in_cpu=expect['in_cpu'] + 1)
    assert await tb.stats() == expect
    assert (await tb.rd(R_STATUS)) & 1
    await tb.wr(R_RXDONE, 1)
    dut._log.info(f'every hostile message dropped: {expect}')


@cocotb.test()
async def test_slot_rewritten(dut):
    """The CPU replaces the keypair in a slot while a packet under the old one is being
    decrypted (or a reply encrypted): that packet is dropped, and the new keypair starts with a
    clean window and send counter."""
    tb, pc = await setup(dut)
    rng = tb.rng
    tb.backpressure = False
    await check_echo(tb, pc, ping(4, 1, 16, rng=rng))
    pc.kps[0].send_ctr = 1000                                     # old keypair's window at 1000
    await check_echo(tb, pc, ping(4, 2, 16, rng=rng))
    DEC, ENC = 5, 14                                               # st_t values
    for when in (DEC, ENC):
        old = pc.seal(0, ping(4, 3, 1400, rng=rng))
        n_tx = len(tb.tx)
        before = await tb.stats()
        tb.send(old)
        for _ in range(20000):
            await RisingEdge(dut.clk)
            if int(dut.st.value) == when:
                break
        else:
            raise AssertionError(f'never reached state {when}')
        await tb.install(0, *pc.new(0), conf=True)                 # the firmware reuses slot 0
        await tb.idle()
        s = await tb.stats()
        assert len(tb.tx) == n_tx, 'a packet went out of a rewritten slot'
        assert s['nokey'] == before['nokey'] + 1, s
        # the new keypair: its counter 0 is fresh (the old window didn't leak in), and the
        # reply is sent under it with counter 0
        r = await check_echo(tb, pc, ping(4, 4, 16, rng=rng))
        assert r[0] == 0 and r[1] == 0
    # a key word written makes the slot invalid with fresh counters until CTRL says valid
    await tb.wr(KEYS + 4, 0x12345678)
    assert not (await tb.rd(SLOT)) & 1 and await tb.rd(SLOT + 12) == 0
    dut._log.info('rewritten slots: the in-flight packets dropped, new keypairs clean')


@cocotb.test()
async def test_keypairs(dut):
    """Key rotation: a new keypair installed as 'next' (responder side) is not used to send until a
    packet authenticates under it; then it is current, the old one still decrypts, and the CPU's
    keepalive and packets go out under the current one. No keypair: nothing is sent."""
    tb, pc = await setup(dut)
    rng = tb.rng
    await check_echo(tb, pc, ping(2, 1, 16, rng=rng))
    await tb.install(1, *pc.new(1), conf=False)
    await tb.wr(R_NEXT, 0x100 | 1)
    # still slot 0 for sending, and slot 0's late packets still work
    r = await check_echo(tb, pc, ping(2, 2, 16, rng=rng), slot=0)
    assert r[0] == 0
    # the first packet under slot 1 confirms it: the reply goes out under slot 1
    r = await check_echo(tb, pc, ping(2, 3, 16, rng=rng), slot=1)
    assert r[0] == 1 and r[1] == 0
    assert await tb.rd(R_SEND) == 0x101 and not (await tb.rd(R_NEXT)) & 0x100
    assert (await tb.rd(R_EVENTS)) & 4
    # an old-keypair packet (slot 0) is still accepted; the reply uses the current keypair
    r = await check_echo(tb, pc, ping(2, 4, 16, rng=rng), slot=0)
    assert r[0] == 1
    # the CPU sends: a keepalive (empty) and a packet of its own
    for pkt in [b'', P.udp(BOARD_IP, PEER_IP, 4000, 5000, b'from the cpu')]:
        for i in range(0, len(pkt), 4):
            await tb.wr(MB_TX + i, struct.unpack('<I', pkt[i:i + 4].ljust(4, b'\0'))[0])
        n = len(tb.tx)
        await tb.wr(R_CMD, 2 | (len(pkt) << 16))
        await tb.idle()
        assert len(tb.tx) == n + 1
        r = pc.open(tb.tx[-1][3])
        assert r and r[0] == 1 and r[2] == pkt + W.pad16(pkt)
    # a raw datagram (a handshake message) to an address of the CPU's choosing
    raw = rng.randbytes(92)
    for i in range(0, 92, 4):
        await tb.wr(MB_TX + i, struct.unpack_from('<I', raw, i)[0])
    await tb.wr(R_TXDIP, 0x0A0B0C0D)
    await tb.wr(R_TXDPORT, 777)
    await tb.wr(R_CMD, 1 | (92 << 16))
    await tb.idle()
    assert tb.tx[-1] == (0x0A0B0C0D, 777, LISTEN, raw)
    # no current keypair: the CPU's packet is refused, event 3
    await tb.wr(R_SEND, 0)
    n = len(tb.tx)
    await tb.wr(R_CMD, 2 | (0 << 16))
    await tb.idle()
    assert len(tb.tx) == n and (await tb.rd(R_EVENTS)) & 8
    s = await tb.stats()
    assert s['nokey'] == 1
    # a ping when there's no current keypair: authenticated, but no reply
    tb.send(pc.seal(1, ping(2, 5, 16, rng=rng)))
    await tb.idle()
    assert len(tb.tx) == n and (await tb.stats())['nokey'] == 2


@cocotb.test()
async def test_fuzz(dut):
    """Random traffic: good pings, UDP echoes, CPU packets, forgeries, replays, truncations,
    reordering within the window, all interleaved; the stats must match a model of the engine."""
    tb, pc = await setup(dut)
    rng = tb.rng
    expect = {k: 0 for k in STATS}
    sent = []                              # good messages already accepted (for replays)
    win = W.ReplayWindow(64)
    held = []                              # messages held back to deliver out of order
    for i in range(N_FUZZ):
        kind = rng.choice(['ping', 'udp', 'forge', 'replay', 'cut', 'late', 'cpu'])
        expect['rx'] += 1
        if kind in ('ping', 'udp', 'late'):
            n = rng.randrange(0, 300)
            pkt = ping(3, i, n, rng=rng) if kind != 'udp' else P.udp(PEER_IP, BOARD_IP, 1, 7, rng.randbytes(n))
            ctr = pc.kps[0].send_ctr
            msg = pc.seal(0, pkt)
            if kind == 'late':                 # hold it, send something newer first
                held.append((ctr, msg))
                expect['rx'] -= 1
                continue
            tb.send(msg)
            ok = win.check(ctr)
        elif kind == 'forge':
            msg = bytearray(pc.seal(0, ping(3, i, rng.randrange(0, 100), rng=rng)))
            msg[rng.randrange(16, len(msg))] ^= 1 << rng.randrange(8)
            tb.send(bytes(msg))
            expect['auth'] += 1
            continue
        elif kind == 'replay' and sent:
            ctr, msg = rng.choice(sent)
            tb.send(msg)
            expect['replay'] += 1
            continue
        elif kind == 'cut':
            msg = pc.seal(0, ping(3, i, rng.randrange(0, 100), rng=rng))
            cut = rng.randrange(1, len(msg))
            tb.send(msg[:cut])
            expect['bad' if cut < 32 else 'auth'] += 1
            continue
        elif kind == 'cpu':
            expect['rx'] -= 1
            await tb.idle()
            pkt = P.udp(BOARD_IP, PEER_IP, 1, 2, rng.randbytes(rng.randrange(0, 200)))
            for j in range(0, len(pkt), 4):
                await tb.wr(MB_TX + j, struct.unpack('<I', pkt[j:j + 4].ljust(4, b'\0'))[0])
            await tb.wr(R_CMD, 2 | (len(pkt) << 16))
            expect['tx'] += 1
            continue
        else:
            expect['rx'] -= 1
            continue
        if ok:
            win.update(ctr)
            sent.append((ctr, msg))
            expect['data_ok'] += 1
            expect['echo'] += 1
            expect['tx'] += 1
        else:
            expect['replay'] += 1
        if held and rng.random() < 0.5:        # deliver a held one (maybe now outside the window)
            ctr, msg = held.pop(0)
            tb.send(msg)
            expect['rx'] += 1
            if win.check(ctr):
                win.update(ctr)
                sent.append((ctr, msg))
                expect['data_ok'] += 1
                expect['echo'] += 1
                expect['tx'] += 1
            else:
                expect['replay'] += 1
        if rng.random() < 0.3:
            await tb.idle()
    await tb.idle(20000)
    s = await tb.stats()
    assert s == expect, (s, expect)
    for _, _, _, msg in tb.tx:
        assert pc.open(msg) is not None
    dut._log.info(f'{N_FUZZ} random steps: {s}')

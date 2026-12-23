"""cocotb tests of the PTP slave (net_ptp: the stack, ptp_clock, ptp_slave, the echo app) against
a simulated PTP master, as ptp4l on a PC would be, through the RMII pins.

The master (PtpMaster) has its own clock that runs at a frequency offset from the board's
(ptp/ptp_sim.py's Master: offset, temperature swing, random walk), stamps with an 8 ns
granularity like a PC NIC, and sees each frame after a path delay with jitter. A frame for the
board lands on a 50 MHz edge, as the PHY's FIFO re-times it, so receive stamps are 0..20 ns
late, which is the real granularity of stamping at RMII.

Every exchange is checked two ways:
  * the stamps: t2 must be the board's time at the edge the frame's first dibit was launched
    on RMII, and t3 the board's time at the edge its own first dibit went out (read off the
    clock at those edges here);
  * the servo: ptp/ptp_model.py's Servo gets the same t1..t4 and must agree with the RTL bit
    for bit (state, offset, path delay, rate, steps, counters) after every Sync.
The true error (board time - master time, read at random edges) is what the accuracy numbers
are made of. They are SIMULATED: the RTL is real, the master, the oscillators and the network
are models.

    make -C netstack/dv ptp
    make -C netstack/dv ptp TESTCASE=test_ptp_lock SEED=3
"""
import math
import os
import random
import struct
import sys

import cocotb
from cocotb.queue import Queue
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer
from cocotb.utils import get_sim_time

from scapy.layers.inet import ICMP, IP, UDP
from scapy.layers.l2 import Ether
from scapy.packet import Raw

import netbfm as B
import fcov

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ptp"))
from ptp_model import BILLION, Servo, corr_ns, from_ns, gains  # noqa: E402
from ptp_sim import Master  # noqa: E402

SEED = int(os.environ.get("SEED", "1"))
INTERVAL = float(os.environ.get("PTP_INTERVAL", "0.03125"))  # dv/Makefile builds the gains for it
G = gains(INTERVAL, int(os.environ.get("PTP_FEST", "16")))
MASTER_TIMEOUT = int(os.environ.get("PTP_MASTER_TIMEOUT", "15000000"))
DREQ_TIMEOUT = int(os.environ.get("PTP_DREQ_TIMEOUT", "5000000"))
PTP_MAC = "01:00:5e:00:01:81"
PTP_IP = "224.0.1.129"
CLK_NS = 20
MASTER_ID = bytes.fromhex("a4bb6dfffe123456") + b"\x00\x01"
MY_PORT = bytes.fromhex("024a46fffe50000a") + b"\x00\x01"
T_SYNC, T_DREQ, T_FU, T_DRESP, T_ANNOUNCE = 0, 1, 8, 9, 0xB


def N(seconds):
    """Syncs in that much simulated time"""
    return int(round(seconds / INTERVAL))


def now_ns():
    return get_sim_time("ns")


def board_time(dut):
    return (int(dut.u.time_sec.value), int(dut.u.time_ns.value))


# ---- PTP messages ------------------------------------------------------------------------
def ts_bytes(ts):
    return ts[0].to_bytes(6, "big") + ts[1].to_bytes(4, "big")


def ptp_msg(mtype, seq, body=b"", src=None, domain=0, two_step=True, corr=0, control=None,
            log_int=-4, version=2):
    src = MASTER_ID if src is None else src
    length = 34 + len(body)
    flags = 0x0200 if (two_step and mtype == T_SYNC) else 0
    if control is None:
        control = {T_SYNC: 0, T_DREQ: 1, T_FU: 2, T_DRESP: 3}.get(mtype, 5)
    hdr = struct.pack(">BBHBBHqI10sHBb", mtype, version, length, domain, 0, flags, corr, 0, src,
                      seq, control, log_int)
    return hdr + body


def ptp_frame(payload, event, src_mac=B.PC_MAC, src_ip=B.PC_IP, dst_mac=PTP_MAC, dst_ip=PTP_IP,
              dport=None):
    port = 319 if event else 320
    return B.wire(Ether(dst=dst_mac, src=src_mac) / IP(src=src_ip, dst=dst_ip, ttl=1) /
                  UDP(sport=port, dport=dport or port) / Raw(payload))


def parse_dreq(frame):
    """(seq, source port identity) of a Delay_Req the board sent, checked field by field"""
    e = Ether(frame)
    assert e.dst == PTP_MAC and e.src == B.MY_MAC, e.summary()
    ip, u = e[IP], e[UDP]
    assert ip.dst == PTP_IP and ip.src == B.MY_IP and u.sport == 319 and u.dport == 319
    p = bytes(u.payload)
    assert len(p) == 44, len(p)
    (t, ver, ln, dom, _, flags, corr, _, src, seq, ctl, li) = struct.unpack(">BBHBBHqI10sHBb", p[:34])
    assert (t & 0xF, ver & 0xF, ln, dom, flags, corr, ctl, li) == (T_DREQ, 2, 44, 0, 0, 0, 1, 127)
    assert src == MY_PORT, src.hex()
    return seq


# ---- the RMII line into the board, frames placed on exact edges ----------------------------
class Line:
    """Drives CRS_DV/RXD. A frame is placed so that its first data dibit is launched at edge E
    (driven at E*20+10 ns, sampled by the board at E+1); the 7 preamble bytes and SFD go
    before it. Returns the board's time at edge E, which must be the frame's t2."""

    def __init__(self, dut):
        self.dut = dut
        self.free = 0                  # first edge the next frame's preamble may start on
        self.lock = cocotb.triggers.Lock()     # one frame on the wire at a time
        dut.rmii_crs_dv.value = 0
        dut.rmii_rxd.value = 0

    def earliest(self, margin=4):
        return max(self.free + 32, int(now_ns() // CLK_NS) + 32 + margin)

    async def send(self, frame_fcs, pick=None):
        """frame_fcs, or pick: a function given the earliest free edge that returns (edge,
        frame) (a Sync, whose t1 depends on the edge it goes out on)"""
        async with self.lock:
            if pick is not None:
                e, frame_fcs = pick(self.earliest(margin=8))
            else:
                e = self.earliest()
            return await self._drive(frame_fcs, e)

    async def _drive(self, frame_fcs, e):
        dut = self.dut
        assert e >= self.earliest(margin=1), (e, self.earliest())
        dib = list(B.dibits(bytes([0x55] * 7 + [0xD5]) + frame_fcs))
        await Timer((e - 32) * CLK_NS + 10 - now_ns(), "ns")
        stamp = None
        for k, d in enumerate(dib):
            dut.rmii_crs_dv.value = 1
            dut.rmii_rxd.value = d
            if k == 32:
                stamp = board_time(dut)        # during [E, E+1): the time at edge E
            await Timer(CLK_NS, "ns")
        dut.rmii_crs_dv.value = 0
        dut.rmii_rxd.value = 0
        self.free = e + len(dib) - 32 + 48     # + the inter-packet gap
        return stamp


class TxMon:
    """Collects the board's frames without touching every clock: waits for TX_EN to rise
    (the edge X that launched the first preamble dibit), reads the board's time at X + 32 (the
    first data dibit's launch: t3), then gathers the dibits."""

    def __init__(self, dut):
        self.dut = dut
        self.q = Queue()
        cocotb.start_soon(self._run())

    async def _run(self):
        dut = self.dut
        while True:
            await RisingEdge(dut.rmii_tx_en)
            x = round(now_ns() / CLK_NS)
            dbs = []
            stamp = None
            k = 0
            while True:
                await FallingEdge(dut.clk)
                if not int(dut.rmii_tx_en.value):
                    break
                dbs.append(int(dut.rmii_txd.value))
                if k == 32:
                    stamp = board_time(dut)   # value held during [X+32, X+33)
                k += 1
            b = bytes(sum(dbs[i + j] << (2 * j) for j in range(4)) for i in range(0, len(dbs), 4))
            assert b[:8] == bytes([0x55] * 7 + [0xD5]), b[:8].hex()
            frame, crc = b[8:-4], b[-4:]
            assert B.fcs(frame) == crc
            self.q.put_nowait((frame, x + 32, stamp))


# ---- the master ----------------------------------------------------------------------------
class PtpMaster:
    """ptp4l as master, two-step by default, sending Sync + Follow_Up every interval and
    answering every Delay_Req; with the faults the robustness tests ask for. It also runs the
    bit-exact model of the board's servo on the same timestamps and checks it against the RTL
    before each Sync."""

    def __init__(self, dut, rng, ppm=40.0, temp_ppm=1.0, temp_period_s=60.0, walk_ppb=2.0,
                 delay_ns=600.0, jitter_ns=40.0, g_ns=8, start_ns=1_766_000_000 * BILLION + 7,
                 one_step=False, tc_ns=0.0):
        self.dut, self.rng = dut, rng
        # a transparent clock on the path: each message waits up to tc_ns in it, and the wait
        # (in ns * 2^16, so with a part below 1 ns) goes in the correctionField
        self.tc_ns = tc_ns
        self.clock = Master(rng, ppm, temp_ppm, temp_period_s, walk_ppb, start_ns, g_ns)
        self.delay, self.jitter, self.one_step = delay_ns, jitter_ns, one_step
        self.line = Line(dut)
        self.mon = TxMon(dut)
        self.model = Servo(**G, MAX_RATE=42_949_673)
        self.seq = 0
        self.tx = Queue()              # frames to send asap, in order
        self.dreq_ok = False           # the model would accept the answer to the next Delay_Req
        self.drop_fu = set()           # Sync seqs whose Follow_Up is lost
        self.drop_dresp = set()        # Delay_Req seqs whose answer is lost
        self.fu_bad_seq = set()        # Sync seqs whose Follow_Up carries a wrong seq
        self.errs = []                 # (s since this test began, board - master in ns, servo state)
        self.t0 = now_ns()             # tests share one simulation: times count from here
        self.other = []                # non-PTP frames the board sent
        self.stamp_checks = 0
        self.checks = 0
        self.extra_t1_ns = 0           # a jump in the master's time (master_jump test)
        self.src = MASTER_ID           # the master's port identity
        self.exchanges = 0
        cocotb.start_soon(self._tx())
        cocotb.start_soon(self._rx())

    def mtime(self, t_ns):
        return self.clock.time(t_ns) + self.extra_t1_ns

    def mstamp(self, t_ns):
        m = self.mtime(t_ns)
        return from_ns(m - m % self.clock.g)

    def jit(self):
        return self.rng.uniform(0, self.jitter)

    async def _tx(self):
        while True:
            frame = await self.tx.get()
            await self.line.send(frame)

    async def _rx(self):
        while True:
            frame, edge, t3 = await self.mon.q.get()
            e = Ether(frame)
            if UDP in e and e[UDP].dport == 319 and e[IP].dst == PTP_IP:
                seq = parse_dreq(frame)
                # the board's own stamp of this frame must be its time at the launch edge
                await ClockCycles(self.dut.clk, 3)
                rtl_t3 = self.rtl_t3()
                if rtl_t3 is not None:
                    assert rtl_t3 == t3, f"t3 {rtl_t3} != time at launch {t3}"
                    self.stamp_checks += 1
                res = self.rng.uniform(0, self.tc_ns)
                dr_corr = int(res * 65536)
                t4 = self.mstamp(edge * CLK_NS + self.delay + self.jit() + res)
                ok = self.dreq_ok
                self.dreq_ok = False
                if seq in self.drop_dresp:
                    continue
                await Timer(20, "us")
                self.tx.put_nowait(ptp_frame(ptp_msg(T_DRESP, seq, ts_bytes(t4) + MY_PORT, src=self.src,
                                                     corr=dr_corr), False))
                if ok:
                    self.model.delay_resp(t3, t4, corr=corr_ns(dr_corr))
            else:
                self.other.append(frame)

    def rtl_t3(self):
        p = self.dut.u.u_ptp
        if int(p.dq_out.value) and int(p.dq_t3v.value):
            v = int(p.dq_t3.value)
            return (v >> 32, v & 0xFFFFFFFF)
        return None

    async def sync_once(self, domain=0, model=True):
        """one Sync (+ Follow_Up) leaving the master now-ish; returns (t1, t2)"""
        src = self.src
        self.seq = (self.seq + 1) & 0xFFFF
        seq = self.seq
        got = {}

        def pick(edge):
            # it lands on `edge`: it reached the PHY up to a clock before, after the path delay
            res = self.rng.uniform(0, self.tc_ns)
            depart = edge * CLK_NS - self.rng.random() * CLK_NS - self.delay - self.jit() - res
            got["t1"] = t1 = self.mstamp(depart)
            # a two-step transparent clock may put the wait in the Sync or the Follow_Up:
            # split it, so the slave has to add both
            q = int(res * 65536)
            got["cs"], got["cf"] = (q, 0) if self.one_step else (q // 3, q - q // 3)
            body = ts_bytes(t1 if self.one_step else (t1[0], 0))
            return edge, ptp_frame(ptp_msg(T_SYNC, seq, body, src=src, domain=domain,
                                           two_step=not self.one_step, corr=got["cs"]), True)
        t2 = await self.line.send(None, pick=pick)
        t1 = got["t1"]
        await ClockCycles(self.dut.clk, 300)            # delivered to the slave by then
        if self.one_step or seq not in self.drop_fu:
            v = int(self.dut.u.u_ptp.s_t2.value)
            assert (v >> 32, v & 0xFFFFFFFF) == t2, f"t2 {(v >> 32, v & 0xFFFFFFFF)} != time at launch {t2}"
            self.stamp_checks += 1
        if not self.one_step and seq not in self.drop_fu:
            fseq = seq ^ 0x5A if seq in self.fu_bad_seq else seq
            await self.line.send(ptp_frame(ptp_msg(T_FU, fseq, ts_bytes(t1), src=src, domain=domain,
                                                   corr=got["cf"]), False))
        accepted = model and (self.one_step or (seq not in self.drop_fu and seq not in self.fu_bad_seq))
        if accepted:
            res = self.model.sync(t1, t2, corr=corr_ns(got["cs"]) + corr_ns(got["cf"]), seq=seq)
            self.dreq_ok = res is None
        return t1, t2

    def check_rtl(self):
        d, m = self.dut, self.model
        got = dict(servo=int(d.u.servo.value), offset=d.u.offset.value.signed_integer,
                   mpd=d.u.mpd.value.signed_integer, rate=d.u.rate.value.signed_integer,
                   n_sync=int(d.u.n_sync.value), n_dresp=int(d.u.n_dresp.value),
                   n_step=int(d.u.n_step.value))
        want = dict(servo=m.servo, offset=m.offset, mpd=m.mpd, rate=m.rate, n_sync=m.n_sync,
                    n_dresp=m.n_dresp, n_step=m.n_step)
        assert got == want, f"RTL {got}\nmodel {want}"
        self.checks += 1

    async def run(self, n_syncs, sample_per_sync=2):
        for _ in range(n_syncs):
            start = now_ns()
            await self.sync_once()
            # true error at random edges until the next Sync
            for _ in range(sample_per_sync):
                await Timer(int(self.rng.uniform(0.3, 0.45) * INTERVAL * 1e9 / sample_per_sync), "ns")
                await RisingEdge(self.dut.clk)
                await Timer(1, "ns")
                n = round(now_ns() / CLK_NS)
                bt = board_time(self.dut)
                err = bt[0] * BILLION + bt[1] - self.mtime(n * CLK_NS)
                self.errs.append(((n * CLK_NS - self.t0) / 1e9, err, int(self.dut.u.servo.value)))
            await Timer(max(1, int(start + INTERVAL * 1e9 - now_ns() - 50_000)), "ns")
            self.check_rtl()
            self.exchanges += 1


async def setup(dut, **kw):
    # the clock runs in ptp_tb.sv (rising at 0, 20, 40 ns ...)
    dut.my_mac.value = B.mac_int(B.MY_MAC)
    dut.my_ip.value = B.ip_int(B.MY_IP)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    cocotb.start_soon(fcov.ptp_sampler(dut.u))
    return PtpMaster(dut, random.Random(SEED), **kw)


def summary(dut, m, after_s):
    if os.environ.get("PTP_DUMP"):
        for x in m.errs:
            dut._log.info(f"err {x}")
    e = [x[1] for x in m.errs if x[0] >= after_s]
    rms = math.sqrt(sum(v * v for v in e) / len(e))
    worst = max(abs(v) for v in e)
    mean = sum(e) / len(e)
    dut._log.info(f"SIMULATED true error after {after_s:.2f} s: mean {mean:.1f} ns, rms {rms:.1f} ns, "
                  f"worst {worst} ns over {len(e)} samples; path delay {m.model.mpd} ns, "
                  f"rate {m.model.rate / 85.9:.0f} ppb; {m.checks} bit-exact checks, "
                  f"{m.stamp_checks} t3 checks")
    return mean, rms, worst


# =============================================================================================
@cocotb.test()
async def test_ptp_stamps(dut):
    """Board and master clocks equal (no offset, no jitter, 1 ns master stamps): every t2 and
    t3 is the board's time at the launch edge, and once locked the true error is a few ns,
    all of it the 20 ns receive granularity."""
    m = await setup(dut, ppm=0.0, temp_ppm=0.0, walk_ppb=0.0, jitter_ns=0.0, g_ns=1)
    await m.run(N(1.3))
    assert int(dut.u.servo.value) == 3
    assert m.stamp_checks >= N(1.3)
    mean, rms, worst = summary(dut, m, 0.9)
    assert worst <= 25, worst


@cocotb.test()
async def test_ptp_lock(dut):
    """The main run: +40 ppm, a temperature swing, a random walk, 600 ns path with 0..40 ns
    jitter each way, 8 ns master stamps. The board jumps to the master's time, measures the
    frequency, locks, and holds (true error checked); the RTL matches the model throughout."""
    m = await setup(dut)
    await m.run(N(2.5))
    assert int(dut.u.servo.value) == 3 and int(dut.u.have_master.value) == 1
    assert int(dut.u.n_step.value) in (1, 2)
    mean, rms, worst = summary(dut, m, 1.0)
    assert rms < 100 and worst < 150, (rms, worst)
    assert m.stamp_checks >= N(2.5)


@cocotb.test()
async def test_ptp_negative_ppm(dut):
    """The board's crystal fast instead (-90 ppm seen from the board), master starting just
    under a second boundary: the coarse step has to borrow a second"""
    m = await setup(dut, ppm=-90.0, start_ns=1_766_000_000 * BILLION + 999_990_000)
    await m.run(N(1.6))
    assert int(dut.u.servo.value) == 3
    mean, rms, worst = summary(dut, m, 1.0)
    assert rms < 100 and worst < 150, (rms, worst)


@cocotb.test()
async def test_ptp_one_step(dut):
    """A one-step master (t1 in the Sync, no Follow_Up)"""
    m = await setup(dut, one_step=True)
    await m.run(N(1.4))
    assert int(dut.u.servo.value) == 3
    mean, rms, worst = summary(dut, m, 1.0)
    assert rms < 100 and worst < 150, (rms, worst)


@cocotb.test()
async def test_ptp_faults(dut):
    """Lost Follow_Ups and Delay_Resps, Follow_Ups with the wrong seq, a Sync from another
    domain and another master, a Delay_Resp for another port, a non-PTP datagram and a too
    short one on 319: all ignored, the servo agrees with the model throughout and stays
    locked. Then the master goes quiet past MASTER_TIMEOUT and a second master is taken."""
    m = await setup(dut)
    await m.run(N(0.8))
    assert int(dut.u.servo.value) == 3
    m.drop_fu |= {m.seq + 2, m.seq + 5}
    m.fu_bad_seq |= {m.seq + 3}
    await m.run(6)
    # Delay_Resp lost: the board waits DREQ_TIMEOUT before asking again
    nreq = int(dut.u.n_dreq.value)
    m.drop_dresp.add(nreq + 1)
    await m.run(int(DREQ_TIMEOUT * CLK_NS / 1e9 / INTERVAL) + 3)
    assert int(dut.u.n_dreq.value) >= nreq + 2
    # strangers
    stranger = bytes.fromhex("0011223344556677") + b"\x00\x01"
    await m.line.send(ptp_frame(ptp_msg(T_SYNC, 7, bytes(10), domain=3), True))
    await m.line.send(ptp_frame(ptp_msg(T_SYNC, 8, bytes(10), src=stranger), True))
    await m.line.send(ptp_frame(ptp_msg(T_FU, m.seq, bytes(10), src=stranger), False))
    await m.line.send(ptp_frame(ptp_msg(T_DRESP, int(dut.u.n_dreq.value), bytes(10) + stranger), False))
    await m.line.send(ptp_frame(ptp_msg(T_ANNOUNCE, 1, bytes(30)), False))
    await m.line.send(ptp_frame(ptp_msg(T_SYNC, 9, bytes(10), version=1), True))
    await m.line.send(ptp_frame(b"\x00" * 20, True))
    await m.run(6)
    assert int(dut.u.servo.value) == 3
    # the master stops; past the timeout another one (same time base, its own identity) is
    # followed, and the servo carries on with it
    assert int(dut.u.have_master.value) == 1
    await Timer(int((MASTER_TIMEOUT + 1000) * CLK_NS), "ns")
    assert int(dut.u.have_master.value) == 0
    m.src = stranger
    await m.run(8)
    assert int(dut.u.have_master.value) == 1 and int(dut.u.servo.value) == 3
    assert int(dut.u.u_ptp.m_id.value) == int.from_bytes(stranger, "big")


@cocotb.test()
async def test_ptp_wait2_loss_and_correction(dut):
    """Through a transparent clock (up to 5 us in it each way, put in correctionField with a
    part below 1 ns, split over Sync and Follow_Up), and the Follow_Up that would end the
    frequency measurement (WAIT2) is lost: the servo must not take the two intervals for
    one, so it starts the baseline again from the next Sync. Bit-exact with the model,
    locks, and holds as well as with no transparent clock."""
    m = await setup(dut, tc_ns=5000.0)
    for _ in range(N(1.0)):
        await m.run(1)
        if int(dut.u.servo.value) == 2:
            break
    assert int(dut.u.servo.value) == 2
    s0 = int(dut.u.u_ptp.o1_seq.value)
    assert s0 == m.seq
    m.drop_fu.add((s0 + G["FEST"]) & 0xFFFF)
    await m.run(G["FEST"] + 1)
    assert int(dut.u.servo.value) == 2
    assert int(dut.u.u_ptp.o1_seq.value) == (s0 + G["FEST"] + 1) & 0xFFFF
    await m.run(N(1.2))
    assert int(dut.u.servo.value) == 3
    lock_s = next(x[0] for x in m.errs if x[2] == 3)
    mean, rms, worst = summary(dut, m, lock_s + 0.3)
    assert rms < 100 and worst < 150, (rms, worst)


@cocotb.test()
async def test_ptp_master_jump(dut):
    """The master's time jumps: by 3 ms (over RELOCK_NS: the servo measures again and steps)
    and by 100 s (far: a coarse step). Both recover to lock, bit-exact with the model."""
    m = await setup(dut)
    await m.run(N(0.8))
    assert int(dut.u.servo.value) == 3
    steps = int(dut.u.n_step.value)
    m.extra_t1_ns += 3_000_000
    await m.run(N(0.7))
    assert int(dut.u.servo.value) == 3 and int(dut.u.n_step.value) == steps + 1
    m.extra_t1_ns += 100 * BILLION
    await m.run(N(0.8))
    assert int(dut.u.servo.value) == 3 and int(dut.u.n_step.value) >= steps + 2


@cocotb.test()
async def test_ptp_status_and_echo(dut):
    """While locked: the status port answers with the servo's numbers, the echo app still
    echoes on port 7 and ping still works, all mixed in with the PTP traffic"""
    m = await setup(dut)
    m.tx.put_nowait(B.wire(B.arp_reply_to_board()))     # the board learns the PC's MAC
    await m.run(N(0.8))
    rng = random.Random(SEED + 9)
    for k in range(6):
        await m.sync_once()
        pay = B.rand_payload(rng, rng.randint(1, 300))
        # spaced out: two RX buffers, and a burst behind a long echo is dropped by design
        for f in (B.udp(pay, dport=7, sport=4000 + k), B.udp(b"?", dport=1588, sport=5555),
                  B.ping(b"hi" * k, seq=k)):
            m.tx.put_nowait(B.wire(f))
            await Timer(40, "us")
        await Timer(int(INTERVAL * 1e9 * 0.8), "ns")
        m.check_rtl()
    seen = {"echo": 0, "stat": 0, "ping": 0}
    for f in m.other:
        e = Ether(f)
        if UDP in e and e[UDP].sport == 7:
            seen["echo"] += 1
        elif UDP in e and e[UDP].sport == 1588:
            p = bytes(e[UDP].payload)
            assert len(p) == 48 and p[0] == 1
            servo, flags = p[1], p[2]
            off, mpd, rate = struct.unpack(">iii", p[4:16])
            assert servo == 3 and flags == 3
            assert abs(off) < 2000 and 500 < mpd < 800, (off, mpd)
            assert p[24:34] == MASTER_ID
            seen["stat"] += 1
        elif ICMP in e and e[ICMP].type == 0:
            seen["ping"] += 1
    assert seen == {"echo": 6, "stat": 6, "ping": 6}, seen
    assert int(dut.u.servo.value) == 3


@cocotb.test()
async def test_ptp_multicast_filter(dut):
    """Only UDP to 224.0.1.129 at its own MAC gets in: another group, the right group at the
    wrong MAC, and a ping to the group are all dropped; PTP sent unicast to the board works"""
    m = await setup(dut, ppm=0.0, temp_ppm=0.0, walk_ppb=0.0)
    drop0 = B.stats(dut.u)["rx_drop"]
    await m.line.send(ptp_frame(ptp_msg(T_SYNC, 1, bytes(10)), True, dst_ip="224.0.1.130",
                                dst_mac="01:00:5e:00:01:82"))
    await m.line.send(ptp_frame(ptp_msg(T_SYNC, 1, bytes(10)), True, dst_mac="01:00:5e:00:01:82"))
    await m.line.send(B.wire(Ether(dst=PTP_MAC, src=B.PC_MAC) / IP(src=B.PC_IP, dst=PTP_IP) /
                             ICMP(type=8) / Raw(b"abc")))
    await ClockCycles(dut.clk, 3000)
    assert B.stats(dut.u)["rx_drop"] - drop0 == 3
    assert int(dut.u.n_sync.value) == 0 and int(dut.u.have_master.value) == 0
    # unicast PTP (a hybrid-mode master): Sync + Follow_Up straight to the board
    t1 = (1_766_000_000, 5)
    await m.line.send(ptp_frame(ptp_msg(T_SYNC, 2, bytes(10)), True, dst_mac=B.MY_MAC, dst_ip=B.MY_IP))
    await m.line.send(ptp_frame(ptp_msg(T_FU, 2, ts_bytes(t1)), False, dst_mac=B.MY_MAC, dst_ip=B.MY_IP))
    await ClockCycles(dut.clk, 3000)
    assert int(dut.u.n_sync.value) == 1 and int(dut.u.n_step.value) == 1
    assert int(dut.u.time_sec.value) == t1[0]


@cocotb.test()
async def test_ptp_out_of_range(dut):
    """A master 700 ppm away, past the 500 ppm the servo may correct: the rate sits at its
    clamp and the offset runs away until the servo starts over, then the other way round.
    Nothing breaks, and the RTL still matches the model at every Sync."""
    m = await setup(dut, ppm=700.0, temp_ppm=0.0, walk_ppb=0.0)
    await m.run(N(0.8))
    assert dut.u.rate.value.signed_integer == 42_949_673
    m.clock.ppm = -700.0
    m.clock.ys = m.clock.ys[:1]          # from the next whole second of the master's model on
    m.clock.f = m.clock.f[:2]
    await m.run(N(1.2))
    assert dut.u.rate.value.signed_integer == -42_949_673

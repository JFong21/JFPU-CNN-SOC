"""RMII bus functional models and packet helpers for the netstack cocotb tests.

PhyDriver plays the LAN8720 PHY's receive side: it turns a frame into dibits on CRS_DV/RXD,
one per 50 MHz clock, the way the PHY does (optional 00 lead-in, preamble, SFD, CRS_DV
toggling at the end). PhyMonitor plays the PHY's transmit side: it collects the dibits the
DUT drives on TX_EN/TXD, checks the preamble, the FCS, the minimum size and the gap, and
queues the frames (FCS stripped) for the test.

Packets are built and checked with scapy, which knows nothing about this RTL: if scapy
agrees byte for byte with what the DUT sent, the checksums and fields are right.
"""
import random
import zlib

import cocotb
from cocotb.queue import Queue
from cocotb.triggers import FallingEdge, First, Timer

from scapy.layers.l2 import ARP, Ether
from scapy.layers.inet import ICMP, IP, UDP
from scapy.packet import Raw

MY_MAC = "02:4a:46:50:00:0a"
MY_IP = "192.168.7.10"
PC_MAC = "a4:bb:6d:12:34:56"
PC_IP = "192.168.7.1"
BCAST = "ff:ff:ff:ff:ff:ff"


def mac_int(mac):
    return int(mac.replace(":", ""), 16)


def ip_int(ip):
    a = [int(x) for x in ip.split(".")]
    return (a[0] << 24) | (a[1] << 16) | (a[2] << 8) | a[3]


def fcs(frame: bytes) -> bytes:
    """The Ethernet FCS: CRC-32 of the frame, sent least significant byte first."""
    return (zlib.crc32(frame) & 0xFFFFFFFF).to_bytes(4, "little")


def pad60(b: bytes) -> bytes:
    return b + bytes(max(0, 60 - len(b)))


def wire(pkt) -> bytes:
    """frame bytes as a host sends them: padded to 60, FCS appended"""
    b = pad60(bytes(pkt))
    return b + fcs(b)


def dibits(data: bytes):
    for byte in data:
        for k in range(4):
            yield (byte >> (2 * k)) & 3


class PhyDriver:
    def __init__(self, dut, clk=None, crs_dv=None, rxd=None):
        self.clk = clk or dut.clk
        self.crs_dv = crs_dv or dut.rmii_crs_dv
        self.rxd = rxd or dut.rmii_rxd
        self.crs_dv.value = 0
        self.rxd.value = 0
        self.lock = cocotb.triggers.Lock()

    async def send(self, frame_with_fcs: bytes, lead00=0, pre_bytes=7, toggle_end=0, gap=48,
                   sfd=0xD5):
        """frame_with_fcs: destination MAC .. FCS. toggle_end: dibits at the end over which
        CRS_DV toggles (low on the first dibit of each nibble). gap: idle clocks after."""
        async with self.lock:
            body = list(dibits(frame_with_fcs))
            seq = [(1, 0)] * lead00
            seq += [(1, d) for d in dibits(bytes([0x55] * pre_bytes + [sfd]))]
            nb = len(body)
            for k, d in enumerate(body):
                dv = 1
                if toggle_end and k >= nb - toggle_end and k % 2 == 0:
                    dv = 0
                seq.append((dv, d))
            for dv, d in seq:
                await FallingEdge(self.clk)
                self.crs_dv.value = dv
                self.rxd.value = d
            await FallingEdge(self.clk)
            self.crs_dv.value = 0
            self.rxd.value = 0
            for _ in range(gap):
                await FallingEdge(self.clk)


class PhyMonitor:
    """Collects transmitted frames. Each queue entry is the frame without preamble and FCS
    (padding kept). Protocol errors raise in the monitor and fail the test."""

    def __init__(self, dut, min_gap=48, clk=None, tx_en=None, txd=None):
        self.clk = clk or dut.clk
        self.tx_en = tx_en or dut.rmii_tx_en
        self.txd = txd or dut.rmii_txd
        self.q = Queue()
        self.min_gap = min_gap
        self.frames = 0
        self.errors = []
        self._task = cocotb.start_soon(self._run())

    async def _run(self):
        cur = None
        idle = 10 ** 9
        while True:
            await FallingEdge(self.clk)
            en = int(self.tx_en.value)
            d = int(self.txd.value)
            if en:
                if cur is None:
                    if idle < self.min_gap:
                        self.errors.append(f"inter-packet gap {idle} clocks < {self.min_gap}")
                    cur = []
                cur.append(d)
                idle = 0
            else:
                if cur is not None:
                    self._frame(cur)
                    cur = None
                idle += 1

    def _frame(self, dbs):
        if len(dbs) % 4:
            self.errors.append(f"frame of {len(dbs)} dibits, not whole bytes")
            return
        b = bytes(sum(dbs[i + k] << (2 * k) for k in range(4)) for i in range(0, len(dbs), 4))
        if b[:8] != bytes([0x55] * 7 + [0xD5]):
            self.errors.append(f"bad preamble/SFD {b[:8].hex()}")
            return
        frame, crc = b[8:-4], b[-4:]
        if len(frame) < 60:
            self.errors.append(f"runt frame: {len(frame)} bytes before the FCS")
        if fcs(frame) != crc:
            self.errors.append(f"bad FCS {crc.hex()} (want {fcs(frame).hex()})")
        self.frames += 1
        self.q.put_nowait(frame)

    async def get(self, timeout_us=500):
        """the next frame, or None after timeout_us of simulated time"""
        if not self.q.empty():
            return self.q.get_nowait()
        getter = cocotb.start_soon(self.q.get())
        t = Timer(timeout_us, "us")
        res = await First(getter, t)
        if res is t:
            getter.kill()
            return None
        return getter.result()

    def check(self):
        assert not self.errors, self.errors


# ---- requests a PC would send ------------------------------------------------------------
def arp_request(target_ip=MY_IP, src_mac=PC_MAC, src_ip=PC_IP, dst=BCAST):
    return Ether(dst=dst, src=src_mac) / ARP(op=1, hwsrc=src_mac, psrc=src_ip,
                                             hwdst="00:00:00:00:00:00", pdst=target_ip)


def arp_reply_to_board(src_mac=PC_MAC, src_ip=PC_IP):
    return Ether(dst=MY_MAC, src=src_mac) / ARP(op=2, hwsrc=src_mac, psrc=src_ip,
                                                hwdst=MY_MAC, pdst=MY_IP)


def ping(payload=b"", ident=0x1234, seq=1, src_mac=PC_MAC, src_ip=PC_IP, **ip):
    return (Ether(dst=MY_MAC, src=src_mac) / IP(src=src_ip, dst=MY_IP, **ip) /
            ICMP(type=8, id=ident, seq=seq) / Raw(payload))


def udp(payload, dport=7, sport=50000, src_mac=PC_MAC, src_ip=PC_IP, **ip):
    return (Ether(dst=MY_MAC, src=src_mac) / IP(src=src_ip, dst=MY_IP, **ip) /
            UDP(sport=sport, dport=dport) / Raw(payload))


# ---- replies the board must send, built by scapy -------------------------------------------
def want_arp_reply(to_mac=PC_MAC, to_ip=PC_IP):
    return pad60(bytes(Ether(dst=to_mac, src=MY_MAC) /
                       ARP(op=2, hwsrc=MY_MAC, psrc=MY_IP, hwdst=to_mac, pdst=to_ip)))


def want_arp_request(for_ip=PC_IP):
    return pad60(bytes(Ether(dst=BCAST, src=MY_MAC) /
                       ARP(op=1, hwsrc=MY_MAC, psrc=MY_IP, hwdst="00:00:00:00:00:00",
                           pdst=for_ip)))


def ip_id_of(frame):
    return int.from_bytes(frame[18:20], "big")


def want_ping_reply(req, ip_id):
    e, i, c = req[Ether], req[IP], req[ICMP]
    return pad60(bytes(Ether(dst=e.src, src=MY_MAC) /
                       IP(src=MY_IP, dst=i.src, ttl=64, flags="DF", id=ip_id, tos=0) /
                       ICMP(type=0, id=c.id, seq=c.seq) / Raw(bytes(c.payload))))


def want_udp(payload, dst_ip, dport, sport, ip_id, dst_mac=PC_MAC):
    return pad60(bytes(Ether(dst=dst_mac, src=MY_MAC) /
                       IP(src=MY_IP, dst=dst_ip, ttl=64, flags="DF", id=ip_id, tos=0) /
                       UDP(sport=sport, dport=dport) / Raw(payload)))


def rand_payload(rng: random.Random, n):
    return bytes(rng.getrandbits(8) for _ in range(n))


STATS = ["rx_ok", "rx_bad", "rx_drop", "arp_tx", "icmp_tx", "udp_rx", "udp_tx", "udp_drop"]


def stats(dut):
    """the packed stats_t port as a dict (first field = most significant)"""
    v = int(dut.stats.value)
    n = len(STATS)
    return {name: (v >> (16 * (n - 1 - k))) & 0xFFFF for k, name in enumerate(STATS)}


# ---- fast line models, for toplevels that make their own clock (web_tb.sv) -----------------
# PhyDriver/PhyMonitor wait for every falling edge, a Python callback each. These two use
# timers while the line is idle, so a quiet millisecond costs nothing: LineDriver drives a
# dibit every 20 ns with Timer, LineMonitor sleeps until TX_EN rises.
CLK_NS = 20


class LineDriver:
    def __init__(self, dut, crs_dv=None, rxd=None):
        self.crs_dv = crs_dv or dut.rmii_crs_dv
        self.rxd = rxd or dut.rmii_rxd
        self.crs_dv.value = 0
        self.rxd.value = 0
        self.lock = cocotb.triggers.Lock()
        self.dut = dut

    async def send(self, frame_with_fcs: bytes, gap=48):
        async with self.lock:
            # line up with the clock: change the pins half a period after a rising edge
            await FallingEdge(self.dut.clk)
            for d in dibits(bytes([0x55] * 7 + [0xD5]) + frame_with_fcs):
                self.crs_dv.value = 1
                self.rxd.value = d
                await Timer(CLK_NS, "ns")
            self.crs_dv.value = 0
            self.rxd.value = 0
            await Timer(CLK_NS * gap, "ns")


class LineMonitor(PhyMonitor):
    """PhyMonitor's checks and queue, but asleep between frames"""

    def __init__(self, dut, min_gap=48):
        self.last_end = None
        super().__init__(dut, min_gap)

    async def _run(self):
        from cocotb.triggers import RisingEdge
        from cocotb.utils import get_sim_time
        while True:
            await RisingEdge(self.tx_en)
            t0 = get_sim_time("ns")
            # idle clocks = falling edges with TX_EN low: from the first one (last_end) to the
            # one before this rising edge
            idle = round((t0 - self.last_end) / CLK_NS + 0.5) if self.last_end is not None else 10 ** 9
            if idle < self.min_gap:
                self.errors.append(f"inter-packet gap {idle} clocks < {self.min_gap}")
            dbs = []
            while True:
                await FallingEdge(self.clk)
                if not int(self.tx_en.value):
                    break
                dbs.append(int(self.txd.value))
            self.last_end = get_sim_time("ns")
            self._frame(dbs)

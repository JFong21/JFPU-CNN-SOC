"""Reference model of the hardware network threat detector (ids/rtl/ids_engine.sv): the spec the
RTL must match alert for alert and counter for counter.

What the board does, in the order the model does it:
  * every Ethernet frame on the wire with a good FCS that isn't addressed to the board's own MAC
    is "sniffed" (the board is a passive sensor on a mirror port; PC tools send recorded or
    synthetic traffic with tcpreplay or scapy);
  * Ethernet (one optional 802.1Q tag) -> IPv4 (options allowed, fragments skipped) -> TCP or UDP;
  * UDP: the payload is matched on its own; TCP: the payload continues its stream's match state,
    kept per direction in a 2^FB-entry flow table (direct mapped, 4-tuple tag): patterns split
    across segments still match. In-order data only: a retransmitted byte is skipped (the first
    copy wins), a hole resets the stream's state and raises a "gap" alert;
  * the matcher (ids_rules.py's shift-and) runs over the payload bytes; a rule that matches is
    reported once per packet, at the first byte it matches on, if its proto/port filter passes;
  * alerts (24 bytes each) go in a FIFO and out in UDP datagrams to the collector. A commit
    waits until the FIFO is empty, so every alert goes to the collector of its rule set.

Control (UDP to port 9300 on the board), all numbers big endian:
  'W' u32 addr, data...      write bytes into the shadow rule image  -> 'w' u32 addr u16 n
  'C' u32 gen [u32 ip u16 port]
                             commit: gen must be the current generation + 1 (the current one
                             again: a repeat, only answered). The shadow image becomes active at a
                             frame boundary, every flow is forgotten, alerts go to ip:port (0 or
                             missing: the sender) -> 'c' u32 generation
  'S'                        -> 's' + NSTAT x u32 counters
  anything else              -> 'e' + its first byte
Address map: [19:16] region, [15:0] offset. Region 0: B rows (row c = NPOS/8 bytes, bit p of the
row = position p accepts byte c), 1: masks I, IA, R, A, M (NPOS/8 bytes each), 2: posmap (a byte
per position: its rule slot), 3: rules (8 bytes per slot: id u16, proto u8, 0, port u16, 0 u16).
Each region is double banked: 'W' fills the shadow bank, 'C' swaps them.
Alert datagram: u16 0x4944 ('ID'), u16 count, u32 sequence, u32 alerts lost so far, then
count x 24-byte records: u8 kind (0 rule, 1 gap), u8 proto, u16 rule id, u32 sip, u32 dip,
u16 sport, u16 dport, u32 stream offset of the byte, u32 frame number (sniffed frames since reset).
"""
import struct

import ids_rules as R

PORT = 9300
NSTAT = 16
(S_FRAMES, S_RING_DROP, S_INSPECTED, S_BYTES, S_ALERTS, S_LOST, S_SKIPPED, S_FRAG, S_MALFORMED,
 S_GAPS, S_TRIMMED, S_FLOWS, S_EVICT, S_DGRAMS, S_GEN, S_BAD_FCS) = range(NSTAT)
STAT_NAMES = ("frames", "ring_drop", "inspected", "bytes", "alerts", "lost", "skipped", "frag",
              "malformed", "gaps", "trimmed", "flows", "evict", "dgrams", "gen", "bad_fcs")
K_RULE, K_GAP = 0, 1
REC = struct.Struct(">BBHIIHHII")
HDR = struct.Struct(">HHII")
MAX_REC = 32
M32 = 0xFFFFFFFF


def flow_hash(sip, dip, sport, dport, fb):
    x = sip ^ (((dip << 13) | (dip >> 19)) & M32) ^ ((sport << 16) | dport)
    x ^= x >> 16
    x ^= x >> 8
    return x & ((1 << fb) - 1)


class Matcher:
    """the shift-and engine over one active rule image (regions as the board holds them)"""

    def __init__(self, npos):
        self.npos = npos
        self.full = (1 << npos) - 1
        self.load({})

    def load(self, regions):
        nb = self.npos // 8
        b = regions.get(R.REG_B, b"")
        m = regions.get(R.REG_MASK, b"")
        self.B = [int.from_bytes(b[c * nb:(c + 1) * nb].ljust(nb, b"\0"), "little") for c in range(256)]
        mk = [int.from_bytes(m[k * nb:(k + 1) * nb].ljust(nb, b"\0"), "little") for k in range(5)]
        self.I, self.IA, self.R, self.A, self.M = mk
        A = self.A
        self.F = A & ~(A >> 1)                               # top of each optional run
        self.L = ((A & ~(A << 1)) & self.full) >> 1          # the position under each run
        self.Lseg = [(self.L >> (64 * s)) & ((1 << 64) - 1) for s in range(self.npos // 64)]
        self.posmap = list(regions.get(R.REG_POS, b"").ljust(self.npos, b"\0")[:self.npos])
        ru = regions.get(R.REG_RULE, b"").ljust(8 * R.NRULE, b"\0")
        self.rules = [struct.unpack(">HBBHH", ru[8 * i:8 * i + 8]) for i in range(R.NRULE)]

    def step(self, D, c, first):
        Bc = self.B[c]
        start = self.I | (self.IA if first else 0)
        E = ((((D << 1) & self.full) | start) & Bc) | (D & self.R & Bc)
        Df = E | self.F
        X = 0
        m64 = (1 << 64) - 1
        for s in range(self.npos // 64):
            X |= ((((Df >> (64 * s)) & m64) - self.Lseg[s]) & m64) << (64 * s)
        return E | (self.A & (~X ^ Df) & self.full)


class IDS:
    def __init__(self, npos=R.NPOS, fb=8, my_mac=b"\x02\x4a\x46\x50\x00\x0a"):
        self.npos, self.fb, self.my_mac = npos, fb, my_mac
        self.banks = [dict(), dict()]           # region -> bytearray
        for bk in self.banks:
            for reg, size in self.sizes().items():
                bk[reg] = bytearray(size)
        self.active = 0
        self.m = Matcher(npos)
        self.m.load({k: bytes(v) for k, v in self.banks[0].items()})
        self.flows = [None] * (1 << fb)
        self.st = [0] * NSTAT
        self.collector = None                   # (ip, port)
        self.alerts = []                        # every alert record queued, in order
        self.alert_dst = []                     # and the collector it goes to
        self.frame_no = 0

    def sizes(self):
        nb = self.npos // 8
        return {R.REG_B: 256 * nb, R.REG_MASK: 5 * nb, R.REG_POS: self.npos, R.REG_RULE: 8 * R.NRULE}

    # ---- control ----------------------------------------------------------------------------
    def control(self, sip, sport, pl):
        """one datagram to port 9300 -> the reply payload"""
        if not pl:
            return b"e\0"
        cmd = pl[0]
        if cmd == ord("W") and len(pl) >= 5:
            addr = struct.unpack(">I", pl[1:5])[0]
            sh = self.banks[1 - self.active]
            sizes = self.sizes()
            for k, b in enumerate(pl[5:]):
                a = (addr + k) & M32
                reg, off = (a >> 16) & 0xF, a & 0xFFFF
                if a >> 20 == 0 and reg in sizes and off < sizes[reg]:
                    sh[reg][off] = b
            return b"w" + struct.pack(">IH", addr, len(pl) - 5)
        if cmd == ord("C") and len(pl) >= 5:
            want = struct.unpack(">I", pl[1:5])[0]
            gen = self.st[S_GEN] & M32
            if want == gen:                   # a repeat (the reply was lost): change nothing
                return b"c" + struct.pack(">I", gen)
            if want != (gen + 1) & M32:
                return b"eC"
            ip, port = (struct.unpack(">IH", pl[5:11]) if len(pl) >= 11 else (0, 0))
            self.collector = (sip, sport) if ip == 0 else (ip, port)
            self.active ^= 1
            self.m.load({k: bytes(v) for k, v in self.banks[self.active].items()})
            self.flows = [None] * (1 << self.fb)
            self.st[S_GEN] += 1
            return b"c" + struct.pack(">I", self.st[S_GEN] & M32)
        if cmd == ord("S"):
            return b"s" + b"".join(struct.pack(">I", v & M32) for v in self.st)
        return b"e" + bytes([cmd])

    def load_image(self, img, sip=0xC0A80701, sport=40000):
        for addr, data in img.writes():
            self.control(sip, sport, b"W" + struct.pack(">I", addr) + data)
        return self.control(sip, sport, b"C" + struct.pack(">I", (self.st[S_GEN] + 1) & M32))

    # ---- the sniffer --------------------------------------------------------------------------
    def alert(self, kind, proto, rid, tup, off):
        sip, dip, sport, dport = tup
        if self.collector is None:
            self.st[S_LOST] += 1
            return
        self.st[S_ALERTS] += 1
        self.alert_dst.append(self.collector)
        self.alerts.append((kind, proto, rid, sip, dip, sport, dport, off & M32, self.fn & M32))

    def frame(self, f):
        """one frame as it is on the wire, without the FCS (good FCS assumed)"""
        if f[0:6] == self.my_mac:
            return
        self.fn = self.frame_no
        self.frame_no += 1
        self.st[S_FRAMES] += 1
        n = len(f)
        if n < 60:
            f = f + bytes(60 - n)       # the padding is on the wire
            n = 60
        et, o = f[12] << 8 | f[13], 14
        if et == 0x8100:
            et, o = f[16] << 8 | f[17], 18
        if et != 0x0800:
            self.st[S_SKIPPED] += 1
            return
        ver, ihl = f[o] >> 4, f[o] & 15
        tot = f[o + 2] << 8 | f[o + 3]
        frag = (f[o + 6] << 8 | f[o + 7]) & 0x3FFF
        proto = f[o + 9]
        sip, dip = struct.unpack(">II", f[o + 12:o + 20])
        l4 = o + 4 * ihl
        if ver != 4 or ihl < 5 or tot < 4 * ihl or o + tot > n:
            self.st[S_MALFORMED] += 1
            return
        if proto not in (6, 17):
            self.st[S_SKIPPED] += 1
            return
        if frag:
            self.st[S_FRAG] += 1
            return
        end = o + tot
        if proto == 17:
            if tot < 4 * ihl + 8:
                self.st[S_MALFORMED] += 1
                return
            sport, dport = struct.unpack(">HH", f[l4:l4 + 4])
            self.st[S_INSPECTED] += 1
            self.scan((sip, dip, sport, dport), 17, f[l4 + 8:end], 0, 0, True)
            return
        if tot < 4 * ihl + 20:
            self.st[S_MALFORMED] += 1
            return
        sport, dport, seq = struct.unpack(">HHI", f[l4:l4 + 8])
        doff, flags = f[l4 + 12] >> 4, f[l4 + 13]
        pay = l4 + 4 * doff
        if doff < 5 or pay > end:
            self.st[S_MALFORMED] += 1
            return
        self.st[S_INSPECTED] += 1
        self.tcp((sip, dip, sport, dport), seq, flags, f[pay:end])

    def tcp(self, tup, seq, flags, data):
        syn, fin, rst = flags & 2, flags & 1, flags & 4
        h = flow_hash(*tup, self.fb)
        e = self.flows[h]
        hit = e is not None and e["key"] == tup
        if syn or not hit:
            if e is not None and not hit:
                self.st[S_EVICT] += 1
            self.st[S_FLOWS] += 1
            s1 = (seq + (1 if syn else 0)) & M32
            e = {"key": tup, "nxt": s1, "base": s1, "anch": bool(syn), "D": 0}
            self.flows[h] = e
        s0 = (seq + (1 if syn else 0)) & M32
        n = len(data)
        if n:
            delta = (s0 - e["nxt"]) & M32
            skip = 0
            if delta and delta < 0x80000000:          # a hole: what was in it is lost
                self.st[S_GAPS] += 1
                self.alert(K_GAP, 6, 0, tup, s0 - e["base"])
                e["D"] = 0
                e["nxt"] = s0
            elif delta:                               # already seen: skip it
                skip = min((-delta) & M32, n)
                self.st[S_TRIMMED] += skip
            if skip < n:
                e["D"] = self.scan(tup, 6, data[skip:], (s0 + skip - e["base"]) & M32, e["D"], e["anch"])
                e["nxt"] = (s0 + n) & M32
        if fin or rst:
            self.flows[h] = None

    def scan(self, tup, proto, data, off, D, anch):
        m = self.m
        done, reported = 0, set()
        for k, c in enumerate(data):
            o = (off + k) & M32
            D = m.step(D, c, anch and o == 0)
            hv = D & m.M & ~done
            done |= hv
            while hv:
                p = (hv & -hv).bit_length() - 1
                hv &= hv - 1
                r = m.posmap[p]
                rid, rproto, _, rport, _ = m.rules[r]
                if r in reported or (rproto and rproto != proto) or (rport and rport not in tup[2:]):
                    continue
                reported.add(r)
                self.alert(K_RULE, proto, rid, tup, o)
        self.st[S_BYTES] += len(data)
        return D

    # ---- the alert datagrams ----------------------------------------------------------------------
    @staticmethod
    def parse_alerts(pl):
        magic, n, seq, lost = HDR.unpack(pl[:HDR.size])
        assert magic == 0x4944 and len(pl) == HDR.size + REC.size * n, (magic, n, len(pl))
        return seq, lost, [REC.unpack(pl[HDR.size + REC.size * k:HDR.size + REC.size * (k + 1)]) for k in range(n)]


if __name__ == "__main__":
    import selftest
    selftest.main()

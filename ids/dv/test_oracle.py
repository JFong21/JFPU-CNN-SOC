"""Independent checks of the hardware threat detector against established software matchers, on
the same synthetic traffic the RTL sees (dv/tb/ids_tb.sv, as in test_ids.py):

  test_hyperscan_*  Intel's Hyperscan (pip hyperscan), the regex engine inside Suricata and many
                    IDSs, on TCP streams put back together by a separate, simple
                    reassembler written here (not the model's code): expected alerts = for every
                    packet, each rule's first match end in the bytes new in that packet. The RTL's
                    alerts must be exactly these (kind, rule, addresses, offset, frame).
  test_suricata     Suricata 7 (apt suricata) reading a pcap of the traffic with the rules turned
                    into Suricata rules (pcre, both directions): the set of (rule, flow direction)
                    that alert at least once must be the RTL's. Suricata reassembles TCP its own
                    way and decides itself when to inspect, so only "did it fire on this flow" is
                    comparable; the traffic is clean (no holes or rewritten retransmits).
"""
import json
import os
import random
import shutil
import struct
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import test_ids as TI     # noqa: E402
from test_ids import M, R, T     # noqa: E402

hyperscan = pytest.importorskip("hyperscan")


def hs_db(rules, unanchored_only=False):
    db = hyperscan.Database(mode=hyperscan.HS_MODE_BLOCK)
    sel = [r for r in rules if not (unanchored_only and r.regex.startswith("^"))]
    if not sel:
        return None
    db.compile(expressions=[r.regex.encode() for r in sel], ids=[r.idx for r in sel],
               flags=[hyperscan.HS_FLAG_DOTALL | (hyperscan.HS_FLAG_CASELESS if "i" in r.flags else 0) for r in sel])
    return db


class Oracle:
    """frames -> expected alerts, with Hyperscan and a reassembler of its own"""

    def __init__(self, rules, my_mac=b"\x02\x4a\x46\x50\x00\x0a"):
        self.rules = rules
        self.db_all = hs_db(rules)
        self.db_unanch = hs_db(rules, True)
        self.flows = {}
        self.alerts = []
        self.fno = 0
        self.my_mac = my_mac

    def filt(self, idx, proto, sport, dport):
        r = self.rules[idx]
        return (r.proto in (0, proto)) and (r.port in (0, sport, dport))

    def emit(self, hits, tup, proto, base_off):
        first = {}
        for idx, end in hits:
            if self.filt(idx, proto, tup[2], tup[3]) and (idx not in first or end < first[idx]):
                first[idx] = end
        for idx, end in first.items():
            self.alerts.append((0, proto, self.rules[idx].id) + tup + ((base_off + end) & 0xFFFFFFFF, self.fno))

    def scan(self, st, data):
        """-> [(rule idx, end offset within data)]. A stream is the bytes since its start (or its
        last hole); Hyperscan scans all of them again in block mode and the ends in the new part
        count: simple, and nothing of Hyperscan's own stream state to trust"""
        if st is None:
            return []
        before = len(st["buf"])
        st["buf"] += data
        hits = []

        def cb(i, frm, to, flags, ctx):
            if to - 1 >= before:
                hits.append((i, to - 1 - before))
        st["db"].scan(bytes(st["buf"]), match_event_handler=cb)
        return hits

    def stream(self, anch):
        db = self.db_all if anch else self.db_unanch
        return None if db is None else {"db": db, "buf": bytearray()}

    def frame(self, f):
        from scapy.all import Ether, IP, TCP, UDP
        if f[:6] == self.my_mac:
            return
        fno = self.fno
        e = Ether(f)
        if IP not in e or e[IP].frag or e[IP].flags.MF:
            if IP in e and e[IP].proto in (6, 17) and e[IP].frag == 0:      # a first fragment
                ip = e[IP]
                raw_l4 = bytes(ip.payload)
                ports = struct.unpack(">HH", raw_l4[:4]) if ip.len >= 4 * ip.ihl + 4 else (0, 0)
                self.alerts.append((2, ip.proto, 0, ip2int(ip.src), ip2int(ip.dst)) + ports + (0, fno))
            self.fno += 1
            return
        ip = e[IP]
        if TCP in e:
            t = e[TCP]
            data = bytes(t.payload)[:max(0, ip.len - 4 * ip.ihl - 4 * t.dataofs)]
            self.tcp((struct.unpack(">I", bytes(map(int, ip.src.split("."))))[0],
                      struct.unpack(">I", bytes(map(int, ip.dst.split("."))))[0], t.sport, t.dport),
                     t.seq, int(t.flags), data)
        elif UDP in e:
            u = e[UDP]
            data = bytes(u.payload)[:max(0, ip.len - 4 * ip.ihl - 8)]
            st = self.stream(True)
            tup = (struct.unpack(">I", bytes(map(int, ip.src.split("."))))[0],
                   struct.unpack(">I", bytes(map(int, ip.dst.split("."))))[0], u.sport, u.dport)
            self.emit(self.scan(st, data), tup, 17, 0)
        self.fno = fno + 1

    def tcp(self, tup, seq, flags, data):
        M32 = 0xFFFFFFFF
        syn, fin, rst = flags & 2, flags & 1, flags & 4
        start = (seq + (1 if syn else 0)) & M32
        fl = self.flows.get(tup)
        # FIN/RST only close a stream; a SYN restarts it unless it repeats the stream's own SYN,
        # and restarting an open one is reported (a gap at offset 0)
        if fl is None or (syn and (fl["closed"] or fl["base"] != start)):
            if fl is not None and not fl["closed"]:
                self.alerts.append((1, 6, 0) + tup + (0, self.fno))
            fl = {"base": start, "next": start, "st": self.stream(bool(syn)), "closed": False}
            self.flows[tup] = fl
        if data:
            ahead = (start - fl["next"]) & M32
            if 0 < ahead < 1 << 31:
                self.alerts.append((1, 6, 0) + tup + ((start - fl["base"]) & M32, self.fno))
                fl["st"] = self.stream(False)
                fl["next"] = start
                ahead = 0
            old = 0 if ahead == 0 else min((-ahead) & M32, len(data))
            new = data[old:]
            if new:
                off = (start + old - fl["base"]) & M32
                self.emit(self.scan(fl["st"], new), tup, 6, off)
                fl["next"] = (start + len(data)) & M32
        if fin or rst:
            fl["closed"] = True


def ip2int(a):
    return struct.unpack(">I", bytes(map(int, a.split("."))))[0]


def no_collisions(frames, fb, nwb=2):
    """no set of the flow table gets more than its 2^nwb ways of TCP directions"""
    from scapy.all import Ether, IP, TCP
    seen = {}
    for f in frames:
        e = Ether(f)
        if TCP in e and IP in e:
            ip = e[IP]
            tup = tuple(struct.unpack(">I", bytes(map(int, a.split("."))))[0] for a in (ip.src, ip.dst)) + (e[TCP].sport, e[TCP].dport)
            ways = seen.setdefault(M.flow_hash(*tup, fb - nwb), set())
            ways.add(tup)
            if len(ways) > 1 << nwb:
                return False
    return True


def oracle_rules(rng):
    """the test rule mix, with ^ only on rules that are anchored as a whole"""
    rules = TI.rand_rules(rng, 30) + TI.text_rules(rng, 30)
    rules = [r for r in rules if not (any(a for a, _ in r.subs) and not (r.regex.startswith("^") and "|" not in r.regex))]
    for i, r in enumerate(rules):
        r.idx = i
    return TI.fits(rules).rules


@pytest.mark.parametrize("seed", [1, 2, 3, 4])
def test_hyperscan_packets(seed):
    rng = random.Random(100 + seed)
    rules = oracle_rules(rng)
    img = R.Image(rules)
    g = T.Gen(rules, 100 + seed, vlan=0.1)
    while True:
        frames = g.mix(n_flows=12, n_udp=15, faults=0.15, noise=0.05)
        if no_collisions(frames, 10):
            break
    r = TI.Run("oracle_hs_%d" % seed, fb=10)
    r.load(img)
    r.frames(frames)
    r.run()
    o = Oracle(rules)
    for f in frames:
        o.frame(f)
    got, want = sorted(r.got_alerts), sorted(o.alerts)
    assert got == want, "only rtl %s\nonly hyperscan %s" % (sorted(set(got) - set(want))[:5], sorted(set(want) - set(got))[:5])
    print("seed %d: %d alerts agree with Hyperscan" % (seed, len(got)))


def suricata_rule(r):
    proto = {0: "ip", 6: "tcp", 17: "udp"}[r.proto]
    port = str(r.port) if r.port else "any"
    pat = r.regex.replace('"', '\\"').replace(";", "\\;")
    return 'alert %s any any <> any %s (msg:"ids %d"; pcre:"/%s/s%s"; sid:%d; rev:1;)' % (
        proto, port, r.id, pat, r.flags, r.id)


@pytest.mark.skipif(shutil.which("suricata") is None, reason="needs suricata (apt install suricata)")
def test_suricata():
    from scapy.all import Ether
    from scapy.utils import wrpcap
    rng = random.Random(7)
    rules = [r for r in oracle_rules(rng) if not r.regex.startswith("^")]
    for i, r in enumerate(rules):
        r.idx = i
    rules = TI.fits(rules).rules
    img = R.Image(rules)
    g = T.Gen(rules, 7)
    frames = g.mix(n_flows=20, n_udp=30, faults=0.0, noise=0.0)
    r = TI.Run("oracle_suricata", fb=10)
    r.load(img)
    r.frames(frames)
    r.run()
    d = os.path.join(TI.BUILD, "oracle_suricata", "suricata")
    shutil.rmtree(d, ignore_errors=True)
    os.makedirs(d)
    wrpcap(os.path.join(d, "traffic.pcap"), [Ether(f) for f in frames])
    with open(os.path.join(d, "test.rules"), "w") as f:
        for ru in rules:
            f.write(suricata_rule(ru) + "\n")
    subprocess.run(["suricata", "-r", "traffic.pcap", "-S", "test.rules", "-l", ".", "-k", "none",
                    "--set", "stream.midstream=false", "--set", "stream.reassembly.depth=0"],
                   cwd=d, check=True, capture_output=True)
    want = set()
    for line in open(os.path.join(d, "eve.json")):
        e = json.loads(line)
        if e.get("event_type") != "alert":
            continue
        a = e["alert"]
        # the flow direction the alert's packet went
        tup = (e["src_ip"], e["dest_ip"], e.get("src_port"), e.get("dest_port"))
        want.add((a["signature_id"],) + tup)
    import socket
    got = {(a[2], socket.inet_ntoa(struct.pack(">I", a[3])), socket.inet_ntoa(struct.pack(">I", a[4])), a[5], a[6])
           for a in r.got_alerts if a[0] == 0}
    assert got == want, "only rtl %s\nonly suricata %s" % (sorted(got - want)[:8], sorted(want - got)[:8])
    print("suricata: %d (rule, flow direction) pairs agree" % len(got))

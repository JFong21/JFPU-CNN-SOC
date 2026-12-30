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
        fl = self.flows.get(tup)
        if syn or fl is None:
            s1 = (seq + (1 if syn else 0)) & M32
            fl = {"base": s1, "next": s1, "st": self.stream(bool(syn))}
            self.flows[tup] = fl
        start = (seq + (1 if syn else 0)) & M32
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
            del self.flows[tup]


def no_collisions(frames, fb):
    from scapy.all import Ether, IP, TCP
    seen = {}
    for f in frames:
        e = Ether(f)
        if TCP in e and IP in e:
            ip = e[IP]
            tup = tuple(struct.unpack(">I", bytes(map(int, a.split("."))))[0] for a in (ip.src, ip.dst)) + (e[TCP].sport, e[TCP].dport)
            h = M.flow_hash(*tup, fb)
            if seen.setdefault(h, tup) != tup:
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

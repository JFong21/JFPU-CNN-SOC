"""Synthetic traffic for the hardware network threat detector: TCP connections (handshake, data
in segments split at random places, FIN), UDP datagrams, and the things a sensor must survive:
retransmissions, overlapping segments, lost segments (holes), reordering, VLAN tags, IP and TCP
options, fragments, IPv6, ARP, ICMP, truncated headers. Payloads are random text with strings
planted that match the rules (made from the compiled positions, so any rule set works).
Everything stays on the private test link: made-up addresses, harmless patterns.

    python3 ids_traffic.py <rules> <out.pcap> [--seed N] [--flows N] [--udp N]
        writes a pcap for tcpreplay (docs/learn/79 has the board steps) and prints how many
        alerts the reference model expects for it on a freshly loaded board
"""
import argparse
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import ids_rules as R    # noqa: E402

from scapy.all import ARP, IP, IPv6, TCP, UDP, ICMP, Dot1Q, Ether, raw   # noqa: E402

TEXT = (b"the quick brown fox jumps over the lazy dog GET POST HTTP/1.1 Host: test.lan "
        b"Accept: */* user agent cookie session token value 0123456789 abcdef\r\n")


def sample(rule, rng):
    """a byte string the rule matches (from one of its sub-patterns)"""
    anch, ps = rng.choice(rule.subs)
    out = bytearray()
    for p in ps:
        n = 1
        if p.opt:
            n = rng.choice([0, 1])
        if p.rep:
            n = max(n, 1) + rng.choice([0, 0, 1, 2])
            if p.opt and rng.random() < 0.3:
                n = 0
        for _ in range(n):
            cs = [c for c in range(256) if p.cls >> c & 1]
            pr = [c for c in cs if 0x20 <= c < 0x7F] or cs
            out.append(rng.choice(pr) if rng.random() < 0.9 else rng.choice(cs))
    return anch, bytes(out)


def payload(rng, rules, n, plant=0.5):
    """random text of about n bytes, maybe with a planted match"""
    b = bytearray(rng.choice(TEXT) for _ in range(n))
    while rules and rng.random() < plant:
        anch, s = sample(rng.choice(rules), rng)
        if anch:
            continue
        at = rng.randrange(len(b) + 1)
        b[at:at] = s
        plant /= 2
    return bytes(b)


class Gen:
    def __init__(self, rules, seed=1, vlan=0.0):
        self.rng = random.Random(seed)
        self.rules = rules
        self.vlan = vlan
        self.frames = []
        self.flows_used = set()

    def eth(self, src="02:00:00:00:01:01", dst="02:00:00:00:02:02"):
        e = Ether(src=src, dst=dst)
        if self.rng.random() < self.vlan:
            e = e / Dot1Q(vlan=self.rng.randrange(1, 4095))
        return e

    def ip(self, sip, dip, **kw):
        if self.rng.random() < 0.05:
            kw["options"] = [b"\x01\x01\x01\x00"]           # NOPs and an end: IHL 6
        return IP(src=sip, dst=dip, **kw)

    def tcp_conn(self, cli, srv, sport, dport, msgs, faults=0.0, isn=None):
        """one connection: handshake, then each (direction, bytes) message cut into segments.
        -> list of frames (in order; faults are retransmits, overlaps, holes, reordering)"""
        rng = self.rng
        seq = {0: isn if isn is not None else rng.randrange(1 << 32), 1: rng.randrange(1 << 32)}
        ends = {0: (cli, srv, sport, dport), 1: (srv, cli, dport, sport)}
        out = []

        def seg(d, s, flags, data=b""):
            a, b, sp, dp = ends[d]
            opts = [("NOP", None), ("NOP", None), ("Timestamp", (1, 2))] if rng.random() < 0.1 else []
            return raw(self.eth() / self.ip(a, b) / TCP(sport=sp, dport=dp, seq=s & 0xFFFFFFFF,
                                                         ack=seq[1 - d] & 0xFFFFFFFF, flags=flags,
                                                         options=opts) / data)
        out.append(seg(0, seq[0], "S"))
        out.append(seg(1, seq[1], "SA"))
        seq[0] += 1
        seq[1] += 1
        out.append(seg(0, seq[0], "A"))
        for d, data in msgs:
            pieces, i = [], 0
            while i < len(data):
                n = rng.choice([1, 2, 3, 5, 8, 20, 60, 200, 536, 1200, 1460])
                pieces.append((seq[d] + i, data[i:i + n]))
                i += n
            seq[d] += len(data)
            segs = [seg(d, s, "PA", p) for s, p in pieces]
            k = 0
            while k < len(segs):
                f = segs[k]
                r = rng.random()
                if r < faults * 0.3:
                    out += [f, f]                           # retransmitted at once
                elif r < faults * 0.5 and k + 1 < len(segs):
                    out += [segs[k + 1], f]                 # reordered: a hole, then late data
                    k += 1
                elif r < faults * 0.6:
                    pass                                    # lost: a hole
                elif r < faults * 0.8 and k > 0:
                    s0, p0 = pieces[k - 1]
                    s1, p1 = pieces[k]
                    out.append(seg(d, s0, "PA", p0 + p1))   # overlaps the last one
                else:
                    out.append(f)
                k += 1
        fin = rng.random()
        if fin < 0.6:
            out.append(seg(0, seq[0], "FA"))
            out.append(seg(1, seq[1], "FA"))
        elif fin < 0.7:
            out.append(seg(rng.choice([0, 1]), seq[0], "R"))
        return out

    def udp(self, sip, dip, sport, dport, data):
        return raw(self.eth() / self.ip(sip, dip) / UDP(sport=sport, dport=dport) / data)

    def noise(self):
        rng = self.rng
        k = rng.randrange(7)
        if k == 0:
            return raw(Ether(src="02:00:00:00:01:01", dst="ff:ff:ff:ff:ff:ff") /
                       ARP(op=1, psrc="10.1.0.1", pdst="10.1.0.2"))
        if k == 1:
            return raw(Ether(src="02:00:00:00:01:01", dst="02:00:00:00:02:02") /
                       IPv6(src="fd00::1", dst="fd00::2") / UDP(sport=1, dport=2) / payload(rng, self.rules, 40))
        if k == 2:
            return raw(self.eth() / IP(src="10.1.0.1", dst="10.1.0.2") / ICMP() / payload(rng, self.rules, 30))
        if k == 3:   # a fragment
            return raw(self.eth() / IP(src="10.1.0.1", dst="10.1.0.2", flags="MF", frag=0) /
                       UDP(sport=5, dport=6) / payload(rng, self.rules, 50))
        if k == 4:   # later fragment
            return raw(self.eth() / IP(src="10.1.0.1", dst="10.1.0.2", frag=10, proto=17) / payload(rng, self.rules, 50))
        if k == 5:   # IP length past the frame: malformed
            f = bytearray(raw(self.eth() / IP(src="10.1.0.1", dst="10.1.0.2") / UDP(sport=5, dport=6) / (b"x" * 30)))
            o = 18 if f[12:14] == b"\x81\x00" else 14
            f[o + 2:o + 4] = (len(f) + 10).to_bytes(2, "big")
            return bytes(f)
        # TCP header longer than the IP packet: malformed
        f = bytearray(raw(self.eth() / IP(src="10.1.0.1", dst="10.1.0.2") / TCP(sport=5, dport=6) / (b"y" * 4)))
        o = 18 if f[12:14] == b"\x81\x00" else 14
        f[o + 20 + 12] = 0xF0
        return bytes(f)

    def mix(self, n_flows=8, n_udp=10, faults=0.1, noise=0.05, ports=(80, 21, 53, 443, 8080, 9999)):
        """several connections and datagrams, their frames interleaved"""
        rng = self.rng
        streams = []
        for i in range(n_flows):
            while True:
                cli = "10.0.%d.%d" % (rng.randrange(1, 4), rng.randrange(1, 250))
                srv = "10.9.0.%d" % rng.randrange(1, 20)
                sport, dport = rng.randrange(1024, 65535), rng.choice(ports)
                if (cli, srv, sport, dport) not in self.flows_used:
                    break
            self.flows_used.add((cli, srv, sport, dport))
            msgs = []
            for _ in range(rng.randint(1, 4)):
                msgs.append((rng.choice([0, 1]), payload(rng, self.rules, rng.randint(0, 900))))
            if rng.random() < 0.2:              # a stream that starts with a ^ rule's text
                anch = [r for r in self.rules if any(a for a, _ in r.subs)]
                if anch:
                    r = rng.choice(anch)
                    a, s = sample(r, rng)
                    while not a:
                        a, s = sample(r, rng)
                    msgs.insert(0, (0, s + payload(rng, self.rules, 20, 0)))
            streams.append(self.tcp_conn(cli, srv, sport, dport, msgs, faults))
        for i in range(n_udp):
            streams.append([self.udp("10.0.5.%d" % rng.randrange(1, 250), "10.9.0.%d" % rng.randrange(1, 20),
                                     rng.randrange(1024, 65535), rng.choice(ports),
                                     payload(rng, self.rules, rng.randint(0, 400)))])
        out = []
        while any(streams):
            s = rng.choice([s for s in streams if s])
            out.append(s.pop(0))
            if rng.random() < noise:
                out.append(self.noise())
        return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rules")
    ap.add_argument("pcap")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--flows", type=int, default=20)
    ap.add_argument("--udp", type=int, default=20)
    ap.add_argument("--faults", type=float, default=0.0)
    a = ap.parse_args()
    from scapy.utils import wrpcap
    rules = R.parse_rules(open(a.rules).read())
    frames = Gen(rules, a.seed).mix(a.flows, a.udp, a.faults)
    wrpcap(a.pcap, [Ether(f) for f in frames])
    print("%d frames -> %s" % (len(frames), a.pcap))
    import ids_model as M
    m = M.IDS()
    m.load_image(R.Image(rules))
    for f in frames:
        m.frame(f)
    by = {}
    for al in m.alerts:
        k = "gap" if al[0] == 1 else al[2]
        by[k] = by.get(k, 0) + 1
    print("the model expects %d alerts: %s" % (len(m.alerts), ", ".join("%s x%d" % kv for kv in sorted(by.items(), key=str))))


if __name__ == "__main__":
    main()

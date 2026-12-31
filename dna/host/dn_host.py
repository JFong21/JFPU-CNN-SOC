#!/usr/bin/env python3
"""PC side of the DNA search engine (dna/README.md): load a reference into the board, map reads
against it, read its counters. The board answers on UDP; this tool retries what gets lost.

    python3 dn_host.py [--ip 192.168.7.10] load genome.fa          the reference (FASTA, up to 2^20 bases)
    python3 dn_host.py map reads.fq [--ref genome.fa] [--both] [--check] [--sam out.sam]
    python3 dn_host.py demo [--bases 1000000] [--reads 2000]       a made-up genome and simulated reads:
                                                                   load, map, and how many land right
    python3 dn_host.py stats
    python3 dn_host.py --model ...                                 the bit-exact model instead of a board

--check also aligns every read with parasail (a trusted software Smith-Waterman) and compares the
scores. A FASTA with several records is loaded end to end; positions are given per record. Letters
other than A C G T in the reference (N runs, IUPAC codes) are stored as A, and the tool says how
many there were.
"""
import argparse
import os
import socket
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import dn_model as M  # noqa: E402

PORT = M.PORT
LOCAL_PORT = 40000


# ---- transports: send a payload, receive a payload ---------------------------------------------------
class UdpLink:
    def __init__(self, ip, lport=LOCAL_PORT):
        self.ip = ip
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("", lport))
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)

    def send(self, pl):
        self.s.sendto(pl, (self.ip, PORT))

    def recv(self, timeout):
        self.s.settimeout(timeout)
        try:
            pl, addr = self.s.recvfrom(4096)
        except socket.timeout:
            return None
        return pl if addr[1] == PORT else None


class ModelLink:
    """the board model in-process: answers at once, loses nothing"""

    def __init__(self, ref_aw=M.REF_AW):
        self.b = M.Board(ref_aw)
        self.q = []

    def send(self, pl):
        r = self.b.apply(pl)
        if r is None:
            return
        if isinstance(r, bytes):
            self.q.append(r)
        elif r == "stats":
            c = self.b.cnt
            v = [c["datagrams"], c["bad_datagrams"], c["ref_bytes"], self.b.reflen, c["queries"], c["results"],
                 c["good_hits"], c["cells"] & 0xFFFFFFFF, c["cells"] >> 32, 0, 0, c["clipped"], 0, 0,
                 M.NPE << 16 | M.WIN, self.b.cap]
            self.q.append(b"DNs" + b"".join(M.be(x, 4) for x in v))
        else:
            self.q.append(M.result_payload(r))

    def recv(self, timeout):
        return self.q.pop(0) if self.q else None


# ---- the protocol with retries --------------------------------------------------------------------------
class Client:
    def __init__(self, link, timeout=0.5, tries=20, window=2):
        self.link, self.timeout, self.tries, self.window = link, timeout, tries, window
        self.lost = 0

    def _ask(self, pl, want):
        """send pl until an answer that want() accepts arrives -> the answer"""
        for _ in range(self.tries):
            self.link.send(pl)
            t = time.monotonic()
            while time.monotonic() - t < self.timeout:
                a = self.link.recv(self.timeout)
                if a is not None and want(a):
                    return a
            self.lost += 1
        raise TimeoutError("no answer to %r" % pl[:4])

    def load(self, codes, chunk=1400, progress=None):
        """the reference: 'W' datagrams (each acked), then 'L'"""
        b = M.pack(codes)
        for k in range(0, len(b), chunk):
            pl = M.dg_write(4 * k, b[k:k + chunk])
            self._ask(pl, lambda a, k=k: a[:4] == b"DNaW" and int.from_bytes(a[4:8], "big") == 4 * k)
            if progress:
                progress(k + chunk, len(b))
        self._ask(M.dg_length(len(codes)), lambda a: a[:4] == b"DNaL")

    def stats(self):
        return M.parse_stats(self._ask(b"DNS", lambda a: a[:3] == b"DNs"))

    def map(self, queries, on_result=None):
        """queries: dicts for dn_model.dg_query (with distinct ids 0..65535, wrapping). Keeps `window`
        outstanding (the board holds one waiting query and works on another). -> results in order"""
        out = [None] * len(queries)
        pend = {}                               # id -> (index, sent time, tries)
        nxt = 0
        done = 0
        while done < len(queries):
            while nxt < len(queries) and len(pend) < self.window:
                qy = queries[nxt]
                self.link.send(M.dg_query(qy))
                pend[qy["id"]] = [nxt, time.monotonic(), 1]
                nxt += 1
            a = self.link.recv(self.timeout)
            if a is not None and a[:3] == b"DNr":
                r = M.parse_result(a)
                if r["id"] in pend:
                    i = pend.pop(r["id"])[0]
                    out[i] = r
                    done += 1
                    if on_result:
                        on_result(i, r)
                continue
            now = time.monotonic()
            for qid, p in list(pend.items()):
                # a query can take a while (two strands of 2^20 bases: ~21 ms); resend after that
                if now - p[1] > max(self.timeout, 0.1):
                    if p[2] >= self.tries:
                        raise TimeoutError("query %d unanswered" % qid)
                    self.link.send(M.dg_query(queries[p[0]]))
                    p[1], p[2] = now, p[2] + 1
                    self.lost += 1
        return out


# ---- files -------------------------------------------------------------------------------------------------
def read_fasta(path):
    """-> [(name, sequence)]"""
    recs, name, seq = [], None, []
    for line in open(path):
        line = line.strip()
        if line.startswith(">"):
            if name is not None:
                recs.append((name, "".join(seq)))
            name, seq = line[1:].split()[0] if len(line) > 1 else "seq", []
        elif line:
            seq.append(line)
    if name is not None:
        recs.append((name, "".join(seq)))
    return recs


def read_reads(path):
    """FASTA or FASTQ -> [(name, letters)]"""
    with open(path) as f:
        first = f.read(1)
    if first == ">":
        return read_fasta(path)
    out = []
    with open(path) as f:
        while True:
            h = f.readline()
            if not h:
                break
            s = f.readline().strip()
            f.readline()
            f.readline()
            out.append((h[1:].split()[0], s))
    return out


def reference_of(recs):
    """records -> (codes, [(name, start, length)], letters that weren't A C G T)"""
    codes, index, other, pos = [], [], 0, 0
    for name, s in recs:
        s = s.upper()
        c = np.array([M.CODE.get(ch, 0) for ch in s], np.uint8)
        other += sum(1 for ch in s if ch not in M.CODE)
        codes.append(c)
        index.append((name, pos, len(s)))
        pos += len(s)
    return np.concatenate(codes) if codes else np.zeros(0, np.uint8), index, other


def where(index, pos):
    for name, s, n in index:
        if s <= pos < s + n:
            return name, pos - s
    return "*", pos


def check_parasail(r, letters, ref, p):
    """the read's best score from parasail on the whole reference, both strands as asked"""
    import parasail
    mat = parasail.matrix_create("ACGTN", p["ma"], -p["mi"])
    for x in range(5):
        mat[4, x] = -p["mn"]
        mat[x, 4] = -p["mn"]
    rs = "".join(M.LET[c] for c in ref)
    best = 0
    for s in r:
        best = max(best, parasail.sw_striped_32(s, rs, p["go"] + p["ge"], p["ge"], mat).score)
    return best


# ---- commands -----------------------------------------------------------------------------------------------
def make_client(args):
    link = ModelLink() if args.model else UdpLink(args.ip)
    return Client(link, timeout=args.timeout)


def cmd_load(args, cl=None):
    recs = read_fasta(args.fasta)
    codes, index, other = reference_of(recs)
    if len(codes) > M.REF_MAX:
        sys.exit("%d bases: the board holds %d" % (len(codes), M.REF_MAX))
    cl = cl or make_client(args)
    t = time.monotonic()
    cl.load(codes)
    print("loaded %d bases in %d record(s) in %.2f s%s" % (len(codes), len(recs), time.monotonic() - t,
          (", %d letters other than ACGT stored as A" % other) if other else ""))
    return cl, codes, index


def cmd_map(args):
    cl = make_client(args)
    codes, index = None, [("ref", 0, M.REF_MAX)]
    if args.ref:
        args.fasta = args.ref
        cl, codes, index = cmd_load(args, cl)
    reads = read_reads(args.reads)
    p = dict(ma=args.match, mi=args.mismatch, go=args.gap_open, ge=args.gap_extend, mn=args.n_penalty)
    qs = []
    for k, (name, s) in enumerate(reads):
        if len(s) > M.NPE:
            s = s[:M.NPE]
        qs.append(dict(qs=s, p=p, id=k & 0xFFFF, fwd=True, rev=args.both))
    sam = open(args.sam, "w") if args.sam else None
    t = time.monotonic()
    res = cl.map(qs)
    dt = time.monotonic() - t
    bad = 0
    for (name, s), qy, r in zip(reads, qs, res):
        q = M.query_codes(qy["qs"])
        line = "%s\t%s\t%s\t%d\t%d\t%s\t%d\t%d" % (name, "-" if r["rev"] else "+", *where(index, r["ref_start"]),
                                                   r["score"], M.cigar(r, len(q)), r["second"], r["clocks"])
        if sam:
            nm, pos = where(index, r["ref_start"])
            flag = (16 if r["rev"] else 0) if r["found"] else 4
            seq = "".join(M.LET[c] for c in (M.revcomp(q) if r["rev"] else q))
            mapq = 0 if not r["found"] else min(60, (250 * (r["score"] - r["second"])) // max(1, r["score"]))
            sam.write("%s\t%d\t%s\t%d\t%d\t%s\t*\t0\t0\t%s\t*\tAS:i:%d\tXS:i:%d\n" %
                      (name, flag, nm if r["found"] else "*", pos + 1 if r["found"] else 0, mapq,
                       M.cigar(r, len(q)), seq, r["score"], r["second"]))
        if args.check and codes is not None:
            want = check_parasail([qy["qs"]] + ([("".join(M.LET[c] for c in M.revcomp(q)))] if args.both else []),
                                  qy["qs"], codes, p)
            if want != r["score"]:
                bad += 1
                line += "\tPARASAIL %d" % want
        if args.verbose or (args.check and "PARASAIL" in line):
            print(line)
    st = cl.stats()
    print("%d reads in %.2f s (%.1f reads/s), %d resent; board: %d queries, %.2f G cells, engine busy %d clocks"
          % (len(reads), dt, len(reads) / dt, cl.lost, st["queries"], st["cells"] / 1e9, st["busy_clocks"]))
    if args.check:
        print("parasail: %d of %d scores differ" % (bad, len(reads)))


def cmd_demo(args):
    rng = np.random.default_rng(args.seed)
    cl = make_client(args)
    ref = rng.integers(0, 4, args.bases).astype(np.uint8)
    t = time.monotonic()
    cl.load(ref)
    print("loaded %d random bases in %.2f s" % (args.bases, time.monotonic() - t))
    sys.path.insert(0, os.path.join(HERE, "..", "dv"))
    import dndv
    p = dict(M.DEF)
    qs, truth = [], []
    for k in range(args.reads):
        rev = bool(rng.integers(0, 2))
        s, st = dndv.read_from(rng, ref, args.len, sub=args.sub, indel=args.indel, rev=rev)
        qs.append(dict(qs=s, p=p, id=k & 0xFFFF, fwd=True, rev=True))
        truth.append((st, rev))
    t = time.monotonic()
    res = cl.map(qs)
    dt = time.monotonic() - t
    ok = sum(1 for r, (st, rev) in zip(res, truth) if r["found"] and r["rev"] == rev and abs(r["ref_start"] - st) <= 8)
    s = cl.stats()
    gc = (" %.2f G cells/s while busy at 100 MHz" % (s["cells"] / s["busy_clocks"] * 0.1)) if s["busy_clocks"] else ""
    print("%d reads of %d bases, both strands: %d placed right (%.1f%%), %.2f s, %.1f reads/s%s"
          % (args.reads, args.len, ok, 100.0 * ok / args.reads, dt, args.reads / dt, gc))


def cmd_stats(args):
    for k, v in make_client(args).stats().items():
        print("%-16s %d" % (k, v))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ip", default="192.168.7.10")
    ap.add_argument("--model", action="store_true", help="the bit-exact model instead of a board")
    ap.add_argument("--timeout", type=float, default=0.5)
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("load")
    a.add_argument("fasta")
    a = sub.add_parser("map")
    a.add_argument("reads")
    a.add_argument("--ref", help="load this FASTA first (and use it for positions and --check)")
    a.add_argument("--both", action="store_true", help="search the reverse strand too")
    a.add_argument("--check", action="store_true", help="compare every score with parasail")
    a.add_argument("--sam")
    a.add_argument("-v", "--verbose", action="store_true")
    for name, d in (("match", 2), ("mismatch", 4), ("gap-open", 4), ("gap-extend", 2), ("n-penalty", 1)):
        a.add_argument("--" + name, type=int, default=d)
    a = sub.add_parser("demo")
    a.add_argument("--bases", type=int, default=1 << 20)
    a.add_argument("--reads", type=int, default=500)
    a.add_argument("--len", type=int, default=100)
    a.add_argument("--sub", type=float, default=0.02)
    a.add_argument("--indel", type=float, default=0.005)
    a.add_argument("--seed", type=int, default=1)
    sub.add_parser("stats")
    args = ap.parse_args()
    {"load": cmd_load, "map": cmd_map, "demo": cmd_demo, "stats": cmd_stats}[args.cmd](args)


if __name__ == "__main__":
    main()

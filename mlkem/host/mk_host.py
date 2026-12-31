"""The PC side of the ML-KEM board (mlkem/README.md "Protocol"): a client for UDP port 28910, and a
command line.

    python3 mk_host.py --board 192.168.7.10 demo          board keygen; this PC encapsulates to the
                                                           board's ek with OpenSSL (Python's
                                                           cryptography); the board decapsulates;
                                                           the two shared keys must match
    python3 mk_host.py --board ... keygen|encaps|decaps   single jobs (see --help)
    python3 mk_host.py --board ... acvp                   NIST's ACVP vectors through the board
                                                           (needs SW15 test mode: seeds from the PC)
    python3 mk_host.py --board ... stats | bench on|off | trng FILE
    python3 mk_host.py --model ...                        the same against model/mk_hw.py, no board

Client: Board(transport). A transport has send(payload) and recv(timeout) -> payload or None;
UdpLink is the real one, the tests give the simulated board's cable.
"""
import argparse
import os
import socket
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import mlkem_ref as R   # noqa: E402

PORT = 28910
SETS = [512, 768, 1024]
JOBS = {"keygen": b"K", "encaps": b"E", "decaps": b"D", "load": b"L"}
STATUS = ["OK", "EK REJECTED", "DK REJECTED", "TEST MODE OFF", "BAD REQUEST", "NO KEY", "TRNG FAIL", "BENCH ON",
          "MISMATCH"]
SEED_D, SEED_Z, SEED_M = 0xF00, 0xF20, 0xF40
STATS = (["req", "bad", "drop", "jobs", "errs", "ekbad", "dkbad", "pass", "fail", "trng_bits", "trng",
          "key", "sw", "lcyc"] + ["cnt_%d_%d" % (s, k) for s in range(3) for k in range(3)] +
         ["last_%d_%d" % (s, k) for s in range(3) for k in range(3)] +
         ["rate_%d_%d" % (s, k) for s in range(3) for k in range(3)])
WCHUNK = 1024
RCHUNK = 1024


class BoardError(Exception):
    def __init__(self, status, what=""):
        self.status = status
        super().__init__("%s: %s" % (what, STATUS[status] if status < len(STATUS) else status))


class UdpLink:
    def __init__(self, ip, port=PORT, sport=0):
        self.addr = (ip, port)
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("", sport))

    def send(self, payload):
        self.s.sendto(payload, self.addr)

    def recv(self, timeout):
        self.s.settimeout(timeout)
        try:
            d, a = self.s.recvfrom(2048)
        except socket.timeout:
            return None
        return d if a[0] == self.addr[0] else None


def parse_stats(pl):
    assert pl[:4] == b"MKS\0" and len(pl) == 4 + 4 * len(STATS), pl[:8]
    v = struct.unpack(">%dI" % len(STATS), pl[4:])
    return dict(zip(STATS, v))


class Board:
    """the board over a transport; every request waits for its reply (retried after timeout)"""

    def __init__(self, link, timeout=2.0, tries=4):
        self.link = link
        self.timeout = timeout
        self.tries = tries
        self.seq = 0

    def _ask(self, payload, want, timeout=None):
        for _ in range(self.tries):
            self.link.send(payload)
            t = time.monotonic()
            while time.monotonic() - t < (timeout or self.timeout):
                r = self.link.recv(timeout or self.timeout)
                if r is not None and want(r):
                    return r
        raise TimeoutError("no answer to %r" % payload[:6])

    def write(self, off, data):
        if off + len(data) > 0x1000:
            raise ValueError("the input buffer ends at 0x1000 (W at 0x%x, %d bytes)" % (off, len(data)))
        for i in range(0, len(data), WCHUNK):
            part = data[i:i + WCHUNK]
            o = off + i
            self._ask(b"W" + struct.pack(">H", o) + part,
                      lambda r, o=o, n=len(part): r[:8] == b"MKW\0" + struct.pack(">HH", o, n))

    def run(self, job, ps, det=False, timeout=None):
        """-> (status, output length, clocks)"""
        self.seq = (self.seq + 1) & 0xFFFF
        s = self.seq
        r = self._ask(b"G" + JOBS[job] + bytes([SETS.index(ps), int(det)]) + struct.pack(">H", s),
                      lambda r: r[:3] == b"MKG" and len(r) == 16 and struct.unpack(">H", r[8:10])[0] == s,
                      timeout)
        st = r[3]
        n, cyc = struct.unpack(">HI", r[10:16])
        return st, n, cyc

    def read(self, n):
        out = b""
        while len(out) < n:
            o = len(out)
            k = min(RCHUNK, n - o)
            r = self._ask(b"R" + struct.pack(">HH", o, k), lambda r, o=o: r[:6] == b"MKR\0" + struct.pack(">H", o))
            got = struct.unpack(">H", r[6:8])[0]
            if got == 0:
                break
            out += r[8:8 + got]
        return out

    def stats(self):
        return parse_stats(self._ask(b"Q", lambda r: r[:4] == b"MKS\0"))

    def bench(self, on):
        return parse_stats(self._ask(b"B" + bytes([int(on)]), lambda r: r[:4] == b"MKS\0"))

    def trng(self):
        r = self._ask(b"T", lambda r: r[:3] == b"MKT")
        if r[3]:
            raise BoardError(r[3], "trng")
        return struct.unpack(">I", r[4:8])[0], r[8:]

    # ---- the KEM ----
    def keygen(self, ps, d=None, z=None):
        """-> (ek, clocks); the decapsulation key stays on the board. d, z: test mode only"""
        if d is not None:
            self.write(SEED_D, d + z)
        st, n, cyc = self.run("keygen", ps, d is not None)
        if st:
            raise BoardError(st, "keygen")
        return self.read(n), cyc

    def encaps(self, ps, ek, m=None):
        """-> (K, c, clocks); m: test mode only"""
        self.write(0, ek)
        if m is not None:
            self.write(SEED_M, m)
        st, n, cyc = self.run("encaps", ps, m is not None)
        if st:
            raise BoardError(st, "encaps")
        out = self.read(n)
        return out[-32:], out[:-32], cyc

    def decaps(self, ps, c):
        """-> (K, clocks), with the key the board holds"""
        self.write(0, c)
        st, n, cyc = self.run("decaps", ps)
        if st:
            raise BoardError(st, "decaps")
        return self.read(n), cyc

    def load(self, ps, dk):
        self.write(0, dk)
        st, _, cyc = self.run("load", ps)
        if st:
            raise BoardError(st, "load")
        return cyc


class ModelLink:
    """the board's protocol answered by model/mk_hw.py (no board, no simulation): for --model"""

    def __init__(self, test_mode=True):
        import mk_hw
        self.E = mk_hw.Engine()
        self.E.trng = os.urandom(256)
        self.test = test_mode
        self.q = []
        self.out_len = 0
        self.key = None

    def send(self, p):
        E = self.E
        if p[:1] == b"W":
            o = struct.unpack(">H", p[1:3])[0]
            d = p[3:3 + max(0, 0x1000 - o)]          # IN only: what would pass 0x1000 is dropped
            if d:
                E.wr(o, d)
            self.q.append(b"MKW\0" + struct.pack(">HH", o, len(d)))
        elif p[:1] == b"G":
            job = b"KEDL".index(p[1:2])
            ps, det = SETS[p[2]], p[3] & 1
            import mk_isa as I
            j = [I.P_KEYGEN, I.P_ENC, I.P_DEC, I.P_LOAD][job]
            if det and not self.test:
                st, n = I.ST_TESTMODE, 0
            elif j == I.P_DEC and self.key != ps:
                st, n = I.ST_NOKEY, 0
            else:
                if j != I.P_DEC:
                    E.trng = os.urandom(256)
                st, n = E.run(ps, j, bool(det))
                if st == 0 and j in (I.P_KEYGEN, I.P_LOAD):
                    self.key = ps
            self.out_len = n if st == 0 else 0
            self.q.append(b"MKG" + bytes([st]) + p[1:4] + b"\0" + p[4:6] + struct.pack(">HI", n, 0))
        elif p[:1] == b"R":
            o, n = struct.unpack(">HH", p[1:5])
            n = max(0, min(n, 1024, self.out_len - o))
            self.q.append(b"MKR\0" + struct.pack(">HH", o, n) + E.rd(0x1000 + o, n))

    def recv(self, timeout):
        return self.q.pop(0) if self.q else None


def demo(b, ps):
    from cryptography.hazmat.primitives.asymmetric import mlkem
    cls = {768: mlkem.MLKEM768PublicKey, 1024: mlkem.MLKEM1024PublicKey}[ps]
    ek, c1 = b.keygen(ps)
    print("board keygen ML-KEM-%d: ek %d bytes, %d clocks (%.0f us at 50 MHz)" % (ps, len(ek), c1, c1 / 50))
    K, c = cls.from_public_bytes(ek).encapsulate()
    print("PC (OpenSSL) encapsulated to it: c %d bytes" % len(c))
    Kb, c2 = b.decaps(ps, c)
    print("board decaps: %d clocks (%.0f us)" % (c2, c2 / 50))
    print("PC   K = %s\nboard K = %s\n%s" % (K.hex(), Kb.hex(), "MATCH" if K == Kb else "MISMATCH"))
    return K == Kb


def run_acvp(b):
    import acvp
    v = acvp.load()
    n = 0
    for t in v["keyGen"]:
        ek, _ = b.keygen(t["ps"], t["d"], t["z"])
        assert ek == t["ek"], ("keyGen", t["tc"])
        n += 1
    for t in v["encapDecap"]:
        ps = t["ps"]
        if t["fn"] == "encapsulation":
            K, c, _ = b.encaps(ps, t["ek"], t["m"])
            assert K == t["k"] and c == t["c"], ("encaps", t["tc"])
        elif t["fn"] == "decapsulation":
            b.load(ps, t["dk"])
            K, _ = b.decaps(ps, t["c"])
            assert K == t["k"], ("decaps", t["tc"])
        elif t["fn"] == "encapsulationKeyCheck":
            try:
                b.encaps(ps, t["ek"], bytes(32))
                ok = True
            except BoardError as e:
                assert e.status == 1
                ok = False
            assert ok == t["testPassed"], ("ek check", t["tc"])
        else:
            try:
                b.load(ps, t["dk"])
                ok = True
            except BoardError as e:
                assert e.status == 2
                ok = False
            assert ok == t["testPassed"], ("dk check", t["tc"])
        n += 1
    return n


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", default="192.168.7.10")
    ap.add_argument("--model", action="store_true", help="the Python model instead of a board")
    ap.add_argument("--set", type=int, default=768, choices=SETS)
    ap.add_argument("cmd", choices=["demo", "keygen", "encaps", "decaps", "acvp", "stats", "bench", "trng"])
    ap.add_argument("arg", nargs="?")
    a = ap.parse_args()
    b = Board(ModelLink() if a.model else UdpLink(a.board))
    if a.cmd == "demo":
        sys.exit(0 if demo(b, a.set) else 1)
    elif a.cmd == "keygen":
        ek, cyc = b.keygen(a.set)
        open(a.arg or "ek.bin", "wb").write(ek)
        print("ek -> %s (%d bytes), %d clocks" % (a.arg or "ek.bin", len(ek), cyc))
    elif a.cmd == "encaps":
        K, c, cyc = b.encaps(a.set, open(a.arg or "ek.bin", "rb").read())
        open("c.bin", "wb").write(c)
        print("c -> c.bin, K = %s, %d clocks" % (K.hex(), cyc))
    elif a.cmd == "decaps":
        K, cyc = b.decaps(a.set, open(a.arg or "c.bin", "rb").read())
        print("K = %s, %d clocks" % (K.hex(), cyc))
    elif a.cmd == "acvp":
        print("%d ACVP vectors match" % run_acvp(b))
    elif a.cmd == "stats":
        for k, v in b.stats().items():
            print("%-10s %d" % (k, v))
    elif a.cmd == "bench":
        b.bench(a.arg == "on")
        print("bench", a.arg)
    elif a.cmd == "trng":
        with open(a.arg or "trng.bin", "wb") as f:
            for _ in range(64):
                bits, raw = b.trng()
                f.write(raw)
                time.sleep(0.01)
        print("raw TRNG bytes -> %s (snapshots of the 256-byte buffer, 10 ms apart)" % (a.arg or "trng.bin"))


if __name__ == "__main__":
    main()

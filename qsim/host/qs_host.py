"""The PC side of the quantum computer simulator: reads an OpenQASM 2.0 circuit, sends it to the
board over UDP (port 28950, qsim/README.md "Protocol"), runs it and reads back the result: shots
(a histogram), the state's amplitudes, the probability of each qubit. The same runs go through the
bit-exact model without a board.

  python3 qs_host.py run examples/grover.qasm --shots 1024 [--board 192.168.7.10] [--fpg 30]
  python3 qs_host.py run examples/teleport.qasm --model        the model instead of the board
  python3 qs_host.py state examples/bell.qasm                   the amplitudes after the circuit
  python3 qs_host.py check examples/qft.qasm                    board vs model, amplitude by amplitude
  python3 qs_host.py demo grover --n 10 --fpg 20                Grover search, slowly, on the VGA
  python3 qs_host.py query                                      the counters
  python3 qs_host.py bench                                      gates per second vs qubits
"""
import argparse
import math
import os
import socket
import sys
import time
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import numpy as np        # noqa: E402

import qs_model as M      # noqa: E402
import qs_qasm as Q       # noqa: E402


class UdpLink:
    """the real board: a UDP socket"""

    def __init__(self, ip="192.168.7.10", port=M.PORT):
        self.addr = (ip, port)
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("", 0))

    def send(self, payload):
        self.s.sendto(payload, self.addr)

    def recv(self, timeout):
        self.s.settimeout(timeout)
        try:
            d, a = self.s.recvfrom(2048)
            return d
        except socket.timeout:
            return None


class Busy(Exception):
    pass


class Client:
    """the protocol over a link (UdpLink, or the simulated cable in qsim/dv/test_board.py)"""

    def __init__(self, link, timeout=2.0, tries=3):
        self.link = link
        self.timeout = timeout
        self.tries = tries
        self.got = []

    def _wait(self, kinds, timeout):
        t = time.monotonic() + timeout
        while time.monotonic() < t:
            d = self.link.recv(max(0.01, t - time.monotonic()))
            if d is None:
                continue
            if d[:2] in kinds:
                return d
            self.got.append(d)
        return None

    def ask(self, payload, kind=b"QS", timeout=None):
        """send, wait for a reply of that kind; a counters reply instead means busy"""
        for _ in range(self.tries):
            self.link.send(payload)
            d = self._wait((kind, b"QS"), timeout or self.timeout)
            if d is None:
                continue
            if d[:2] != kind:
                raise Busy(M.parse_stats(d))
            return d
        raise TimeoutError("no answer to %r" % payload[:1])

    def done(self, payload, timeout=120.0):
        """a request answered when it is done (N, Z, R, H): not retried (a retry would run it again)"""
        self.link.send(payload)
        d = self._wait((b"QS",), timeout)
        if d is None:
            raise TimeoutError("%r not done" % payload[:1])
        st = M.parse_stats(d)
        if st["busy"]:
            raise Busy(st)
        return st

    def query(self):
        return M.parse_stats(self.ask(b"Q"))

    def abort(self):
        return M.parse_stats(self.ask(b"X"))

    def seed(self, s):
        return M.parse_stats(self.ask(M.seed_dgram(s)))

    def set_n(self, n):
        return self.done(M.n_dgram(n))

    def zero(self):
        return self.done(b"Z")

    def load(self, inss, a=0):
        """each 'L' is answered once its instructions are in: wait for it before the next"""
        before = self.query()["loaded"]
        for k in range(0, len(inss), M.LMAX):
            st = M.parse_stats(self.ask(M.load_dgram(a + k, inss[k:k + M.LMAX])))
            if st["busy"]:
                raise Busy(st)
        if st["loaded"] - before != len(inss):
            raise IOError("board loaded %d of %d instructions" % (st["loaded"] - before, len(inss)))
        return st

    def run(self, a, n, fpg=0, timeout=600.0):
        return self.done(M.run_dgram(a, n, fpg), timeout)

    def shots(self, n, timeout=120.0):
        out = []
        for k in range(0, n, M.SHOTMAX):
            st = self.done(M.shots_dgram(min(M.SHOTMAX, n - k)), timeout)
            out += self.read_shots(min(M.SHOTMAX, n - k))
        return out

    def read_shots(self, n):
        out = []
        for a in range(0, n, M.BMAX):
            k = min(M.BMAX, n - a)
            i, v = M.parse_shots(self.ask(M.shotrd_dgram(a, k), b"QB"))
            assert i == a and len(v) == k
            out += v
        return out

    def amps(self, i0, cnt):
        out = []
        e = None
        for a in range(i0, i0 + cnt, M.AMAX):
            k = min(M.AMAX, i0 + cnt - a)
            i, e, v = M.parse_amps(self.ask(M.amp_dgram(a, k), b"QA"))
            assert i == a and len(v) == k
            out += v
        return e, out

    def marg(self):
        return M.parse_marg(self.ask(b"M", b"QM"))

    def circuit(self, c, nq=None, fpg=0, a=0):
        """load a circuit, reset to |0...0>, run it"""
        self.load(c.ins, a)
        self.set_n(nq or max(1, c.nq))
        return self.run(a, len(c.ins), fpg)


class ModelLink:
    """the bit-exact model behind the same protocol (no board)"""

    def __init__(self):
        self.sim = M.QSim()
        self.q = []
        self.n_dgram = self.n_bad = self.n_rep = 0
        self.frames = 0

    def stats(self):
        s = self.sim
        f = (s.nq << 8)
        w = [s.n_ins, s.n_pass, 0, f, s.creg, s.E & 0xFFFFFFFF, s.s_pend & 0xFFFFFFFF, self.n_dgram, self.n_bad,
             self.n_rep, s.n_shots, 0, 0, s.n_sat, getattr(self, "loaded", 0), s.rng]
        self.n_rep += 1
        import struct
        return b"QS" + struct.pack(">16I", *w)

    def send(self, p):
        import struct
        s = self.sim
        self.n_dgram += 1
        op = p[:1]
        if op == b"L":
            i, cnt = struct.unpack(">HB", p[2:5])
            s.load(i, [M.ins_from(p[6 + 44 * k:50 + 44 * k]) for k in range(cnt)])
            self.loaded = getattr(self, "loaded", 0) + cnt
        if op == b"N":
            s.set_nq(struct.unpack(">H", p[2:4])[0])
        elif op == b"Z":
            s.zero()
        elif op == b"R":
            i, n, fpg = struct.unpack(">HHB", p[2:7])
            s.run(i, n)
        elif op == b"H":
            s.shots(struct.unpack(">H", p[2:4])[0])
        elif op == b"E":
            v = struct.unpack(">I", p[2:6])[0]
            s.rng = M.seed_state(v)
        elif op == b"A":
            i, cnt = struct.unpack(">HB", p[2:5])
            self.q.append(b"QA" + struct.pack(">BHi", cnt, i, s.E) +
                          b"".join(struct.pack(">ii", int(s.re[k]), int(s.im[k])) for k in range(i, i + cnt)))
            return
        elif op == b"B":
            i, cnt = struct.unpack(">HB", p[2:5])
            self.q.append(b"QB" + struct.pack(">BH", cnt, i) + struct.pack(">%dH" % cnt, *s.shotbuf[i:i + cnt]))
            return
        elif op == b"M":
            self.q.append(b"QM" + struct.pack(">17Q", s.T, *s.M))
            return
        self.q.append(self.stats())

    def recv(self, timeout):
        return self.q.pop(0) if self.q else None


def histogram(shots, nq, top=16):
    c = Counter(shots)
    n = len(shots)
    out = []
    for k, v in c.most_common(top):
        out.append("  |%s>  %5d  %5.1f%%  %s" % (format(k, "0%db" % nq), v, 100.0 * v / n, "#" * int(50 * v / n)))
    return "\n".join(out)


def state_of(e, amps):
    a = np.array([complex(r, i) for r, i in amps])
    nrm = np.linalg.norm(a)
    return a / nrm if nrm else a


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["run", "state", "check", "demo", "query", "bench"])
    ap.add_argument("arg", nargs="?")
    ap.add_argument("--board", default="192.168.7.10")
    ap.add_argument("--model", action="store_true", help="the bit-exact model instead of the board")
    ap.add_argument("--shots", type=int, default=1024)
    ap.add_argument("--fpg", type=int, default=0, help="video frames between instructions (60 = 1 s)")
    ap.add_argument("--n", type=int, default=10)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    link = ModelLink() if a.model else UdpLink(a.board)
    c = Client(link)
    if a.cmd == "query":
        print(c.query())
        return
    if a.seed:
        c.seed(a.seed)
    if a.cmd == "bench":
        for nq in (4, 8, 10, 12, 14, 16):
            circ = Q.Circuit()
            circ.nq = nq
            for k in range(256):
                circ.g(Q.H, k % nq)
            c.load(circ.ins)
            c.set_n(nq)
            t = time.monotonic()
            st = c.run(0, 256)
            print("%2d qubits: %6d clocks a gate, %8.0f gates/s at 100 MHz" %
                  (nq, st["pass_clk"], 1e8 / max(1, st["pass_clk"])))
        return
    if a.cmd == "demo":
        name = a.arg or "grover"
        circ = Q.grover(a.n, (1 << a.n) // 3) if name == "grover" else Q.qft(a.n)
        print("%s on %d qubits: %d instructions" % (name, a.n, len(circ.ins)))
        st = c.circuit(circ, a.n, a.fpg or 15)
        print(histogram(c.shots(a.shots), a.n))
        return
    circ = Q.parse(open(a.arg).read())
    nq = max(1, circ.nq)
    rng0 = c.query()["rng"]                # the generator before the run, for check's model
    st = c.circuit(circ, nq, a.fpg)
    print("%d qubits, %d instructions, cbits %s, %d clocks" % (nq, len(circ.ins),
          format(st["creg"], "0%db" % max(1, circ.nc)), st["run_clk"]))
    if a.cmd == "run":
        print(histogram(c.shots(a.shots), nq))
        T, Ms = c.marg()
        print("P(qubit = 1): " + " ".join("%d:%.3f" % (q, Ms[q] / T) for q in range(nq)))
    elif a.cmd == "state":
        e, amps = c.amps(0, 1 << nq)
        for k, z in enumerate(state_of(e, amps)):
            if abs(z) > 1e-3:
                print("  |%s>  %+.4f %+.4fj   p %.4f" % (format(k, "0%db" % nq), z.real, z.imag, abs(z) ** 2))
    elif a.cmd == "check":
        e, amps = c.amps(0, 1 << nq)
        sim = M.QSim()
        sim.set_nq(nq)
        sim.rng = rng0                     # same draws, so measurements agree too
        sim.load(0, circ.ins)
        sim.run(0, len(circ.ins))
        want = [(int(sim.re[k]), int(sim.im[k])) for k in range(1 << nq)]
        bad = sum(1 for x, y in zip(amps, want) if x != y)
        print("board vs model: %d of %d amplitudes differ%s" % (bad, 1 << nq, "" if bad else " (bit exact)"))


if __name__ == "__main__":
    main()

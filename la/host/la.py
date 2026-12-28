#!/usr/bin/env python3
"""PC side of the on-chip logic analyzer (la/rtl, docs/learn/60-logic-analyzer.md).

Arms a capture on the board over the USB-UART, waits for the trigger, reads the entries back
and writes a VCD that GTKWave (or any VCD viewer) opens. The signal names come from the chip.

  python3 la/host/la.py --port COM6 info
  python3 la/host/la.py --port COM6 capture -t "cpu_addr==0x0040 & fetch" --pre 256 -o cap.vcd
  python3 la/host/la.py --port COM6 capture -t "frame:rise" --rle --ignore aud -o frames.vcd
  python3 la/host/la.py --port COM6 capture --now -o now.vcd     (trigger at once)

Trigger terms, joined by '&' (all must hold in the same sample):
  name==V  name=V   bits equal V: decimal, 0x.. or 0b..; x or ? in hex/binary = don't care
  name     !name    a 1-bit signal high / low (wider: all ones / all zeros)
  name:rise  name:fall  name:change    edges since the sample before (rise/fall: 1-bit)
  name[3]  name[7:4]==5               bit slices work in all forms
-t is comparator A, -b comparator B; --then: B after A; --or: A or B. --count N: the N-th time.
--ext: the design's external trigger input too. --rle: an entry only when something changes
(--ignore NAMES: changes of these don't count). --div N: every N-th sample tick.

Sharing the UART: if the design uses the same USB-UART (SHARE=1 builds), this program takes
the line with a serial break and gives it back ('x') when done; the design's own PC program
must not have the port open meanwhile. --keep: don't give it back.
"""
import argparse
import re
import socket
import sys
import time

VERSION = 1


# ---------------------------------------------------------------------------------------------
# transports: a real serial port, or a simulation (la/dv/tb/la_sock.c) over TCP
# ---------------------------------------------------------------------------------------------
class SerialTransport:
    def __init__(self, port, baud):
        import serial  # pyserial
        self.s = serial.Serial(port, baud, timeout=0.05)
        self.timescale = 1.0

    def write(self, b):
        self.s.write(bytes(b))

    def read(self, n, timeout):
        out = bytearray()
        end = time.time() + timeout
        while len(out) < n and time.time() < end:
            out += self.s.read(n - len(out))
        return bytes(out)

    def send_break(self):
        self.s.send_break(0.005)        # 5 ms: >= 20 bit times down to 4800 baud

    def drain(self, quiet, limit=2.0):
        """Read and drop bytes until the line has been quiet for `quiet` seconds (at most `limit`
        seconds: a line that never goes quiet is not the analyzer's, and the next command says so)."""
        end, stop = time.time() + quiet, time.time() + max(limit, 2 * quiet)
        while time.time() < min(end, stop):
            if self.s.read(4096):
                end = time.time() + quiet

    def close(self):
        self.s.close()


class SimTransport:
    """The simulation's UART pins over a TCP socket: bytes as they are, 0xFE 0x00 = a 0xFE byte,
    0xFE 0x01 = a serial break. Simulations run far slower than real time: timeouts scale."""
    def __init__(self, host, port, timescale=200.0, connect_timeout=60):
        end = time.time() + connect_timeout
        while True:
            try:
                self.s = socket.create_connection((host, port), timeout=5)
                break
            except OSError:
                if time.time() > end:
                    raise
                time.sleep(0.2)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.timescale = timescale
        self.buf = bytearray()

    def write(self, b):
        self.s.sendall(bytes(b).replace(b"\xfe", b"\xfe\x00"))

    def read(self, n, timeout):
        end = time.time() + timeout * self.timescale
        while len(self.buf) < n and time.time() < end:
            self.s.settimeout(max(0.01, min(1.0, end - time.time())))
            try:
                d = self.s.recv(65536)
            except socket.timeout:
                continue
            if not d:
                break
            self.buf += d
        out = bytes(self.buf[:n])
        del self.buf[:n]
        return out

    def send_break(self):
        self.s.sendall(b"\xfe\x01")

    def drain(self, quiet, limit=2.0):
        q = min(quiet * self.timescale, 3.0) / self.timescale
        stop = time.time() + max(limit, 2 * quiet) * self.timescale
        while self.read(65536, q) and time.time() < stop:
            pass

    def close(self):
        self.s.close()


# ---------------------------------------------------------------------------------------------
# the analyzer
# ---------------------------------------------------------------------------------------------
class LAError(Exception):
    pass


class Signal:
    def __init__(self, name, lsb, width):
        self.name, self.lsb, self.width = name, lsb, width


def parse_meta(meta, width):
    """'clk=100000000 rate=4194304 sig=a:16,b:8' -> dict, [Signal] covering all `width` bits."""
    kv = dict(t.split("=", 1) for t in meta.split() if "=" in t)
    sigs, bit = [], 0
    for item in filter(None, kv.get("sig", "").split(",")):
        name, w = item.rsplit(":", 1)
        sigs.append(Signal(name, bit, int(w)))
        bit += int(w)
    if bit > width:
        raise LAError(f"META names {bit} bits, the analyzer has {width}")
    for b in range(bit, width):
        sigs.append(Signal(f"p{b}", b, 1))
    return kv, sigs


class Analyzer:
    def __init__(self, transport, share=True, timeout=2.0):
        self.t = transport
        self.share = share
        self.timeout = timeout
        self.W = self.TSW = self.AW = None

    # ---- link
    def _cmd(self, b, n, what):
        self.t.write(b)
        r = self.t.read(n, self.timeout)
        if len(r) < 1:
            raise LAError(f"{what}: no reply")
        if r[:1] == b"B":
            raise LAError(f"{what}: busy (a capture is running, or not capturing)")
        if r[:1] in (b"E", b"?"):
            raise LAError(f"{what}: refused ({r[:1].decode()})")
        if len(r) < n:
            raise LAError(f"{what}: short reply {r!r}")
        return r

    def connect(self):
        """Take the line (serial break), read what the chip is and its signal names."""
        if self.share:
            self.t.send_break()
            time.sleep(0.01)
        self.t.drain(0.05)
        r = self._cmd(b"i", 8, "info")
        if r[0:1] != b"I" or r[1] != VERSION:
            raise LAError(f"not a logic analyzer (or another version): {r!r}")
        self.W = r[2] | r[3] << 8
        self.TSW, self.AW = r[4], r[5]
        mlen = r[6] | r[7] << 8
        meta = self.t.read(mlen, self.timeout + mlen * 1e-4)
        if len(meta) != mlen:
            raise LAError("info: META cut short")
        self.meta = meta.decode("ascii", "replace")
        self.kv, self.sigs = parse_meta(self.meta, self.W)
        self.EB = (self.W + self.TSW + 7) // 8
        self.depth = 1 << self.AW
        return self

    def release(self):
        if self.share:
            self._cmd(b"x", 1, "release")

    def wreg(self, a, v):
        self._cmd(bytes([ord("w"), a]) + (v & 0xFFFFFFFF).to_bytes(4, "little"), 1, f"write {a:#x}")

    def rreg(self, a):
        r = self._cmd(bytes([ord("r"), a]), 5, f"read {a:#x}")
        return int.from_bytes(r[1:5], "little")

    def wwide(self, group, v):
        for w in range((self.W + 31) // 32):
            self.wreg(group << 4 | w, (v >> (32 * w)) & 0xFFFFFFFF)

    def status(self):
        return self._cmd(b"s", 2, "status")[1]

    def arm(self):
        self._cmd(b"a", 1, "arm")

    def force(self):
        self._cmd(b"f", 1, "force")

    def halt(self):
        self._cmd(b"h", 1, "halt")

    # ---- configuration
    def sig(self, name):
        for s in self.sigs:
            if s.name == name:
                return s
        raise LAError(f"no signal '{name}' (have: {', '.join(s.name for s in self.sigs)})")

    def configure(self, a=None, b=None, comb="a", count=0, pre=None, div=0, rle=False,
                  ext=False, ignore=()):
        """a, b: trigger expressions (or (mask, val, edge) tuples). comb: a | or | then | none."""
        ta = self.trigger(a) if isinstance(a, str) or a is None else a
        tb = self.trigger(b) if isinstance(b, str) or b is None else b
        c = {"a": 0, "or": 1, "then": 2, "none": 3}[comb]
        if a is None and comb == "a":
            c = 3
        chg = (1 << self.W) - 1
        for n in ignore:
            s = self.sig(n)
            chg &= ~(((1 << s.width) - 1) << s.lsb)
        self.cfg = dict(comb=c, ext=ext, rle=rle, pre=self.depth // 2 if pre is None else pre,
                        count=count, div=div, a=ta, b=tb, chg=chg)
        self.wreg(0x00, c | (4 if ext else 0) | (8 if rle else 0))
        self.wreg(0x01, self.cfg["pre"])
        self.wreg(0x02, count)
        self.wreg(0x03, div)
        for g, v in zip(range(1, 8), ta + tb + (chg,)):
            self.wwide(g, v)

    def trigger(self, expr):
        """Expression -> (mask, value, edge) over the probe bits."""
        mask = val = edge = 0
        if not expr:
            return (0, 0, 0)
        for term in filter(None, (t.strip() for t in re.split(r"&+|\band\b", expr))):
            m = re.fullmatch(r"(!?)([A-Za-z_][\w.$]*)(?:\[(\d+)(?::(\d+))?\])?"
                             r"(?::(rise|fall|change)|\s*==?\s*(\S+))?", term)
            if not m:
                raise LAError(f"can't read trigger term '{term}'")
            neg, name, hi, lo, ed, v = m.groups()
            s = self.sig(name)
            if hi is None:
                lsb, w = s.lsb, s.width
            else:
                h, l = int(hi), int(lo if lo is not None else hi)
                if not (0 <= l <= h < s.width):
                    raise LAError(f"'{term}': bits out of range (width {s.width})")
                lsb, w = s.lsb + l, h - l + 1
            full = (1 << w) - 1
            if ed:
                if ed != "change" and w != 1:
                    raise LAError(f"'{term}': rise/fall need one bit")
                edge |= full << lsb
                if ed == "rise":
                    mask |= 1 << lsb
                    val |= 1 << lsb
                elif ed == "fall":
                    mask |= 1 << lsb
                continue
            if v is None:
                tm, tv = full, (0 if neg else full)
            else:
                if neg:
                    raise LAError(f"'{term}': '!' goes with a bare name")
                tm, tv = parse_value(v, w)
            mask |= tm << lsb
            val |= tv << lsb
        return (mask, val, edge)

    # ---- capture
    def wait(self, timeout=None, poll=0.05):
        """Until the capture ends. Returns the status byte; None on timeout (still running)."""
        end = None if timeout is None else time.time() + timeout * self.t.timescale
        while True:
            st = self.status()
            if not st & 1:
                return st
            if end is not None and time.time() > end:
                return None
            time.sleep(poll)

    def dump(self):
        """-> (entries [(delta, value)], trigger index or None)."""
        r = self._cmd(b"d", 7, "dump")
        if r[0:1] != b"D":
            raise LAError(f"dump: bad reply {r!r}")
        n = int.from_bytes(r[1:4], "little")
        trig = int.from_bytes(r[4:7], "little")
        nbytes = n * self.EB
        data = self.t.read(nbytes + 1, self.timeout + nbytes * 2e-5)
        if len(data) != nbytes + 1:
            raise LAError(f"dump: got {len(data)} of {nbytes + 1} bytes")
        if sum(data[:-1]) & 0xFF != data[-1]:
            raise LAError("dump: checksum mismatch")
        ents = []
        for i in range(n):
            e = int.from_bytes(data[i * self.EB:(i + 1) * self.EB], "little")
            ents.append((e >> self.W, e & ((1 << self.W) - 1)))
        return ents, (trig if trig < n else None)

    def capture(self, now=False, timeout=None, **cfg):
        self.configure(**cfg)
        self.arm()
        if now:
            self.force()
        st = self.wait(timeout)
        if st is None:
            self.halt()
            self.wait()
        return self.dump()

    # ---- output
    def period(self):
        """Seconds per sample tick."""
        clk = float(self.kv.get("clk", 100e6))
        rate = float(self.kv.get("rate", clk))
        return (self.cfg.get("div", 0) + 1) / rate

    def write_vcd(self, path, ents, trig, date=None):
        write_vcd(path, self.sigs, ents, trig, self.period(), self.meta, date)


def parse_value(v, w):
    """'0x1x', '0b10x1', '12' -> (mask, value) of width w."""
    v = v.lower().replace("_", "")
    if v.startswith(("0x", "0b")):
        base, digs = (16, 4) if v[1] == "x" else (2, 1)
        m = val = 0
        for ch in v[2:]:
            m <<= digs
            val <<= digs
            if ch in "x?":
                continue
            d = int(ch, base)
            m |= (1 << digs) - 1
            val |= d
    else:
        val, m = int(v), (1 << w) - 1
    full = (1 << w) - 1
    if val & ~full:
        raise LAError(f"value {v} doesn't fit in {w} bits")
    return m & full, val & full


def write_vcd(path, sigs, ents, trig, period, meta="", date=None):
    """VCD: one var per signal plus la_trigger (high on the trigger entry); time 0 = the first
    entry, 1 ps units."""
    ids = {}

    def ident(i):
        s = ""
        i += 1
        while i:
            i, r = divmod(i - 1, 94)
            s += chr(33 + r)
        return s
    with open(path, "w") as f:
        f.write(f"$date {date or time.ctime()} $end\n$version la.py {VERSION} $end\n")
        f.write(f"$comment {meta} $end\n$timescale 1ps $end\n$scope module la $end\n")
        for i, s in enumerate(sigs):
            ids[s.name] = ident(i)
            f.write(f"$var wire {s.width} {ids[s.name]} {s.name} $end\n")
        tid = ident(len(sigs))
        f.write(f"$var wire 1 {tid} la_trigger $end\n$upscope $end\n$enddefinitions $end\n")
        tick, last = 0, {}
        for i, (d, v) in enumerate(ents):
            if i:
                tick += d
            f.write(f"#{round(tick * period * 1e12)}\n")
            for s in sigs:
                x = (v >> s.lsb) & ((1 << s.width) - 1)
                if last.get(s.name) != x:
                    f.write(f"b{x:b} {ids[s.name]}\n" if s.width > 1 else f"{x}{ids[s.name]}\n")
                    last[s.name] = x
            t = 1 if i == trig else 0
            if last.get(tid) != t:
                f.write(f"{t}{tid}\n")
                last[tid] = t
        if ents:
            f.write(f"#{round((tick + 1) * period * 1e12)}\n")


# ---------------------------------------------------------------------------------------------
def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--port", help="serial port (COM6, /dev/ttyUSB1)")
    p.add_argument("--baud", type=int, default=1_000_000)
    p.add_argument("--sim", help="host:port of a simulation instead of a serial port")
    p.add_argument("--no-share", action="store_true", help="the analyzer has its own UART (SHARE=0)")
    p.add_argument("--keep", action="store_true", help="keep the line (don't give it back)")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("info", help="what the chip has: widths, depth, signal names")
    c = sub.add_parser("capture", help="arm, wait, dump to a VCD")
    c.add_argument("-t", "--trigger", help="comparator A")
    c.add_argument("-b", "--trigger-b", help="comparator B")
    g = c.add_mutually_exclusive_group()
    g.add_argument("--then", action="store_true", help="trigger on B after A")
    g.add_argument("--or", dest="orr", action="store_true", help="trigger on A or B")
    c.add_argument("--count", type=int, default=1, help="trigger on the N-th match (default 1)")
    c.add_argument("--pre", type=int, help="entries before the trigger (default half the depth)")
    c.add_argument("--div", type=int, default=1, help="keep every N-th sample (default 1)")
    c.add_argument("--rle", action="store_true", help="entries only on changes")
    c.add_argument("--ignore", default="", help="RLE: signals whose changes don't count")
    c.add_argument("--ext", action="store_true", help="external trigger input too")
    c.add_argument("--now", action="store_true", help="trigger at once")
    c.add_argument("--timeout", type=float, help="give up waiting after this many seconds (halt)")
    c.add_argument("-o", "--out", default="la.vcd")
    a = p.parse_args(argv)
    if a.sim:
        h, pt = a.sim.rsplit(":", 1)
        t = SimTransport(h, int(pt))
    elif a.port:
        t = SerialTransport(a.port, a.baud)
    else:
        p.error("--port or --sim")
    la = Analyzer(t, share=not a.no_share)
    try:
        la.connect()
        if a.cmd == "info":
            print(f"probes {la.W} bits, {la.depth} entries, delta {la.TSW} bits")
            print(f"meta: {la.meta}")
            for s in la.sigs:
                print(f"  {s.name:24s} bits {s.lsb + s.width - 1}:{s.lsb}")
        else:
            comb = "then" if a.then else "or" if a.orr else ("a" if a.trigger else "none")
            ents, trig = la.capture(now=a.now, timeout=a.timeout, a=a.trigger, b=a.trigger_b,
                                    comb=comb, count=a.count - 1, pre=a.pre, div=a.div - 1,
                                    rle=a.rle, ext=a.ext,
                                    ignore=[n for n in a.ignore.split(",") if n])
            la.write_vcd(a.out, ents, trig)
            print(f"{len(ents)} entries, trigger at {trig}, -> {a.out}")
    finally:
        if not a.keep:
            try:
                la.release()
            except LAError as e:
                print(f"release: {e}", file=sys.stderr)
        t.close()


if __name__ == "__main__":
    main()

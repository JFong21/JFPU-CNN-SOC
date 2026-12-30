#!/usr/bin/env python3
"""A small memcached client over UDP (Python standard library only), for the hardware memcached
server on the board (kvs/, guide 76) or any memcached started with -U.

    kv_client.py [--host 192.168.7.10] [--port 11211] set <key> <value> [--exptime N] [--flags N]
    kv_client.py get <key> [<key> ...]          (also: gets, delete, incr, decr, touch)
    kv_client.py stats | version | flush_all
    kv_client.py raw 'any command line\\r\\n...'  (the text as it is, answer printed as it comes)
    kv_client.py bench [--n 2000] [--size 32]   (one request at a time: latency and requests/s)

memcached's UDP frame: every request datagram starts with 8 bytes {request ID, sequence number 0,
total datagrams 1, 0}; the answer comes in one or more datagrams carrying the same request ID
and their own sequence numbers and total. UDP can lose a datagram, so a request that gets no
complete answer in `timeout` seconds is sent again (with a new request ID) `retries` times.
The server keeps nothing about a client between requests: a client that restarts (new port,
request IDs from 0 again) is answered like any other.
"""
import argparse
import os
import random
import socket
import struct
import sys
import time


class Error(Exception):
    pass


class Client:
    def __init__(self, host="192.168.7.10", port=11211, timeout=1.0, retries=3, bind=None):
        self.addr = (host, port)
        self.timeout, self.retries = timeout, retries
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if bind:
            self.s.bind(bind)
        self.rid = random.randrange(65536)

    def close(self):
        self.s.close()

    def request(self, text, expect=True, settle=0.0):
        """send one request datagram (text: whole command lines with their data); -> the answer
        bytes (all its datagrams in order), or b"" when expect is False (noreply).
        settle: after the answer looks complete, keep listening this long for more datagrams with
        the same request ID: memcached 1.6 itself sends a get's END, or the answers to several
        commands in one request, as separate datagrams each labelled "0 of 1"."""
        if len(text) + 8 > 1472:
            raise Error("a request must fit in one datagram (1464 bytes of text)")
        for attempt in range(self.retries + 1):
            self.rid = (self.rid + 1) & 0xFFFF
            self.s.sendto(struct.pack(">HHHH", self.rid, 0, 1, 0) + text, self.addr)
            if not expect:
                return b""
            parts, total, done = [], None, None
            t_end = time.monotonic() + self.timeout
            while True:
                if done is None and total is not None and len({q for q, _ in parts}) == total:
                    done = time.monotonic()
                    t_end = done + settle
                left = t_end - time.monotonic()
                if left <= 0:
                    break
                self.s.settimeout(left)
                try:
                    d, _ = self.s.recvfrom(65536)
                except socket.timeout:
                    break
                if len(d) < 8:
                    continue
                rid, seq, tot, _ = struct.unpack(">HHHH", d[:8])
                if rid != self.rid:
                    continue                 # a late answer to an earlier try
                total = tot
                parts.append((seq, d[8:]))
            if done is not None:
                return b"".join(p for _, p in sorted(parts, key=lambda x: x[0]))
        raise Error("no answer from %s:%d" % self.addr)

    # ---- commands ---------------------------------------------------------------------------
    def set(self, key, value, exptime=0, flags=0, cmd=b"set", noreply=False):
        nr = b" noreply" if noreply else b""
        r = self.request(b"%s %s %d %d %d%s\r\n%s\r\n" % (cmd, key, flags, exptime, len(value), nr, value),
                         expect=not noreply)
        return r.strip() if r else None

    def add(self, key, value, **kw):
        return self.set(key, value, cmd=b"add", **kw)

    def replace(self, key, value, **kw):
        return self.set(key, value, cmd=b"replace", **kw)

    def get_multi(self, keys, cmd=b"get"):
        """-> {key: (value, flags, cas or None)}"""
        r = self.request(b"%s %s\r\n" % (cmd, b" ".join(keys)))
        out, i = {}, 0
        while True:
            j = r.index(b"\r\n", i)
            line = r[i:j].split(b" ")
            if line[0] == b"END":
                return out
            if line[0] != b"VALUE":
                raise Error(r[i:j].decode(errors="replace"))
            n = int(line[3])
            out[line[1]] = (r[j + 2:j + 2 + n], int(line[2]), int(line[4]) if len(line) > 4 else None)
            i = j + 2 + n + 2

    def get(self, key):
        v = self.get_multi([key]).get(key)
        return v[0] if v else None

    def gets(self, key):
        v = self.get_multi([key], b"gets").get(key)
        return (v[0], v[2]) if v else (None, None)

    def cas(self, key, value, cas, exptime=0, flags=0):
        return self.request(b"cas %s %d %d %d %d\r\n%s\r\n" % (key, flags, exptime, len(value), cas, value)).strip()

    def delete(self, key):
        return self.request(b"delete %s\r\n" % key).strip()

    def incr(self, key, by=1, cmd=b"incr"):
        r = self.request(b"%s %s %d\r\n" % (cmd, key, by)).strip()
        return int(r) if r.isdigit() else r

    def decr(self, key, by=1):
        return self.incr(key, by, b"decr")

    def touch(self, key, exptime):
        return self.request(b"touch %s %d\r\n" % (key, exptime)).strip()

    def stats(self):
        r = self.request(b"stats\r\n")
        return {l.split(b" ")[1].decode(): l.split(b" ", 2)[2].decode()
                for l in r.split(b"\r\n") if l.startswith(b"STAT ")}

    def version(self):
        return self.request(b"version\r\n").strip()

    def flush_all(self, delay=0):
        return self.request(b"flush_all %d\r\n" % delay if delay else b"flush_all\r\n").strip()


def bench(c, n, size):
    """one request at a time: round-trip times of get hits and sets"""
    val = os.urandom(size // 2).hex().encode()[:size]
    c.set(b"bench:key", val)
    for kind in ("get", "set"):
        t = []
        for i in range(n):
            t0 = time.perf_counter()
            if kind == "get":
                assert c.get(b"bench:key") == val
            else:
                assert c.set(b"bench:%d" % (i % 100), val) == b"STORED"
            t.append(time.perf_counter() - t0)
        t.sort()
        print("%-4s %d x %d-byte values: median %.1f us, 99%% %.1f us, %.0f requests/s one at a time" % (
            kind, n, size, 1e6 * t[len(t) // 2], 1e6 * t[int(len(t) * 0.99)], n / sum(t)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--host", default="192.168.7.10")
    ap.add_argument("--port", type=int, default=11211)
    ap.add_argument("--timeout", type=float, default=1.0)
    ap.add_argument("--exptime", type=int, default=0)
    ap.add_argument("--flags", type=int, default=0)
    ap.add_argument("--n", type=int, default=2000)
    ap.add_argument("--size", type=int, default=32)
    ap.add_argument("cmd")
    ap.add_argument("args", nargs="*")
    a = ap.parse_args()
    c = Client(a.host, a.port, a.timeout)
    b = [x.encode() for x in a.args]
    try:
        if a.cmd in ("set", "add", "replace"):
            print(getattr(c, a.cmd)(b[0], b[1], exptime=a.exptime, flags=a.flags).decode())
        elif a.cmd in ("get", "gets"):
            for k, (v, f, cas) in c.get_multi(b, a.cmd.encode()).items():
                print("%s flags=%d%s: %r" % (k.decode(), f, "" if cas is None else " cas=%d" % cas, v))
        elif a.cmd in ("delete",):
            print(c.delete(b[0]).decode())
        elif a.cmd in ("incr", "decr"):
            print(getattr(c, a.cmd)(b[0], int(b[1]) if len(b) > 1 else 1))
        elif a.cmd == "touch":
            print(c.touch(b[0], int(b[1])).decode())
        elif a.cmd == "stats":
            for k, v in c.stats().items():
                print("%-20s %s" % (k, v))
        elif a.cmd == "version":
            print(c.version().decode())
        elif a.cmd == "flush_all":
            print(c.flush_all(int(b[0]) if b else 0).decode())
        elif a.cmd == "raw":
            sys.stdout.write(c.request(b[0].decode("unicode_escape").encode("latin-1")).decode("latin-1"))
        elif a.cmd == "bench":
            bench(c, a.n, a.size)
        else:
            ap.error("unknown command " + a.cmd)
    except Error as e:
        sys.exit("kv_client: %s" % e)


if __name__ == "__main__":
    main()

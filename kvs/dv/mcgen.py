"""Random memcached text-protocol traffic, for the tests against real memcached (test_memcached.py)
and against the RTL (test_kvs.py). Every datagram is a list of commands, each a bytes line (with
its data block, if any); `quirky` adds the corner cases (odd numbers, bad data chunks, too-long
keys, wrong token counts, noreply on errors) whose answers memcached 1.6.24 gives in its own way.
"""
import random

KEYS = [b"k%d" % i for i in range(12)] + [b"user:1000:profile", b"x" * 250, b"a", b"Z9"]
NUMS = [b"0", b"1", b"5", b"10", b"99", b"123456", b"4294967295", b"18446744073709551615",
        b"18446744073709551614", b"9223372036854775807", b"07", b"+3"]
QNUMS = [b"-1", b"-0", b"4294967296", b"18446744073709551616", b"2147483648", b"-2147483648",
         b"1x", b"x", b"", b"+", b"-", b"99999999999", b"\t5", b"5\t", b"00000000000000000000000001"]


class Gen:
    def __init__(self, seed, quirky=True, max_vlen=200, keys=None, exptimes=(b"0", b"0", b"1000", b"-1"),
                 flush=1.0):
        self.r = random.Random(seed)
        self.quirky = quirky
        self.max_vlen = max_vlen
        self.keys = keys or KEYS
        self.exptimes = exptimes
        self.flush = flush            # the share of flush_all picks kept (the rest become sets)

    def key(self):
        r = self.r
        if self.quirky and r.random() < 0.02:
            return b"y" * 251
        return r.choice(self.keys)

    def num(self, good=(b"0", b"1", b"7", b"42", b"65535")):
        r = self.r
        if self.quirky and r.random() < 0.08:
            return r.choice(QNUMS)
        if r.random() < 0.15:
            return r.choice(NUMS)
        return r.choice(good)

    def value(self):
        r = self.r
        n = r.choice([0, 1, 2, 3, 8, 20, r.randrange(self.max_vlen + 1)])
        kind = r.random()
        if kind < 0.3:
            return str(r.randrange(10 ** r.randrange(1, 21))).encode()[:max(n, 1)] if n else b""
        if kind < 0.4:
            return r.choice([b" 12", b"+12", b"12 ", b"-5", b"-0", b"18446744073709551615",
                             b"18446744073709551616", b"12x", b" x", b"0", b"9", b"99"])
        v = bytes(r.randrange(256) for _ in range(n))
        if v and all(b in b" \t\n\v\f\r" for b in v):
            v = b"q" + v      # memcached's incr reads past an all-whitespace value (undefined)
        return v

    def command(self):
        r = self.r
        q = self.quirky
        nr = b" noreply" if r.random() < 0.12 else b""
        op = r.choice(["get", "get", "gets", "set", "set", "set", "add", "replace", "append",
                       "prepend", "cas", "incr", "decr", "delete", "touch", "gat", "gats",
                       "flush", "misc"])
        if op == "flush" and r.random() >= self.flush:
            op = "set"
        if op in ("get", "gets"):
            return b"%s %s\r\n" % (op.encode(), b" ".join(self.key() for _ in range(r.choice([1, 1, 2, 3, 5]))))
        if op in ("gat", "gats"):
            return b"%s %s %s\r\n" % (op.encode(), r.choice(self.exptimes), b" ".join(self.key() for _ in range(r.choice([1, 2, 3]))))
        if op in ("set", "add", "replace", "append", "prepend", "cas"):
            v = self.value()
            ln = b"%d" % len(v)
            if q and r.random() < 0.05:
                ln = r.choice([b"%d" % (len(v) + 1), b"%d" % max(len(v) - 1, 0), self.num()])
            flags = self.num() if r.random() < 0.3 else b"%d" % r.choice([0, 0, 1, 7, 65535, 4294967295])
            ex = r.choice(self.exptimes) if not (q and r.random() < 0.05) else self.num()
            cas = b""
            if op == "cas":
                cas = b" " + (self.num() if r.random() < 0.3 else b"%d" % r.randrange(1, 60))
            line = b"%s %s %s %s %s%s%s\r\n" % (op.encode(), self.key(), flags, ex, ln, cas, nr)
            if q and r.random() < 0.03:
                line = b"%s %s %s\r\n" % (op.encode(), self.key(), flags)       # wrong token count
            tail = b"\r\n" if not (q and r.random() < 0.04) else r.choice([b"\n", b"xx", b"\r\r\n", b""])
            return line + v + tail
        if op in ("incr", "decr"):
            return b"%s %s %s%s\r\n" % (op.encode(), self.key(), self.num(), nr)
        if op == "delete":
            extra = r.choice([b"", b"", b"", b" 0", b" 1"]) if q else b""
            return b"delete %s%s%s\r\n" % (self.key(), extra, nr)
        if op == "touch":
            return b"touch %s %s%s\r\n" % (self.key(), r.choice(self.exptimes), nr)
        if op == "flush":
            return r.choice([b"flush_all\r\n", b"flush_all 0\r\n", b"flush_all noreply\r\n",
                             b"flush_all x\r\n", b"flush_all -5\r\n"])
        return r.choice([b"version\r\n", b"verbosity 1\r\n", b"verbosity 1 noreply\r\n", b"bogus\r\n",
                         b"\r\n", b"get\r\n", b"delete\r\n", b"set a 0 0\r\n", b"incr a\r\n",
                         b"touch a\r\n", b"stats x\r\n", b"verbosity\r\n", b"verbosity x\r\n",
                         b"get  k1   k2  \r\n", b"set  k3  0  0  1\r\nq\r\n", b"gets k1\nget k2\n"])

    def datagram(self, limit=1300):
        cmds = []
        size = 0
        for _ in range(self.r.choice([1, 1, 2, 3, 4])):
            c = self.command()
            if size + len(c) > limit:
                break
            cmds.append(c)
            size += len(c)
        return b"".join(cmds) or b"version\r\n"

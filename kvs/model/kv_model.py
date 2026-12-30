"""Reference model of the hardware key-value store (kvs/): a memcached server in RTL, no CPU.
It is the specification: for the same request datagrams (and the same clock in seconds) the RTL
must send the same response datagrams, byte for byte, and leave the same bytes in DDR2.

Transport: memcached's UDP protocol (memcached/doc/protocol.txt, "UDP protocol"). A request is
one datagram to port 11211: an 8-byte frame header (request ID 2, sequence number 2, total
datagrams 2, reserved 2, big-endian) and then text commands. Only single-datagram requests are
accepted (total must be 1, as memcached does); the sequence number and reserved field are
ignored. All responses to one datagram's commands form one byte stream, cut into datagrams of
at most 1400 bytes (memcached's UDP_MAX_PAYLOAD_SIZE), each with the request's ID, its sequence
number 0..n-1 and the total n. (memcached 1.6 itself labels every datagram "0 of 1"; a client
that concatenates payloads sees the same bytes from both.)

Commands (memcached 1.6.24's text protocol, matched byte for byte, quirks included):
  get|gets <key>*            gat|gats <exptime> <key>*      touch <key> <exptime> [noreply]
  set|add|replace|append|prepend <key> <flags> <exptime> <bytes> [noreply]\\r\\n<data>\\r\\n
  cas <key> <flags> <exptime> <bytes> <cas unique> [noreply]\\r\\n<data>\\r\\n
  incr|decr <key> <delta> [noreply]     delete <key> [0] [noreply]
  flush_all [delay] [noreply]   version   verbosity <n> [noreply]   stats   quit
Anything else (meta commands, stats with arguments, slabs, lru, ...) answers ERROR, except a
line whose last token starts with "HTTP/" (a web browser), which stops the datagram silently.
See docs/learn/76-key-value-store.md for where this differs from memcached (item size, memory
layout, eviction, stats).

Lines end at '\\n' (a '\\r' right before it is dropped; a NUL byte cuts the line short, as
memcached reads it as a C string) and split on spaces (runs of spaces count
as one). Numbers follow C's strtoull/strtol as memcached's safe_strto* use them (leading
whitespace, sign, ERANGE, the "negative unsigned" check, and the silent truncation to 32 bits of
flags, exptime and bytes): see parse_num().

Memory (DDR2, 16-byte words; byte i of a word is bits 8i+7..8i):
  words 0 .. 2^HB-1           the index: 2^HB buckets of 4 entries x 32 bits (entry e = bytes 4e..4e+3)
                              entry: bit 31 valid, 30..23 tag, 22..0 the item's word address
  words 2^HB ..               NPAGES pages of 2^PW words, each carved into one slab class's slots
  item (slot)                 word 0: hash A (CRC-32), hash B (CRC-32C), exptime, flags
                              word 1: cas (8 bytes), value length (2), key length (1), class (1),
                                      live (1), ref (1), 0 (2)
                              then the key, then the value, then zero padding to the word
Classes: slots of 64, 96, 128, 192, 256, 384, 512, 768, 1024, 1536, 2048 bytes (growth 1.5,
like memcached's slab classes with -f 1.5). An item is 32 + key + value bytes and goes in the
smallest class it fits; one bigger than 2048 is "too large".

Index (two-choice, 4-way set associative hashing, no chains): key K has hash A = CRC-32(K),
hash B = CRC-32C(K), tag = A[31:24], buckets b1 = A mod 2^HB and b2 = B mod 2^HB (b1 ^ 1 if
they collide). A lookup reads both buckets and checks the entries whose tag matches, b1's
entries 0..3 then b2's, by reading the item and comparing the whole key. A key is in the index
at most once. A new key takes the first free entry (b1 first); when all 8 are taken, the
entry `victim` (a 3-bit counter, b1 0..3 then b2 0..3, advanced each time) is evicted.

Allocation, per class (memcached-like slab pages, CLOCK instead of LRU):
  1. carve the next slot of the class's current page;
  2. else take the next free page (pages are never given back);
  3. else sweep: the class's clock hand walks its slots (pages in address order, wrapping).
     A dead slot is taken. A live expired or flushed item is unlinked and taken (reclaimed).
     A live item with ref set has ref cleared and is passed over, at most SWEEP-1 times in one
     allocation; otherwise (ref clear, or the SWEEP-th candidate) it is evicted and taken.
     The slot `protect` (the old item of an append/prepend/incr) is always passed over.
  4. a class with no pages at all when the pool is empty: out of memory.
A get, gat or touch that hits sets ref (a 1-byte write, only when it was clear). A new item
starts with ref clear: it sits just behind the hand, so it is the last the hand reaches.

Time: `now` counts seconds and starts at 2 (memcached's current_time also starts near 2). An
item is expired when exptime != 0 and exptime <= now. realtime(e): 0 -> 0 (never); e < 0 -> 1
(already expired); e <= 30 days -> now + e; larger e is a unix time, taken relative to
boot_unix (the unix time of now = 0, which is 0 unless set): <= boot_unix -> 1, else e - boot_unix.
cas: one 64-bit counter, +1 for every stored item (set/add/replace/cas/append/prepend, incr and
decr). flush_all: every item whose cas <= flush_cas is dead (flush_cas = the counter at the
flush). flush_all <delay>: the same, done before the first command at or after realtime(delay).
"""
import struct
import zlib

PORT = 11211
MAX_DGRAM = 1400                  # response payload per datagram (memcached UDP_MAX_PAYLOAD_SIZE)
KEY_MAX = 250
HDR = 32                          # item header bytes
CLASSES = (64, 96, 128, 192, 256, 384, 512, 768, 1024, 1536, 2048)
ITEM_MAX = CLASSES[-1]
REALTIME_MAXDELTA = 60 * 60 * 24 * 30
VERSION = b"1.6.24-kvs"
RESP_MAX = 8192                   # response bytes per request datagram (one half of the buffer)
RESP_SOFT = RESP_MAX - 64         # a command whose output would pass this is replaced by an error
M64 = (1 << 64) - 1

STATS = ("uptime", "time", "curr_items", "total_items", "cmd_get", "cmd_set", "cmd_flush",
         "cmd_touch", "get_hits", "get_misses", "get_expired", "get_flushed", "delete_misses",
         "delete_hits", "incr_misses", "incr_hits", "decr_misses", "decr_hits", "cas_misses",
         "cas_hits", "cas_badval", "touch_hits", "touch_misses", "evictions", "reclaimed",
         "conflict_evictions", "pages_used", "limit_maxbytes", "rx_dropped")
# counters the engine keeps (the rest of STATS is computed when printed)
COUNTERS = STATS[2:26] + ("rx_dropped",)

E_FMT = b"CLIENT_ERROR bad command line format\r\n"
E_DEL = b"CLIENT_ERROR bad command line format.  Usage: delete <key> [noreply]\r\n"
E_CHUNK = b"CLIENT_ERROR bad data chunk\r\n"
E_EXP = b"CLIENT_ERROR invalid exptime argument\r\n"
E_DELTA = b"CLIENT_ERROR invalid numeric delta argument\r\n"
E_NONNUM = b"CLIENT_ERROR cannot increment or decrement non-numeric value\r\n"
E_LARGE = b"SERVER_ERROR object too large for cache\r\n"
E_OOM_STORE = b"SERVER_ERROR out of memory storing object\r\n"
E_OOM = b"SERVER_ERROR out of memory\r\n"
E_OOM_GET = b"SERVER_ERROR out of memory writing get response\r\n"


def crc32c(data):
    c = 0xFFFFFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ (0x82F63B78 if c & 1 else 0)
    return c ^ 0xFFFFFFFF


def hashes(key):
    return zlib.crc32(key) & 0xFFFFFFFF, crc32c(key)


WS = b" \t\n\v\f\r"


def parse_num(s, term=b"\0", kind="ull"):
    """memcached's safe_strtoull / safe_strtoul / safe_strtol on the bytes s followed by `term`
    (a token ends in NUL, an item's data in '\\r'). Returns the value (64-bit two's complement for
    "l", truncated to 32 bits for "ul" and "l32") or None when memcached rejects it."""
    t = s + term
    i = 0
    while t[i:i + 1] and t[i] in WS and t[i] != 0:
        i += 1
    neg = False
    if t[i:i + 1] in (b"+", b"-"):
        neg = t[i:i + 1] == b"-"
        i += 1
    j = i
    while t[j:j + 1].isdigit():
        j += 1
    if j == i:                                   # no digits (safe_strto* check endptr == str)
        return None
    end = t[j]
    if not (end == 0 or end in WS):
        return None
    mag = int(t[i:j])
    if kind in ("ull", "ul"):
        if mag > M64:
            return None                          # ERANGE
        v = (-mag) & M64 if neg else mag
        if neg and v >> 63:
            return None                          # "negative" unsigned with a '-' in it
        return v if kind == "ull" else v & 0xFFFFFFFF
    # strtol: long is 64 bits; memcached stores the result in an int32_t
    if (neg and mag > 1 << 63) or (not neg and mag > (1 << 63) - 1):
        return None
    v = (-mag if neg else mag) & 0xFFFFFFFF
    return v - (1 << 32) if v >> 31 else v


def class_of(size):
    for c, s in enumerate(CLASSES):
        if size <= s:
            return c
    return None


class Mem:
    """DDR2 as 16-byte words (absent = the value `fill`, like an unwritten memory)"""

    def __init__(self):
        self.w = {}

    def rd(self, a):
        return self.w.get(a, bytes(16))

    def wr(self, a, data, off=0):
        """write `data` at byte `off` of word a (a masked write)"""
        old = bytearray(self.rd(a))
        old[off:off + len(data)] = data
        self.w[a] = bytes(old)

    def rd_bytes(self, a, n):
        out = bytearray()
        while len(out) < n:
            out += self.rd(a)
            a += 1
        return bytes(out[:n])


class Item:
    __slots__ = ("addr", "ha", "hb", "exptime", "flags", "cas", "vlen", "klen", "cls", "live", "ref")

    @staticmethod
    def read(mem, addr):
        it = Item()
        it.addr = addr
        w0, w1 = mem.rd(addr), mem.rd(addr + 1)
        it.ha, it.hb, it.exptime, it.flags = struct.unpack("<IIII", w0)
        it.cas, it.vlen, it.klen, it.cls, it.live, it.ref = struct.unpack("<QHBBBB", w1[:14])
        return it


class KVS:
    def __init__(self, hb=20, pw=16, npages=112, sweep=16, tick=None):
        self.hb, self.pw, self.npages, self.sweep = hb, pw, npages, sweep
        self.mem = Mem()                          # the index starts cleared (the RTL clears it)
        self.cas = 0
        self.flush_cas = 0
        self.flush_at = None
        self.boot_unix = 0
        self.victim = 0
        self.next_page = 0
        self.own = [None] * npages
        nc = len(CLASSES)
        self.cur = [None] * nc                    # current page being carved
        self.carve = [0] * nc                     # its next slot's word address
        self.hand_page = [None] * nc
        self.hand = [0] * nc
        self.st = {k: 0 for k in COUNTERS}

    # ---- layout ------------------------------------------------------------------------------
    def page_base(self, p):
        return (1 << self.hb) + (p << self.pw)

    def sw(self, c):
        return CLASSES[c] // 16

    def buckets(self, ha, hb):
        m = (1 << self.hb) - 1
        b1, b2 = ha & m, hb & m
        if b2 == b1:
            b2 = b1 ^ 1
        return b1, b2

    def entries(self, b):
        return list(struct.unpack("<IIII", self.mem.rd(b)))

    def set_entry(self, b, e, v):
        self.mem.wr(b, struct.pack("<I", v), 4 * e)

    def expired(self, it, now):
        return (it.exptime != 0 and it.exptime <= now) or it.cas < self.flush_cas

    def realtime(self, e, now):
        if e == 0:
            return 0
        if e < 0:
            return 1
        if e <= REALTIME_MAXDELTA:
            return (now + e) & 0xFFFFFFFF
        if e <= self.boot_unix:
            return 1
        return (e - self.boot_unix) & 0xFFFFFFFF

    # ---- the store's operations (the RTL's kv_store does the same, in the same order) ----------
    def kill(self, addr):
        """mark a slot that is in no index entry dead (live = 0)"""
        self.mem.wr(addr + 1, b"\0", 12)

    def unlink(self, it):
        """take a live item out of the index and mark it dead"""
        for b in self.buckets(it.ha, it.hb):
            ents = self.entries(b)
            for e in range(4):
                if ents[e] >> 31 and (ents[e] & 0x7FFFFF) == it.addr:
                    self.set_entry(b, e, 0)
                    self.mem.wr(it.addr + 1, b"\0", 12)
                    self.st["curr_items"] -= 1
                    return
        raise AssertionError("item %x is live but not in the index" % it.addr)

    def lookup(self, key, now):
        """-> (item or None, (b1, b2), hit position (bucket, entry) or None)"""
        ha, hb = hashes(key)
        tag = ha >> 24
        bs = self.buckets(ha, hb)
        for b in bs:
            ents = self.entries(b)
            for e in range(4):
                v = ents[e]
                if not (v >> 31) or ((v >> 23) & 0xFF) != tag:
                    continue
                it = Item.read(self.mem, v & 0x7FFFFF)
                if it.klen != len(key) or self.mem.rd_bytes(it.addr + 2, it.klen) != key:
                    continue
                assert it.live == 1
                if self.expired(it, now):        # lazily removed, as memcached does
                    if it.cas < self.flush_cas:
                        self.st["get_flushed"] += 1
                    else:
                        self.st["get_expired"] += 1
                    self.set_entry(b, e, 0)
                    self.mem.wr(it.addr + 1, b"\0", 12)
                    self.st["curr_items"] -= 1
                    return None, bs, None
                return it, bs, (b, e)
        return None, bs, None

    def value(self, it):
        return self.mem.rd_bytes(it.addr + 2, it.klen + it.vlen)[it.klen:]

    def set_ref(self, it):
        if not it.ref:
            self.mem.wr(it.addr + 1, b"\1", 13)

    def alloc(self, size, now, protect=None):
        c = class_of(size)
        sw = self.sw(c)
        if self.cur[c] is not None and self.carve[c] + sw <= self.page_base(self.cur[c]) + (1 << self.pw):
            a = self.carve[c]
            self.carve[c] += sw
            return a
        if self.next_page < self.npages:
            p = self.next_page
            self.next_page += 1
            self.own[p] = c
            if self.cur[c] is None:
                self.hand_page[c], self.hand[c] = p, self.page_base(p)
            self.cur[c] = p
            self.carve[c] = self.page_base(p) + sw
            return self.page_base(p)
        if self.cur[c] is None:
            return None
        n = 0
        while True:
            a = self.hand[c]
            # advance the hand
            nxt = a + sw
            if nxt + sw > self.page_base(self.hand_page[c]) + (1 << self.pw):
                p = self.hand_page[c]
                while True:
                    p = (p + 1) % self.npages
                    if self.own[p] == c:
                        break
                self.hand_page[c], nxt = p, self.page_base(p)
            self.hand[c] = nxt
            it = Item.read(self.mem, a)
            last = n >= self.sweep - 1
            n += 1
            if not it.live:
                return a
            if a == protect:
                continue
            if self.expired(it, now):
                self.unlink(it)
                self.st["reclaimed"] += 1
                return a
            if it.ref and not last:
                self.mem.wr(a + 1, b"\0", 13)
                continue
            self.unlink(it)
            self.st["evictions"] += 1
            return a

    def write(self, addr, key, val, exptime, flags, ref=0):
        """write a whole item; returns its cas"""
        self.cas = (self.cas + 1) & M64
        ha, hb = hashes(key)
        size = HDR + len(key) + len(val)
        img = struct.pack("<IIIIQHBBBBH", ha, hb, exptime, flags, self.cas, len(val), len(key),
                          class_of(size), 1, ref, 0) + key + val
        img += bytes(-len(img) % 16)
        for i in range(0, len(img), 16):
            self.mem.wr(addr + i // 16, img[i:i + 16])
        return self.cas

    def link(self, key, addr, hit_pos, old, bs):
        """point the index at a newly written item: in place of `old` (at hit_pos) or as a new key"""
        ha, _ = hashes(key)
        v = 0x80000000 | ((ha >> 24) << 23) | addr
        if hit_pos is not None:
            self.set_entry(hit_pos[0], hit_pos[1], v)
            self.mem.wr(old.addr + 1, b"\0", 12)
            return
        for b in bs:
            ents = self.entries(b)
            for e in range(4):
                if not ents[e] >> 31:
                    self.set_entry(b, e, v)
                    self.st["curr_items"] += 1
                    self.st["total_items"] += 1
                    return
        b, e = bs[self.victim >> 2], self.victim & 3
        self.victim = (self.victim + 1) & 7
        vic = self.entries(b)[e] & 0x7FFFFF
        self.mem.wr(vic + 1, b"\0", 12)
        self.set_entry(b, e, v)
        self.st["evictions"] += 1
        self.st["conflict_evictions"] += 1
        self.st["total_items"] += 1

    def store_new(self, key, val, exptime, flags, addr, hit_pos, old, bs):
        self.write(addr, key, val, exptime, flags)
        self.link(key, addr, hit_pos, old, bs)
        if hit_pos is not None:
            self.st["total_items"] += 1

    # ---- the protocol -------------------------------------------------------------------------
    def stats_text(self, now):
        v = dict(self.st)
        v["uptime"] = now - 2
        v["time"] = (now + self.boot_unix) & 0xFFFFFFFF
        v["pages_used"] = self.next_page
        v["limit_maxbytes"] = self.npages << (self.pw + 4)
        out = b""
        for k in STATS:
            out += b"STAT %s %d\r\n" % (k.encode(), v[k] & 0xFFFFFFFF)
            if k == "time":
                out += b"STAT version " + VERSION + b"\r\n"
        return out + b"END\r\n"

    def execute(self, pl, now):
        """one request datagram's commands (without the frame header) -> response bytes"""
        out = bytearray()
        pos = 0
        n = len(pl)
        self.stopped = None                       # why the datagram stopped early, for the tests
        run = 0             # where the answers since the last get-family answer start (see below)
        while pos < n:
            if self.flush_at is not None and now >= self.flush_at:
                self.flush_cas, self.flush_at = (self.cas + 1) & M64, None
            nl = pl.find(b"\n", pos)
            if nl < 0:
                self.stopped = "incomplete"       # memcached waits for the rest: nothing more
                break
            line = pl[pos:nl]
            if line.endswith(b"\r"):
                line = line[:-1]
            # memcached tokenizes the line with strlen(): a NUL byte ends it (checked against
            # memcached 1.6.24: "get k\0zz" asks for k, "set a 65\0535 ..." is a short line)
            line = line.split(b"\0", 1)[0]
            pos = nl + 1
            r = self.command(line, pl, pos, now, len(out))
            text, pos, stop, is_get = r
            if is_get == "fail":
                # memcached 1.6.24 quirk: a get with a too-long key throws away, with its own
                # answers, every answer since the last get-family answer in this datagram (they
                # share its response buffer); only then comes the error
                del out[run:]
                is_get = True
            if len(out) + len(text) > RESP_SOFT:
                out += E_OOM_GET if is_get else E_OOM
                self.stopped = "overflow"
                break
            out += text
            if is_get and text != E_FMT:
                run = len(out)
            if stop:
                self.stopped = self.stopped or "incomplete"
                break
        return bytes(out)

    def command(self, line, pl, pos, now, base=0):
        """-> (response bytes, new pos, stop the datagram, get family)"""
        toks = [t for t in line.split(b" ") if t]
        nt = len(toks) + 1                         # memcached counts a final empty token
        c = toks[0] if toks else b""
        # memcached looks for "noreply" (the last token) only in these commands, and in delete
        # only when it has more than a key
        noreply = toks[-1:] == [b"noreply"] and (
            c in (b"set", b"add", b"replace", b"append", b"prepend", b"cas", b"incr", b"decr",
                  b"touch", b"flush_all", b"verbosity") or (c == b"delete" and nt > 3))
        R = lambda s: (b"" if noreply else s)      # noqa: E731
        if c in (b"get", b"gets", b"gat", b"gats"):
            if nt < 3:
                return b"ERROR\r\n", pos, False, False
            text, kind = self.get(c, toks, now, base)
            return text, pos, False, kind
        if c in (b"set", b"add", b"replace", b"append", b"prepend", b"cas"):
            want = (7, 8) if c == b"cas" else (6, 7)
            if nt not in want:
                return b"ERROR\r\n", pos, False, False
            return self.update(c, toks, nt, noreply, pl, pos, now)
        if c in (b"incr", b"decr"):
            if nt not in (4, 5):
                return b"ERROR\r\n", pos, False, False
            return R(self.arith(c == b"incr", toks, now)), pos, False, False
        if c == b"delete":
            if not 3 <= nt <= 5:
                return b"ERROR\r\n", pos, False, False
            if nt > 3:
                zero = toks[2] == b"0"
                if not ((nt == 4 and (zero or noreply)) or (nt == 5 and zero and noreply)):
                    return R(E_DEL), pos, False, False
            key = toks[1]
            if len(key) > KEY_MAX:
                return R(E_FMT), pos, False, False
            it, _, hp = self.lookup(key, now)
            if it is None:
                self.st["delete_misses"] += 1
                return R(b"NOT_FOUND\r\n"), pos, False, False
            self.set_entry(hp[0], hp[1], 0)
            self.mem.wr(it.addr + 1, b"\0", 12)
            self.st["curr_items"] -= 1
            self.st["delete_hits"] += 1
            return R(b"DELETED\r\n"), pos, False, False
        if c == b"touch":
            if nt not in (4, 5):
                return b"ERROR\r\n", pos, False, False
            key = toks[1]
            if len(key) > KEY_MAX:
                return R(E_FMT), pos, False, False
            e = parse_num(toks[2], kind="l")
            if e is None:
                return R(E_EXP), pos, False, False
            self.st["cmd_touch"] += 1
            it, _, _ = self.lookup(key, now)
            if it is None:
                self.st["touch_misses"] += 1
                return R(b"NOT_FOUND\r\n"), pos, False, False
            self.mem.wr(it.addr, struct.pack("<I", self.realtime(e, now)), 8)
            self.set_ref(it)
            self.st["touch_hits"] += 1
            return R(b"TOUCHED\r\n"), pos, False, False
        if c == b"flush_all":
            if not 2 <= nt <= 4:
                return b"ERROR\r\n", pos, False, False
            delay = 0
            if nt != (3 if noreply else 2):
                delay = parse_num(toks[1], kind="l")
                if delay is None:
                    return R(E_EXP), pos, False, False
            self.st["cmd_flush"] += 1
            if delay > 0 and self.realtime(delay, now) - 1 > now:
                self.flush_at = self.realtime(delay, now) - 1
            else:                                  # memcached takes a cas number for it
                self.cas = (self.cas + 1) & M64
                self.flush_cas, self.flush_at = self.cas, None
            return R(b"OK\r\n"), pos, False, False
        if c == b"version":
            return b"VERSION " + VERSION + b"\r\n", pos, False, False
        if c == b"verbosity":
            if nt not in (3, 4):
                return b"ERROR\r\n", pos, False, False
            if parse_num(toks[1], kind="ul") is None:    # the level: safe_strtoul
                return R(E_FMT), pos, False, False
            return R(b"OK\r\n"), pos, False, False
        if c == b"stats":
            return (self.stats_text(now) if nt == 2 else b"ERROR\r\n"), pos, False, False
        if c == b"quit":
            self.stopped = "quit"
            return b"", pos, True, False
        if toks and toks[-1][:5] == b"HTTP/":
            self.stopped = "http"
            return b"", pos, True, False
        return b"ERROR\r\n", pos, False, False

    def get(self, c, toks, now, base):
        gat = c in (b"gat", b"gats")
        with_cas = c in (b"gets", b"gats")
        keys = toks[1:]
        e = None
        if gat:
            e = parse_num(toks[1], kind="l")
            if e is None:
                return (E_EXP, False)
            keys = toks[2:]
        out = bytearray()
        for key in keys:
            if len(key) > KEY_MAX:
                return (E_FMT, "fail")
            self.st["cmd_get"] += 1
            if gat:
                self.st["cmd_touch"] += 1
            it, _, _ = self.lookup(key, now)
            if it is None:
                self.st["get_misses"] += 1
                if gat:
                    self.st["touch_misses"] += 1
                continue
            self.st["get_hits"] += 1
            if gat:
                self.st["touch_hits"] += 1
                self.mem.wr(it.addr, struct.pack("<I", self.realtime(e, now)), 8)
            self.set_ref(it)
            out += b"VALUE %s %d %d" % (key, it.flags, it.vlen)
            if with_cas:
                out += b" %d" % it.cas
            out += b"\r\n" + self.value(it) + b"\r\n"
            if base + len(out) > RESP_SOFT:
                break                              # (execute() replaces it with the error)
        return (bytes(out) + b"END\r\n", True)

    def update(self, c, toks, nt, noreply, pl, pos, now):
        R = lambda s: (b"" if noreply else s)      # noqa: E731
        key = toks[1]
        if len(key) > KEY_MAX:
            return R(E_FMT), pos, False, False
        flags = parse_num(toks[2], kind="ul")
        exp = parse_num(toks[3], kind="l")
        vlen = parse_num(toks[4], kind="l")
        if flags is None or exp is None or vlen is None or vlen < 0 or vlen > 0x7FFFFFFF - 2:
            return R(E_FMT), pos, False, False
        casv = 0
        if c == b"cas":
            casv = parse_num(toks[5], kind="ull")
            if casv is None:
                return R(E_FMT), pos, False, False
        exptime = self.realtime(exp, now)
        size = HDR + len(key) + vlen
        end = pos + vlen + 2
        if size > ITEM_MAX:
            if c == b"set":                        # memcached drops a key whose new value failed
                self.delete_quiet(key, now)
            return R(E_LARGE), min(end, len(pl)), end > len(pl), False
        self.st["cmd_set"] += 1
        addr = None
        if c not in (b"append", b"prepend"):
            addr = self.alloc(size, now)
            if addr is None:
                if c == b"set":
                    self.delete_quiet(key, now)
                return R(E_OOM_STORE), min(end, len(pl)), end > len(pl), False
        if end > len(pl):                          # the data isn't all there: memcached waits
            if addr is not None:
                self.kill(addr)
            return b"", len(pl), True, False
        data = pl[pos:pos + vlen]
        if pl[pos + vlen:end] != b"\r\n":
            if addr is not None:
                self.kill(addr)
            return R(E_CHUNK), end, False, False
        it, bs, hp = self.lookup(key, now)
        if c in (b"append", b"prepend"):
            if it is None:
                return R(b"NOT_STORED\r\n"), end, False, False
            nsize = HDR + len(key) + it.vlen + vlen
            if nsize > ITEM_MAX:
                return R(b"NOT_STORED\r\n"), end, False, False
            addr = self.alloc(nsize, now, protect=it.addr)
            if addr is None:
                return R(E_OOM_STORE), end, False, False
            old = self.value(it)
            val = old + data if c == b"append" else data + old
            self.store_new(key, val, it.exptime, it.flags, addr, hp, it, bs)
            return R(b"STORED\r\n"), end, False, False
        ok = {b"set": True, b"add": it is None, b"replace": it is not None}.get(c)
        resp = b"STORED\r\n" if ok else b"NOT_STORED\r\n"
        if c == b"cas":
            if it is None:
                ok, resp = False, b"NOT_FOUND\r\n"
                self.st["cas_misses"] += 1
            elif it.cas == casv:
                ok, resp = True, b"STORED\r\n"
                self.st["cas_hits"] += 1
            else:
                ok, resp = False, b"EXISTS\r\n"
                self.st["cas_badval"] += 1
        if not ok:
            self.kill(addr)
            return R(resp), end, False, False
        self.store_new(key, data, exptime, flags, addr, hp, it, bs)
        return R(resp), end, False, False

    def delete_quiet(self, key, now):
        it, _, hp = self.lookup(key, now)
        if it is not None:
            self.set_entry(hp[0], hp[1], 0)
            self.mem.wr(it.addr + 1, b"\0", 12)
            self.st["curr_items"] -= 1

    def arith(self, incr, toks, now):
        key = toks[1]
        if len(key) > KEY_MAX:
            return E_FMT
        delta = parse_num(toks[2], kind="ull")
        if delta is None:
            return E_DELTA
        it, bs, hp = self.lookup(key, now)
        name = "incr_" if incr else "decr_"
        if it is None:
            self.st[name + "misses"] += 1
            return b"NOT_FOUND\r\n"
        self.st[name + "hits"] += 1
        val = self.value(it)
        # (a value of only whitespace: memcached's strtoull runs on past the item into whatever
        # memory follows, so its answer is undefined; this one says non-numeric)
        v = parse_num(val, term=b"\r", kind="ull") if it.vlen else None
        if v is None:
            return E_NONNUM
        v = (v + delta) & M64 if incr else max(v - delta, 0)
        res = b"%d" % v
        if len(res) <= it.vlen:                    # in place, padded with spaces (memcached does)
            self.write(it.addr, key, res + b" " * (it.vlen - len(res)), it.exptime, it.flags, it.ref)
            return res + b"\r\n"
        addr = self.alloc(HDR + len(key) + len(res), now, protect=it.addr)
        if addr is None:
            return E_OOM
        self.store_new(key, res, it.exptime, it.flags, addr, hp, it, bs)
        return res + b"\r\n"

    # ---- datagrams -------------------------------------------------------------------------------
    def datagram(self, dg, now):
        """a UDP payload to port 11211 -> the response datagrams' payloads"""
        if len(dg) < 8 or dg[4:6] != b"\x00\x01":
            return []
        resp = self.execute(dg[8:], now)
        return frame(resp, dg[0:2])


def frame(resp, rid):
    if not resp:
        return []
    chunks = [resp[i:i + MAX_DGRAM] for i in range(0, len(resp), MAX_DGRAM)]
    n = len(chunks)
    return [rid + struct.pack(">HHH", i, n, 0) + ch for i, ch in enumerate(chunks)]


def request(text, rid=1):
    return struct.pack(">HHHH", rid, 0, 1, 0) + text


def parse_stats(text):
    return {k.decode(): (int(v) if v.isdigit() else v.decode()) for k, v in
            ((l.split()[1], l.split()[2]) for l in text.split(b"\r\n") if l.startswith(b"STAT "))}


if __name__ == "__main__":
    k = KVS(hb=6, pw=8, npages=8)
    t = 2
    assert k.execute(b"set a 5 0 3\r\nabc\r\nget a b\r\n", t) == b"STORED\r\nVALUE a 5 3\r\nabc\r\nEND\r\n"
    assert k.execute(b"gets a\r\n", t) == b"VALUE a 5 3 1\r\nabc\r\nEND\r\n"
    assert k.execute(b"set n 0 0 2\r\n10\r\ndecr n 1\r\nget n\r\n", t) == b"STORED\r\n9\r\nVALUE n 0 2\r\n9 \r\nEND\r\n"
    assert k.execute(b"incr n 100\r\nget n\r\n", t) == b"109\r\nVALUE n 0 3\r\n109\r\nEND\r\n"
    assert k.execute(b"set e 0 1 1\r\nx\r\nget e\r\n", t) == b"STORED\r\nVALUE e 0 1\r\nx\r\nEND\r\n"
    assert k.execute(b"get e\r\n", t + 1) == b"END\r\n"
    assert parse_num(b"4294967296", kind="ul") == 0 and parse_num(b"2147483648", kind="l") == -2147483648
    assert parse_num(b" ", term=b"\r") is None and parse_num(b"12x", term=b"\r") is None
    assert parse_num(b" 5", term=b"\r") == 5 and parse_num(b"-0") == 0 and parse_num(b"-1") is None
    for i in range(300):                           # fill a small store well past full
        k.execute(b"set key%d 0 0 40\r\n%s\r\n" % (i, b"v" * 40), t)
    st = parse_stats(k.stats_text(t))
    assert int(st["evictions"]) > 0, st
    print("kv_model self-test OK", st["curr_items"], "items,", st["evictions"], "evictions")

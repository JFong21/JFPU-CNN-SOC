"""Reference model of the hardware market data engine (mde/). It is the specification: the RTL
must produce the same datagrams, byte for byte, for the same input datagrams.

What goes in:
  * The feed: UDP datagrams on port FEED_PORT (normally to the multicast group 239.7.7.1).
    Each is a MoldUDP64 packet (session 10 bytes, sequence number 8, message count 2, then
    count x {length 2, message}), carrying messages laid out like Nasdaq TotalView-ITCH 5.0.
    All numbers big-endian. Only synthetic data is ever used: no exchange, no trading.
  * Control: UDP datagrams on port CTRL_PORT. 'C' configures the symbols and clears
    everything; 'Q' asks for the counters.

What comes out (all through the netstack UDP/IP stack):
  * 'T' top-of-book updates, one datagram per feed datagram that changed any best bid or best
    ask (conflated: a symbol is listed once, with its latest values), to the publish group
    (239.7.7.2:26402 unless configured).
  * MoldUDP64 re-requests (session, first missing sequence number, count) to the request
    server when the sequence numbers jump.
  * 'c' / 'q' replies to control datagrams, to the sender.

The order book, per configured symbol ("slot") and side: a price ladder of LEVELS one-cent
levels starting at the slot's base price, holding the total shares resting at each level.
Orders live in a hash table (BUCKETS x WAYS entries, keyed by the 64-bit order reference
number) that remembers each order's slot, side, level and remaining shares, because the
execute, cancel, delete and replace messages carry only the reference number.

The rules (the RTL does exactly this):
  sequence   after 'C', the next packet's session is adopted and the expected sequence number
             is 1. A packet from another session is dropped (bad_session). Message i of a
             packet has number seq+i: below expected it is a duplicate (skipped), equal it is
             applied (expected += 1). A packet whose seq is above expected is a gap: it is
             dropped and a re-request for [expected, seq+count) is sent (count 0 heartbeat
             and 0xFFFF end-of-session packets: [expected, seq)), at most min(...,0xFFFF)
             messages. A new request goes out only if expected moved since the last one, or
             REQ_WAIT clocks passed (the model takes `req_every_gap` for the timer case).
  messages   'A' add, 'F' add with attribution, 'E' executed, 'C' executed with price,
             'X' cancel, 'D' delete, 'U' replace change the book. Every other type is
             skipped (other_type). A message shorter than its type needs is counted
             (malformed) and has no effect, but takes its sequence number. A packet that
             ends inside a message stops there (malformed; the rest comes back by re-request).
  add        the locate code picks the slot (not configured: other_symbol). Rejected
             (rejected): side not 'B'/'S', zero shares, price below base, off the cent grid,
             or LEVELS cents or more above base. A full bucket drops it (table_full).
             Otherwise the order goes into the first free way and its shares onto its level.
  reduce     E/C/X take min(shares, remaining) off; D takes everything; an unknown reference
             is counted (unknown_ref). An order at zero leaves the table.
  level sum  a level's shares are a 32-bit word: adds wrap modulo 2^32. A level is made by an
             add (even one that wraps it to 0 shares) and leaves only when a reduce takes it
             to exactly 0 (no real feed comes near: 2^32 shares at one price).
  replace    'U' deletes the original (unknown: counted, nothing else happens) and adds the
             new reference with the original's slot and side at the new price and shares.
  top        best bid = the highest bid level with shares, best ask = the lowest ask level.
             At the end of each accepted feed packet, every slot whose (bid price, bid shares,
             ask price, ask shares) differs from what it last published is listed.
"""
import struct

FEED_PORT, CTRL_PORT, PUB_PORT = 26400, 26401, 26402
FEED_GROUP = (239 << 24) | (7 << 16) | (7 << 8) | 1          # 239.7.7.1
PUB_GROUP = (239 << 24) | (7 << 16) | (7 << 8) | 2           # 239.7.7.2
TICK = 100                                                   # one cent in ITCH price units
NSLOT_CFG = 8                                                # symbol entries in a 'C' datagram

# ITCH 5.0 message lengths (type byte included); the engine needs only the seven book types
ITCH_LEN = {b"S": 12, b"R": 39, b"H": 25, b"Y": 20, b"L": 26, b"V": 35, b"W": 12, b"K": 28,
            b"J": 35, b"h": 21, b"A": 36, b"F": 40, b"E": 31, b"C": 36, b"X": 23, b"D": 19,
            b"U": 35, b"P": 44, b"Q": 40, b"B": 19, b"I": 50, b"N": 20}
BOOK_TYPES = b"AFECXDU"

STATS = ["pkts", "applied", "dup", "gaps", "requests", "bad_session", "malformed", "other_type",
         "other_symbol", "rejected", "table_full", "unknown_ref", "pubs", "lat_n", "lat_min",
         "lat_max", "lat_sum", "expected", "eos"] + ["hist%d" % i for i in range(16)]


# ---- ITCH 5.0 messages ------------------------------------------------------------------------
def _hdr(t, locate, track, ts):
    return t + struct.pack(">HH", locate, track) + ts.to_bytes(6, "big")


def add(locate, ref, side, shares, stock, price, ts=0, track=0, mpid=None):
    m = _hdr(b"F" if mpid else b"A", locate, track, ts) + struct.pack(">Q", ref) + side + \
        struct.pack(">I", shares) + stock.ljust(8)[:8] + struct.pack(">I", price)
    return m + mpid if mpid else m


def executed(locate, ref, shares, match, ts=0, track=0):
    return _hdr(b"E", locate, track, ts) + struct.pack(">QIQ", ref, shares, match)


def executed_px(locate, ref, shares, match, price, printable=b"Y", ts=0, track=0):
    return _hdr(b"C", locate, track, ts) + struct.pack(">QIQ", ref, shares, match) + printable + \
        struct.pack(">I", price)


def cancel(locate, ref, shares, ts=0, track=0):
    return _hdr(b"X", locate, track, ts) + struct.pack(">QI", ref, shares)


def delete(locate, ref, ts=0, track=0):
    return _hdr(b"D", locate, track, ts) + struct.pack(">Q", ref)


def replace(locate, old, new, shares, price, ts=0, track=0):
    return _hdr(b"U", locate, track, ts) + struct.pack(">QQII", old, new, shares, price)


def system_event(code=b"O", ts=0):
    return _hdr(b"S", 0, 0, ts) + code


def stock_directory(locate, stock, ts=0):
    return _hdr(b"R", locate, 0, ts) + stock.ljust(8)[:8] + b"Q" + b"N" + struct.pack(">I", 100) + \
        b"NC" + b"Z" + b" " + b"P" + b"N" + b"1" + b"N" + struct.pack(">I", 0) + b"N"


def trade(locate, shares, stock, price, ts=0):
    return _hdr(b"P", locate, 0, ts) + struct.pack(">Q", 0) + b"B" + struct.pack(">I", shares) + \
        stock.ljust(8)[:8] + struct.pack(">IQ", price, 0)


# ---- MoldUDP64 ----------------------------------------------------------------------------------
def mold(session, seq, msgs, count=None):
    """a MoldUDP64 downstream packet; count defaults to len(msgs) (0 = heartbeat, 0xFFFF = end)"""
    out = session.ljust(10)[:10] + struct.pack(">QH", seq, len(msgs) if count is None else count)
    for m in msgs:
        out += struct.pack(">H", len(m)) + m
    return out


def mold_request(session, seq, count):
    return session.ljust(10)[:10] + struct.pack(">QH", seq, count)


def config(slots, pub_ip=PUB_GROUP, pub_port=PUB_PORT, req_ip=0, req_port=0):
    """'C' datagram: slots = list of up to 8 (locate, base price); locate 0 = unused"""
    s = list(slots) + [(0, 0)] * (NSLOT_CFG - len(slots))
    return b"C" + struct.pack(">IHIH", pub_ip, pub_port, req_ip, req_port) + \
        b"".join(struct.pack(">HI", l, b) for l, b in s)


def parse_pub(p):
    """'T' datagram -> (pub_seq, feed_seq, rx_ts, {slot: (locate, bid_px, bid_qty, ask_px, ask_qty)})"""
    assert p[:1] == b"T"
    pseq, fseq, rx, n = struct.unpack(">IQIB", p[1:18])
    assert len(p) == 18 + 19 * n, (len(p), n)
    ent = {}
    for i in range(n):
        slot, loc, bp, bq, ap, aq = struct.unpack(">BHIIII", p[18 + 19 * i:37 + 19 * i])
        ent[slot] = (loc, bp, bq, ap, aq)
    return pseq, fseq, rx, ent


def parse_stats(p):
    assert p[:1] == b"q" and len(p) == 1 + 4 * len(STATS)
    return dict(zip(STATS, struct.unpack(">%dI" % len(STATS), p[1:])))


# ---- the engine -----------------------------------------------------------------------------------
def fold_hash(ref, hb):
    h = 0
    for i in range(0, 64, hb):
        h ^= (ref >> i) & ((1 << hb) - 1)
    return h


class Engine:
    def __init__(self, nsym=8, levels=1024, hb=10, ways=4, req_every_gap=False):
        self.nsym, self.levels, self.hb, self.ways = nsym, levels, hb, ways
        self.req_every_gap = req_every_gap
        self.locate = [0] * nsym
        self.base = [0] * nsym
        self.pub_ip, self.pub_port, self.req_ip, self.req_port = PUB_GROUP, PUB_PORT, 0, 0
        self.clear()

    def clear(self):
        self.table = [[None] * self.ways for _ in range(1 << self.hb)]
        self.ladder = [[{}, {}] for _ in range(self.nsym)]
        self.last = [(0, 0, 0, 0)] * self.nsym
        self.session, self.expected = None, 1
        self.req_mark = None                 # expected when the last request went out
        self.pub_seq = 0
        self.st = {k: 0 for k in STATS}
        self.st["lat_min"] = 0xFFFFFFFF

    # -- control
    def control(self, p):
        """-> reply payload or None"""
        if p[:1] == b"C" and len(p) >= 13 + 6 * NSLOT_CFG:
            self.pub_ip, self.pub_port, self.req_ip, self.req_port = struct.unpack(">IHIH", p[1:13])
            for i in range(self.nsym):
                self.locate[i], self.base[i] = struct.unpack(">HI", p[13 + 6 * i:19 + 6 * i])
            self.clear()
            return b"c"
        if p[:1] == b"Q":
            return self.stats_bytes()
        return None

    def stats_bytes(self):
        s = dict(self.st)
        s["expected"] = self.expected & 0xFFFFFFFF
        return b"q" + b"".join(struct.pack(">I", s[k] & 0xFFFFFFFF) for k in STATS)

    # -- the book
    def top(self, slot):
        b, a = self.ladder[slot]
        out = []
        for side, lad in ((0, b), (1, a)):
            if lad:
                i = max(lad) if side == 0 else min(lad)
                out += [(self.base[slot] + i * TICK) & 0xFFFFFFFF, lad[i]]
            else:
                out += [0, 0]
        return tuple(out)

    def _slot(self, locate):
        for i in range(self.nsym):
            if self.locate[i] != 0 and self.locate[i] == locate:
                return i
        return None

    def _add(self, slot, ref, side, shares, price):
        if side not in (b"B", b"S") or shares == 0:
            self.st["rejected"] += 1
            return
        x = price - self.base[slot]
        if x < 0 or x >= self.levels * TICK or x % TICK:
            self.st["rejected"] += 1
            return
        idx, sd = x // TICK, 0 if side == b"B" else 1
        bkt = self.table[fold_hash(ref, self.hb)]
        for w in range(self.ways):
            if bkt[w] is None:
                bkt[w] = [ref, slot, sd, idx, shares]
                # the level's shares are a 32-bit word that wraps (as the RTL's ladder does);
                # an add always makes it a level, even one that wrapped to 0 shares, and it
                # stays one until a reduce takes it to exactly 0
                lad = self.ladder[slot][sd]
                lad[idx] = (lad.get(idx, 0) + shares) & 0xFFFFFFFF
                return
        self.st["table_full"] += 1

    def _reduce(self, ref, n, everything):
        """-> the order's (slot, side) or None"""
        bkt = self.table[fold_hash(ref, self.hb)]
        for w in range(self.ways):
            e = bkt[w]
            if e is not None and e[0] == ref:
                _, slot, sd, idx, sh = e
                dec = sh if everything else min(n, sh)
                if sh - dec:
                    e[4] = sh - dec
                else:
                    bkt[w] = None
                lad = self.ladder[slot][sd]
                q = (lad.get(idx, 0) - dec) & 0xFFFFFFFF
                if q:
                    lad[idx] = q
                else:
                    lad.pop(idx, None)
                return slot, sd
        self.st["unknown_ref"] += 1
        return None

    def message(self, m):
        t = m[:1]
        if len(m) == 0:
            self.st["malformed"] += 1
            return
        if m[0] not in BOOK_TYPES:
            self.st["other_type"] += 1
            return
        if len(m) < ITCH_LEN[t]:
            self.st["malformed"] += 1
            return
        if t in (b"A", b"F"):
            locate = struct.unpack(">H", m[1:3])[0]
            ref, side, shares, price = struct.unpack(">Q", m[11:19])[0], m[19:20], \
                struct.unpack(">I", m[20:24])[0], struct.unpack(">I", m[32:36])[0]
            slot = self._slot(locate)
            if slot is None:
                self.st["other_symbol"] += 1
                return
            self._add(slot, ref, side, shares, price)
        elif t in (b"E", b"C", b"X"):
            ref, n = struct.unpack(">QI", m[11:23])
            self._reduce(ref, n, False)
        elif t == b"D":
            self._reduce(struct.unpack(">Q", m[11:19])[0], 0, True)
        elif t == b"U":
            old, new, shares, price = struct.unpack(">QQII", m[11:35])
            r = self._reduce(old, 0, True)
            if r is not None:
                self._add(r[0], new, b"BS"[r[1]:r[1] + 1], shares, price)

    # -- a feed datagram
    def feed(self, p, rx_ts=0):
        """-> list of ("pub", payload) / ("req", payload) the engine sends, in order"""
        self.st["pkts"] += 1
        if len(p) < 20:
            self.st["malformed"] += 1
            return []
        sess, seq, count = p[:10], *struct.unpack(">QH", p[10:20])
        if self.session is None:
            self.session = sess
        elif sess != self.session:
            self.st["bad_session"] += 1
            return []
        out = []
        n = 0 if count == 0xFFFF else count
        if count == 0xFFFF:
            self.st["eos"] += 1
        if seq > self.expected:
            self.st["gaps"] += 1
            end = seq + n
            if self.req_ip != 0 and (self.req_every_gap or self.req_mark != self.expected):
                self.req_mark = self.expected
                self.st["requests"] += 1
                out.append(("req", mold_request(sess, self.expected, min(end - self.expected, 0xFFFF))))
            return self._publish(rx_ts) + out
        pos = 20
        for i in range(n):
            if pos + 2 > len(p):
                self.st["malformed"] += 1
                break
            ln = struct.unpack(">H", p[pos:pos + 2])[0]
            if pos + 2 + ln > len(p):
                self.st["malformed"] += 1
                break
            m = p[pos + 2:pos + 2 + ln]
            pos += 2 + ln
            if (seq + i) & 0xFFFFFFFFFFFFFFFF < self.expected:
                self.st["dup"] += 1
                continue
            self.expected += 1
            self.st["applied"] += 1
            self.message(m)
        return self._publish(rx_ts)

    def _publish(self, rx_ts):
        ent = b""
        n = 0
        for s in range(self.nsym):
            t = self.top(s)
            if t != self.last[s]:
                self.last[s] = t
                ent += struct.pack(">BHIIII", s, self.locate[s], *t)
                n += 1
        if not n:
            return []
        p = b"T" + struct.pack(">IQIB", self.pub_seq, self.expected, rx_ts & 0xFFFFFFFF, n) + ent
        self.pub_seq = (self.pub_seq + 1) & 0xFFFFFFFF
        self.st["pubs"] += 1
        return [("pub", p)]


# ---- a synthetic exchange -------------------------------------------------------------------------
class Exchange:
    """Makes a plausible order flow for a few symbols: resting limit orders on both sides around a
    drifting mid price, executions against the best levels, cancels, deletes, replaces, plus the
    other ITCH message types a feed carries. It keeps every packet so it can answer re-requests.
    All of it is made up (random stock names, prices and orders)."""

    def __init__(self, rnd, symbols, session=b"SIM0000001", max_msgs=8, ref0=1, spread=6,
                 depth=40, noise=0.08, edge=0.0, target=120):
        self.rnd = rnd
        self.syms = symbols                  # list of (locate, stock, base)
        self.session = session
        self.max_msgs = max_msgs
        self.next_ref = ref0
        self.match = 1
        self.seq = 1
        self.ts = 34200 * 10 ** 9            # 9:30 in ns since midnight
        self.mid = {l: b + 500 * TICK + rnd.randrange(-50, 50) * TICK for l, _, b in symbols}
        self.base = {l: b for l, _, b in symbols}
        self.name = {l: s for l, s, _ in symbols}
        self.live = {}                       # ref -> [locate, side, shares, price]
        self.packets = {}                    # seq -> packet (for re-requests)
        self.msgs = []                       # every message, by sequence number - 1
        self.spread, self.depth, self.noise, self.edge = spread, depth, noise, edge
        self.target = target                 # resting orders per symbol it settles around

    def _ref(self):
        r = self.next_ref
        self.next_ref += self.rnd.choice((1, 1, 1, 2, 3))
        return r

    def message(self):
        r = self.rnd
        self.ts += r.randrange(100, 50000)
        if r.random() < self.noise:
            k = r.randrange(4)
            loc, stock, _ = r.choice(self.syms)
            if k == 0:
                return system_event(b"QOR"[r.randrange(3):][:1], self.ts)
            if k == 1:
                return stock_directory(loc, stock, self.ts)
            if k == 2:
                return trade(loc, 100, stock, self.mid[loc], self.ts)
            return _hdr(b"I", loc, 0, self.ts) + bytes(39)          # NOII, skipped
        loc, stock, base = r.choice(self.syms)
        mine = [k for k, v in self.live.items() if v[0] == loc]
        x = r.random()
        if not mine or x < (0.6 if len(mine) < self.target else 0.3):
            side = r.choice((b"B", b"S"))
            self.mid[loc] += r.choice((-1, 0, 0, 1)) * TICK
            off = r.randrange(self.spread // 2, self.spread // 2 + self.depth)
            px = self.mid[loc] - off * TICK if side == b"B" else self.mid[loc] + off * TICK
            if self.edge and r.random() < self.edge:                 # sometimes outside the window
                px = r.choice((base - TICK, base + 1024 * TICK, base + 1024 * TICK + 7, base + 37))
            px = max(px, TICK)
            ref = self._ref()
            sh = r.choice((100, 100, 200, 300, 500, 1000, r.randrange(1, 5000)))
            x = px - base
            self.live[ref] = [loc, side, sh, px, not (0 <= x < 1024 * TICK and x % TICK == 0)]
            return add(loc, ref, side, sh, stock, px, self.ts, mpid=b"SIMX" if r.random() < 0.2 else None)
        # act on a resting order, best levels more often
        bids = [k for k in mine if self.live[k][1] == b"B"]
        asks = [k for k in mine if self.live[k][1] == b"S"]
        if x < 0.62 and (bids or asks):
            pool = bids if (bids and (not asks or r.random() < 0.5)) else asks
            best = max(self.live[k][3] for k in pool) if pool is bids else min(self.live[k][3] for k in pool)
            k = r.choice([k for k in pool if self.live[k][3] == best])
            o = self.live[k]
            n = min(o[2], r.choice((100, o[2], r.randrange(1, o[2] + 1))))
            o[2] -= n
            self.match += 1
            if o[2] == 0:
                del self.live[k]
            if r.random() < 0.3:
                return executed_px(loc, k, n, self.match, o[3], ts=self.ts)
            return executed(loc, k, n, self.match, self.ts)
        k = r.choice(mine)
        o = self.live[k]
        if o[4] if len(o) > 4 else False:                            # an order outside the window
            x = 0.8                                                  # is only ever deleted
        if x < 0.75 and o[2] > 1:
            n = r.randrange(1, o[2])
            o[2] -= n
            return cancel(loc, k, n, self.ts)
        if x < 0.88:
            del self.live[k]
            return delete(loc, k, self.ts)
        new = self._ref()
        del self.live[k]
        px = max(TICK, o[3] + r.choice((-2, -1, 1, 2)) * TICK)
        sh = r.choice((100, 200, o[2], r.randrange(1, 3000)))
        self.live[new] = [loc, o[1], sh, px, False]
        return replace(loc, k, new, sh, px, self.ts)

    def packet(self, n=None):
        """the next downstream packet (n messages, default random 1..max_msgs)"""
        n = n if n is not None else self.rnd.randrange(1, self.max_msgs + 1)
        msgs = [self.message() for _ in range(n)]
        p = mold(self.session, self.seq, msgs)
        self.packets[self.seq] = p
        self.msgs += msgs
        self.seq += n
        return p

    def heartbeat(self):
        return mold(self.session, self.seq, [], 0)

    def end_of_session(self):
        return mold(self.session, self.seq, [], 0xFFFF)

    def answer(self, req, max_msgs=None):
        """packets answering a re-request (session, seq, count), as a real MoldUDP64 server does:
        the messages from seq on, repacked max_msgs per packet"""
        sess, seq, count = req[:10], *struct.unpack(">QH", req[10:20])
        if sess != self.session:
            return []
        out = []
        mm = max_msgs or self.max_msgs
        s, end = seq, min(seq + count, self.seq)
        while s < end:
            k = min(mm, end - s)
            out.append(mold(self.session, s, self.msgs[s - 1:s - 1 + k]))
            s += k
        return out


def _selftest():
    import random
    rnd = random.Random(1)
    syms = [(10 + i, b"SYM%d" % i, 10000 * (i + 1) * TICK // 100) for i in range(4)]
    ex = Exchange(rnd, syms, edge=0.02)
    e = Engine()
    assert e.control(config([(l, b) for l, _, b in syms])) == b"c"
    pubs = 0
    for _ in range(3000):
        pubs += len([o for o in e.feed(ex.packet()) if o[0] == "pub"])
    st = e.st
    assert st["applied"] == ex.seq - 1 and st["gaps"] == 0 and st["table_full"] == 0
    print("model ok: %d messages, %d updates, %d rejected, %d unknown ref, %d other, live %d" %
          (st["applied"], pubs, st["rejected"], st["unknown_ref"], st["other_type"], len(ex.live)))
    # the book equals the exchange's own view of resting orders (inside the window)
    for slot, (l, _, b) in enumerate(syms):
        for sd, side in ((0, b"B"), (1, b"S")):
            want = {}
            for o in ex.live.values():
                x = o[3] - b
                if o[0] == l and o[1] == side and 0 <= x < 1024 * TICK and x % TICK == 0:
                    want[x // TICK] = want.get(x // TICK, 0) + o[2]
            assert e.ladder[slot][sd] == want, (slot, sd)
    print("model book == exchange's resting orders")


if __name__ == "__main__":
    _selftest()

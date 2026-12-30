"""Rule compiler for the hardware network threat detector (ids/): rule file -> regex ->
bit-parallel "shift-and" positions -> the byte image the board loads over UDP.

A rule file has one rule per line ('#' starts a comment):

    <id> <proto> <port> /<regex>/<flags> [message ...]

    1001 tcp 80   /GET \\/admin[0-9]+/i      admin page probe (test pattern)
    1002 any any  /x-test-beacon\\d{2,4}/   synthetic beacon

  id      1..65535, reported in every alert
  proto   tcp, udp or any
  port    a number (the rule only fires when the packet's source OR destination port is it) or any
  flags   i = case-insensitive

The regex subset (docs/learn/79-network-threat-detector.md explains why it is this one):
  literals, '.', escapes \\xHH \\n \\r \\t \\0 \\d \\D \\w \\W \\s \\S and \\ before any punctuation,
  classes [a-z0-9_] [^...], quantifiers ? * + {m} {m,} {m,n} on one character or class,
  groups (...) / (?:...) with | inside, a group may take ? or {m} (it is expanded),
  top-level |, ^ at the start of a top-level alternative (start of the TCP stream or UDP payload). '.' matches every byte.
The meaning is Hyperscan's with HS_FLAG_DOTALL: the rule matches at every byte offset where some
substring ending there (from offset 0 when anchored) matches the regex.

How a regex becomes hardware (Navarro & Raffinot's extended shift-and): every character position
of the pattern is one bit of a long state vector D. B[c] says which positions accept byte c; I
says where patterns start; R marks positions that may repeat (x+), A positions that may be
skipped (x?). One byte step is
    E  = (((D << 1) | I | first*Ia) & B[c]) | (D & R & B[c])
    Df = E | F ;  X = Df - L (per 64-bit segment) ;  D' = E | (A & (~X ^ Df))
where F / L mark the top / the position under each run of skippable positions, derived from A.
A match ends where D' & M != 0. The layout rule that keeps the subtraction inside one 64-bit
segment: a run of skippable positions plus the position under it never crosses a segment edge.
"""
import re
import struct
import sys

NPOS = 1024           # state bits (positions) on the board
SEG = 64              # subtraction segment
NRULE = 256           # rule slots
MAX_ALT = 64          # sub-patterns one rule may expand into
REG_B, REG_MASK, REG_POS, REG_RULE = 0, 1, 2, 3
MASKS = ("I", "IA", "R", "A", "M")
PROTO = {"any": 0, "tcp": 6, "udp": 17}

FULL = (1 << 256) - 1


class RuleError(Exception):
    pass


def cls_of(chars):
    m = 0
    for c in chars:
        m |= 1 << c
    return m


DIGIT = cls_of(range(0x30, 0x3A))
WORD = DIGIT | cls_of(range(0x41, 0x5B)) | cls_of(range(0x61, 0x7B)) | (1 << 0x5F)
SPACE = cls_of(b" \t\n\r\x0b\x0c")
ESC_CLASS = {"d": DIGIT, "D": FULL & ~DIGIT, "w": WORD, "W": FULL & ~WORD, "s": SPACE, "S": FULL & ~SPACE}
ESC_CHAR = {"n": 10, "r": 13, "t": 9, "0": 0, "f": 12, "v": 11, "a": 7, "e": 27}


def nocase(m):
    for c in range(26):
        lo, up = 0x61 + c, 0x41 + c
        if m >> lo & 1 or m >> up & 1:
            m |= (1 << lo) | (1 << up)
    return m


# ---- regex -> tree ------------------------------------------------------------------------
# tree: ("alt", [seq, ...]); seq = [(atom, min, max)]; atom = ("cls", mask) | ("grp", alt); max None = no limit
class Parser:
    def __init__(self, text, icase):
        self.t, self.i, self.icase = text, 0, icase

    def err(self, msg):
        raise RuleError("%s at %d in /%s/" % (msg, self.i, self.t))

    def peek(self):
        return self.t[self.i] if self.i < len(self.t) else None

    def take(self):
        c = self.peek()
        if c is None:
            self.err("unexpected end")
        self.i += 1
        return c

    def parse(self):
        """-> [(anchored, ("alt", [seq])), ...]: one entry per top-level alternative"""
        out = []
        while True:
            anch = self.peek() == "^"
            if anch:
                self.i += 1
            out.append((anch, ("alt", [self.seq()])))
            if self.peek() != "|":
                break
            self.i += 1
        if self.i != len(self.t):
            self.err("unexpected '%s'" % self.peek())
        return out

    def alt(self):
        seqs = [self.seq()]
        while self.peek() == "|":
            self.i += 1
            seqs.append(self.seq())
        return ("alt", seqs)

    def seq(self):
        items = []
        while self.peek() not in (None, "|", ")"):
            atom = self.atom()
            mn, mx = self.quant()
            if atom[0] == "grp" and (mn, mx) not in ((1, 1), (0, 1)) and mn != mx:
                self.err("a group may only take ? or {m}")
            items.append((atom, mn, mx))
        return items

    def quant(self):
        c = self.peek()
        if c == "?":
            self.i += 1
            q = (0, 1)
        elif c == "*":
            self.i += 1
            q = (0, None)
        elif c == "+":
            self.i += 1
            q = (1, None)
        elif c == "{" and re.match(r"\{\d+(,\d*)?\}", self.t[self.i:]):
            m = re.match(r"\{(\d+)(,(\d*))?\}", self.t[self.i:])
            self.i += m.end()
            mn = int(m.group(1))
            mx = mn if m.group(2) is None else (None if m.group(3) == "" else int(m.group(3)))
            if mx is not None and mx < mn:
                self.err("{m,n} with n < m")
            if mn > 255 or (mx or 0) > 255:
                self.err("repeat count over 255")
            q = (mn, mx)
        else:
            return 1, 1
        if self.peek() in ("?", "*", "+") or (self.peek() == "{" and re.match(r"\{\d", self.t[self.i:])):
            self.err("two quantifiers in a row (lazy/possessive forms aren't supported)")
        return q

    def atom(self):
        c = self.take()
        if c == "(":
            if self.t.startswith("?:", self.i):
                self.i += 2
            elif self.peek() == "?":
                self.err("only (?: groups")
            a = self.alt()
            if self.take() != ")":
                self.err("missing )")
            return ("grp", a)
        if c == ".":
            return ("cls", FULL)
        if c == "[":
            return ("cls", self.cclass())
        if c == "\\":
            m = self.escape(in_class=False)
            return ("cls", m)
        if c in "*+?{":
            if c == "{" and not re.match(r"\{\d", self.t[self.i - 1:]):
                return ("cls", self.lit(ord(c)))
            self.err("quantifier with nothing before it")
        if c in "^$":
            self.err("'%s' is only allowed as a leading ^" % c)
        if c == ")":
            self.err("unbalanced )")
        return ("cls", self.lit(ord(c)))

    def lit(self, b):
        if b > 255:
            self.err("non-byte character")
        m = 1 << b
        return nocase(m) if self.icase else m

    def escape_raw(self):
        """-> ("cls", mask) for \\d and friends, else ("byte", b)"""
        c = self.take()
        if c in ESC_CLASS:
            return "cls", ESC_CLASS[c]
        if c in ESC_CHAR:
            return "byte", ESC_CHAR[c]
        if c == "x":
            h = self.t[self.i:self.i + 2]
            if not re.fullmatch(r"[0-9a-fA-F]{2}", h):
                self.err("\\x needs two hex digits")
            self.i += 2
            return "byte", int(h, 16)
        if c.isalnum():
            self.err("unknown escape \\%s" % c)
        if ord(c) > 255:
            self.err("non-byte character")
        return "byte", ord(c)

    def escape(self, in_class):
        k, v = self.escape_raw()
        return v if k == "cls" else self.lit(v)

    def cclass(self):
        neg = False
        if self.peek() == "^":
            self.i += 1
            neg = True
        m = 0
        first = True
        while True:
            c = self.take()
            if c == "]" and not first:
                break
            first = False
            if c == "\\":
                k, v = self.escape_raw()
                if k == "cls":
                    m |= v
                    continue
                lo_b = v
            else:
                lo_b = ord(c)
            if self.peek() == "-" and self.t[self.i + 1:self.i + 2] not in ("]", ""):
                self.i += 1
                c2 = self.take()
                if c2 == "\\":
                    k, hi_b = self.escape_raw()
                    if k == "cls":
                        self.err("a class escape can't end a range")
                else:
                    hi_b = ord(c2)
                if hi_b < lo_b:
                    self.err("bad range")
                r = cls_of(range(lo_b, hi_b + 1))
                m |= nocase(r) if self.icase else r
            else:
                m |= self.lit(lo_b)
        if neg:
            m = FULL & ~m
        return m


# ---- tree -> flat sequences of (class, min, max) -------------------------------------------
def expand(alt):
    out = []
    for seq in alt[1]:
        partial = [[]]
        for atom, mn, mx in seq:
            if atom[0] == "cls":
                for p in partial:
                    p.append((atom[1], mn, mx))
                continue
            subs = expand(atom[1])
            if (mn, mx) == (0, 1):
                choices = [[]] + subs
            else:
                choices = [[]]
                for _ in range(mn):
                    choices = [a + b for a in choices for b in subs]
                    if len(choices) > MAX_ALT:
                        raise RuleError("expands into more than %d alternatives" % MAX_ALT)
            partial = [p + c for p in partial for c in choices]
            if len(partial) > MAX_ALT:
                raise RuleError("expands into more than %d alternatives" % MAX_ALT)
        out += partial
    if len(out) > MAX_ALT:
        raise RuleError("expands into more than %d alternatives" % MAX_ALT)
    return out


class Pos:
    __slots__ = ("cls", "opt", "rep")

    def __init__(self, cls, opt=False, rep=False):
        self.cls, self.opt, self.rep = cls, opt, rep

    def __repr__(self):
        return "Pos(%x%s%s)" % (self.cls, " ?" if self.opt else "", " +" if self.rep else "")


def positions(flat, anch):
    """one flat sequence -> positions (None when it can't be laid out: a reason string instead)"""
    ps = []
    for cls, mn, mx in flat:
        if cls == 0:
            return "an empty class never matches"
        if mx is None:
            if mn == 0:
                ps.append(Pos(cls, True, True))
            else:
                ps += [Pos(cls) for _ in range(mn - 1)] + [Pos(cls, rep=True)]
        else:
            ps += [Pos(cls) for _ in range(mn)] + [Pos(cls, opt=True) for _ in range(mx - mn)]
    if not anch:
        # unanchored: a leading x? or x* changes no match end, and x+ ends where x does
        while ps and ps[0].opt:
            ps.pop(0)
        if ps:
            ps[0].rep = False
    if not ps:
        return "can match the empty string"
    if ps[0].opt:
        return "an anchored pattern can't start with an optional atom"
    run = 0
    for p in ps:
        run = run + 1 if p.opt else 0
        if run >= SEG:
            return "a run of %d+ optional positions (max %d)" % (SEG, SEG - 1)
    return ps


def runs(ps):
    """the windows [s-1, e] (relative) of each run of optional positions"""
    out, s = [], None
    for j, p in enumerate(ps + [Pos(0)]):
        if p.opt and s is None:
            s = j
        elif not p.opt and s is not None:
            out.append((s - 1, j - 1))
            s = None
    return out


class Rule:
    def __init__(self, idx, rid, proto, port, regex, flags, msg, line=0):
        self.idx, self.id, self.proto, self.port = idx, rid, proto, port
        self.regex, self.flags, self.msg, self.line = regex, flags, msg, line
        icase = "i" in flags
        self.subs = []                    # (anchored, positions)
        for anch, tree in Parser(regex, icase).parse():
            for flat in expand(tree):
                ps = positions(flat, anch)
                if isinstance(ps, str):
                    raise RuleError("/%s/: %s" % (regex, ps))
                self.subs.append((anch, ps))
        if len(self.subs) > MAX_ALT:
            raise RuleError("/%s/ expands into more than %d alternatives" % (regex, MAX_ALT))


def parse_rules(text):
    rules, seen = [], set()
    for ln, line in enumerate(text.splitlines(), 1):
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        m = re.match(r"(\d+)\s+(\w+)\s+(\w+)\s+/(.*)/([a-z]*)(\s+(.*))?$", s)
        if not m:
            raise RuleError("line %d: expected '<id> <proto> <port> /regex/flags [message]'" % ln)
        rid = int(m.group(1))
        if not 1 <= rid <= 65535 or rid in seen:
            raise RuleError("line %d: id must be 1..65535 and unique" % ln)
        seen.add(rid)
        proto = m.group(2).lower()
        if proto not in PROTO:
            raise RuleError("line %d: proto is tcp, udp or any" % ln)
        port = 0 if m.group(3).lower() == "any" else int(m.group(3))
        if not 0 <= port <= 65535:
            raise RuleError("line %d: bad port" % ln)
        if set(m.group(5)) - set("i"):
            raise RuleError("line %d: the only flag is i" % ln)
        try:
            rules.append(Rule(len(rules), rid, PROTO[proto], port, m.group(4), m.group(5), m.group(7) or "", ln))
        except RuleError as e:
            raise RuleError("line %d: %s" % (ln, e))
    if len(rules) > NRULE:
        raise RuleError("%d rules, the board holds %d" % (len(rules), NRULE))
    return rules


class Image:
    """the laid-out rule set: masks as Python ints (bit p = position p) + the byte image"""

    def __init__(self, rules, npos=NPOS):
        self.npos, self.rules = npos, rules
        self.B = [0] * 256
        self.mask = {k: 0 for k in MASKS}
        self.posmap = [0] * npos
        self.where = []                   # (rule idx, first position, positions)
        p = 0
        for r in rules:
            for anch, ps in r.subs:
                p = self.place(p, ps, r, anch)
        self.used = p

    def place(self, p, ps, r, anch):
        if anch and p > 0:
            p += 1                        # a dead position in front: nothing shifts into the start
        for _ in range(SEG):
            if all((p + a) // SEG == (p + b) // SEG for a, b in runs(ps)):
                break
            p += 1
        if p + len(ps) > self.npos:
            raise RuleError("out of positions: the rules need more than %d" % self.npos)
        for j, q in enumerate(ps):
            bit = 1 << (p + j)
            for c in range(256):
                if q.cls >> c & 1:
                    self.B[c] |= bit
            if q.opt:
                self.mask["A"] |= bit
            if q.rep:
                self.mask["R"] |= bit
        self.mask["IA" if anch else "I"] |= 1 << p
        last = max(j for j, q in enumerate(ps) if not q.opt)
        for j in range(last, len(ps)):            # a match ends at the last required position or after it
            self.mask["M"] |= 1 << (p + j)
            self.posmap[p + j] = r.idx
        self.where.append((r.idx, p, len(ps)))
        return p + len(ps)

    def regions(self):
        """{region: bytes} as the board's address map has them"""
        nb = self.npos // 8
        b = b"".join(self.B[c].to_bytes(nb, "little") for c in range(256))
        m = b"".join(self.mask[k].to_bytes(nb, "little") for k in MASKS)
        pm = bytes(self.posmap)
        ru = b"".join(struct.pack(">HBBHH", r.id, r.proto, 0, r.port, 0) for r in self.rules)
        ru += bytes(8 * (NRULE - len(self.rules)))
        return {REG_B: b, REG_MASK: m, REG_POS: pm, REG_RULE: ru}

    def writes(self, chunk=1024):
        """(address, data) pieces covering the whole image"""
        out = []
        for reg, data in self.regions().items():
            for o in range(0, len(data), chunk):
                out.append(((reg << 16) | o, data[o:o + chunk]))
        return out


def compile_file(path, npos=NPOS):
    return Image(parse_rules(open(path).read()), npos)


if __name__ == "__main__":
    img = compile_file(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else NPOS)
    print("%d rules, %d sub-patterns, %d of %d positions used" %
          (len(img.rules), len(img.where), img.used, img.npos))
    for r in img.rules:
        print("  %5d %-4s %-5s /%s/%s  %d sub-pattern(s)%s" % (
            r.id, {0: "any", 6: "tcp", 17: "udp"}[r.proto], r.port or "any", r.regex, r.flags,
            len(r.subs), "  " + r.msg if r.msg else ""))

"""Bit-exact model of the hardware gzip compressor (deflate/rtl). This file is the spec: the RTL
must produce the very same bytes for the same input and parameters, and stock gunzip / Python's
zlib must give the input back.

The algorithm, step by step (each choice is the RTL's, so ties and limits matter):

LZ77 (greedy, hash chains)
  * history: the last 2**WB bytes; a match may reach back at most DMAX = 2**WB - 512 bytes (the
    other 512 are the look-ahead the input side fills ahead of the matcher)
  * hash of the 3 bytes at p: ((b0 << 10) ^ (b1 << 5) ^ b2) & (2**HB - 1)   (zlib's, HB = 15)
  * head[hash] holds the newest position with that hash, prev[p mod 2**WB] the one before it;
    positions are kept mod 2**16 (16-bit tags); head starts all 0
  * every position with 3 bytes left is inserted, also the ones inside a match
  * at p (with avail = min(258, bytes left) >= 3): insert p, then walk the chain from the old
    head: candidate c has distance d = (p - c) mod 2**16; stop when d == 0, d > DMAX, d > p, d not
    bigger than the last candidate's d, or MAXCHAIN candidates were looked at. Each candidate is
    compared byte by byte up to avail; a longer match than the best so far (strictly: the nearest
    wins a tie) becomes the best, and reaching NICE (or avail) ends the walk
  * best >= 3: a (length, distance) pair and p += length; else a literal and p += 1

Blocks
  * a block ends after the symbol that makes it SYMMAX symbols or RAWLIM raw bytes, or at the end
    of the input. The last block has BFINAL = 1; it is empty when the input is, or when the
    block before it ended full on the last symbol (the hardware can't see the end coming)
  * each block is sent the cheapest of three ways (exact bit counts): stored (when no smaller),
    else dynamic Huffman when smaller than fixed, else fixed
  * dynamic trees: counts -> (count, symbol) sorted ascending -> Moffat-Katajainen in-place code
    lengths -> limited to 15 (7 for the code-length code) with miniz's rule -> lengths handed out
    longest first along the sorted order -> canonical codes. A tree with fewer than two symbols
    used gets symbol 0 or 1 added with count 1 (zlib does the same)
  * HLIT/HDIST cover the last used code; the literal and distance lengths are run-length coded
    as one sequence (16: repeat the last 3-6 times, 17: 3-10 zeros, 18: 11-138 zeros)

gzip: 10-byte header 1f 8b 08 00 00000000 00 ff, the deflate stream, CRC-32 and the length mod
2**32, both little endian.
"""
import struct
import zlib

# ---- DEFLATE tables (RFC 1951) ---------------------------------------------------------------
LEN_BASE = [3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59,
            67, 83, 99, 115, 131, 163, 195, 227, 258]
LEN_EXTRA = [0] * 8 + [1] * 4 + [2] * 4 + [3] * 4 + [4] * 4 + [5] * 4 + [0]
DIST_BASE = [1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769,
             1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577]
DIST_EXTRA = [0, 0, 0, 0] + [i // 2 for i in range(2, 28)]
CL_ORDER = [16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15]

# length (3..258) -> code index 0..28; distance (1..32768) -> code 0..29
LEN_CODE = [0] * 259
for _i, _b in enumerate(LEN_BASE):
    for _l in range(_b, (LEN_BASE[_i + 1] if _i + 1 < 29 else 259)):
        LEN_CODE[_l] = _i
LEN_CODE[258] = 28


def dist_code(d):
    for i in range(29, -1, -1):
        if d >= DIST_BASE[i]:
            return i
    raise ValueError(d)


FIXED_LIT_LEN = [8] * 144 + [9] * 112 + [7] * 24 + [8] * 8      # 288 (286, 287 never used)
FIXED_DIST_LEN = [5] * 30

DEFAULTS = dict(WB=15, HB=15, MAXCHAIN=16, NICE=258, SYMMAX=8192, RAWLIM=16384)


# ---- LZ77 ------------------------------------------------------------------------------------
def lz77(data, WB=15, HB=15, MAXCHAIN=16, NICE=258, stats=None):
    """-> list of symbols: int (a literal byte) or (length, distance)"""
    n = len(data)
    DMAX = (1 << WB) - 512
    head = [0] * (1 << HB)
    prev = [0] * (1 << WB)
    hmask, wmask = (1 << HB) - 1, (1 << WB) - 1

    def h(p):
        return ((data[p] << 10) ^ (data[p + 1] << 5) ^ data[p + 2]) & hmask

    def insert(p):
        k = h(p)
        c = head[k]
        prev[p & wmask] = c
        head[k] = p & 0xFFFF
        return c

    out, p = [], 0
    cands = 0
    while p < n:
        avail = min(258, n - p)
        if avail < 3:
            out.append(data[p])
            p += 1
            continue
        c = insert(p)
        best, bestd, lastd = 2, 0, 0
        for _ in range(MAXCHAIN):
            d = (p - c) & 0xFFFF
            if d == 0 or d > DMAX or d > p or d <= lastd:
                break
            cands += 1
            q = p - d
            L = 0
            while L < avail and data[q + L] == data[p + L]:
                L += 1
            if L > best:
                best, bestd = L, d
                if L >= NICE or L == avail:
                    break
            lastd = d
            c = prev[q & wmask]
        if best >= 3:
            out.append((best, bestd))
            for k in range(p + 1, p + best):
                if n - k >= 3:
                    insert(k)
            p += best
        else:
            out.append(data[p])
            p += 1
    if stats is not None:
        stats["candidates"] = stats.get("candidates", 0) + cands
    return out


# ---- Huffman code lengths --------------------------------------------------------------------
def moffat(keys):
    """Moffat-Katajainen in-place minimum-redundancy lengths. keys: weights sorted ascending
    (len >= 2). Returns the depth of each, in the same order (as miniz's
    tdefl_calculate_minimum_redundancy)."""
    A = list(keys)
    n = len(A)
    if n == 1:
        return [1]
    A[0] += A[1]
    root, leaf = 0, 2
    for nxt in range(1, n - 1):
        if leaf >= n or A[root] < A[leaf]:
            A[nxt] = A[root]
            A[root] = nxt
            root += 1
        else:
            A[nxt] = A[leaf]
            leaf += 1
        if leaf >= n or (root < nxt and A[root] < A[leaf]):
            A[nxt] = A[nxt] + A[root]
            A[root] = nxt
            root += 1
        else:
            A[nxt] = A[nxt] + A[leaf]
            leaf += 1
    A[n - 2] = 0
    for nxt in range(n - 3, -1, -1):
        A[nxt] = A[A[nxt]] + 1
    avbl, used, dpth, root, nxt = 1, 0, 0, n - 2, n - 1
    while avbl > 0:
        while root >= 0 and A[root] == dpth:
            used += 1
            root -= 1
        while avbl > used:
            A[nxt] = dpth
            nxt -= 1
            avbl -= 1
        avbl, dpth, used = 2 * used, dpth + 1, 0
    return A


def code_lengths(freq, maxlen):
    """counts -> code lengths (0 = unused)"""
    f = list(freq)
    used = [s for s in range(len(f)) if f[s]]
    if len(used) == 0:
        f[0] = f[1] = 1
    elif len(used) == 1:
        f[1 if used[0] == 0 else 0] = 1
    syms = sorted((f[s], s) for s in range(len(f)) if f[s])
    depth = moffat([k for k, _ in syms])
    num = [0] * 33
    for d in depth:
        num[d] += 1
    for i in range(maxlen + 1, 33):
        num[maxlen] += num[i]
        num[i] = 0
    total = sum(num[i] << (maxlen - i) for i in range(1, maxlen + 1))
    while total != (1 << maxlen):
        num[maxlen] -= 1
        for i in range(maxlen - 1, 0, -1):
            if num[i]:
                num[i] -= 1
                num[i + 1] += 2
                break
        total -= 1
    lens = [0] * len(f)
    k = 0
    for i in range(maxlen, 0, -1):
        for _ in range(num[i]):
            lens[syms[k][1]] = i
            k += 1
    return lens


def canonical(lens):
    """lengths -> codes, already bit-reversed (sent LSB first)"""
    maxl = max(lens) if lens else 0
    bl = [0] * (maxl + 2)
    for l in lens:
        if l:
            bl[l] += 1
    code, nxt = 0, [0] * (maxl + 2)
    for b in range(1, maxl + 1):
        code = (code + bl[b - 1]) << 1 if b > 1 else 0
        nxt[b] = code
    out = []
    for l in lens:
        if l:
            c = nxt[l]
            nxt[l] += 1
            out.append(int(format(c, "0%db" % l)[::-1], 2))
        else:
            out.append(0)
    return out


def rle(seq):
    """code-length sequence -> list of (cl symbol, extra value, extra bits)"""
    out, i, n = [], 0, len(seq)
    while i < n:
        v = seq[i]
        r = 1
        while i + r < n and seq[i + r] == v:
            r += 1
        i += r
        if v == 0:
            while r >= 11:
                k = min(r, 138)
                out.append((18, k - 11, 7))
                r -= k
            if r >= 3:
                out.append((17, r - 3, 3))
                r = 0
            out += [(0, 0, 0)] * r
        else:
            out.append((v, 0, 0))
            r -= 1
            while r >= 3:
                k = min(r, 6)
                out.append((16, k - 3, 2))
                r -= k
            out += [(v, 0, 0)] * r
    return out


# ---- bit writer ------------------------------------------------------------------------------
class Bits:
    def __init__(self):
        self.buf = bytearray()
        self.acc = 0
        self.n = 0

    def put(self, v, nb):
        self.acc |= (v & ((1 << nb) - 1)) << self.n
        self.n += nb
        while self.n >= 8:
            self.buf.append(self.acc & 0xFF)
            self.acc >>= 8
            self.n -= 8

    def align(self):
        if self.n:
            self.put(0, 8 - self.n)

    @property
    def bitpos(self):
        return self.n


# ---- one block -------------------------------------------------------------------------------
def block_plan(syms, raw_len, bitpos):
    """Everything the RTL works out for a block: counts, trees, bit costs, the choice."""
    lf, df = [0] * 286, [0] * 30
    extra = 0
    for s in syms:
        if isinstance(s, int):
            lf[s] += 1
        else:
            L, d = s
            lc, dc = LEN_CODE[L], dist_code(d)
            lf[257 + lc] += 1
            df[dc] += 1
            extra += LEN_EXTRA[lc] + DIST_EXTRA[dc]
    lf[256] += 1
    llen = code_lengths(lf, 15)
    dlen = code_lengths(df, 15)
    hlit = max(257, max(i for i in range(286) if llen[i]) + 1)
    hdist = max(1, max([i for i in range(30) if dlen[i]] or [0]) + 1)
    seq = llen[:hlit] + dlen[:hdist]
    r = rle(seq)
    cf = [0] * 19
    for c, _, _ in r:
        cf[c] += 1
    clen = code_lengths(cf, 7)
    hclen = max(4, max(i for i in range(19) if clen[CL_ORDER[i]]) + 1)
    fixed = 3 + sum(lf[i] * FIXED_LIT_LEN[i] for i in range(286)) + sum(df) * 5 + extra
    dyn = (3 + 14 + 3 * hclen + sum(clen[c] + e for c, _, e in r)
           + sum(lf[i] * llen[i] for i in range(286)) + sum(df[i] * dlen[i] for i in range(30)) + extra)
    stored = 3 + ((8 - (bitpos + 3) % 8) % 8) + 32 + 8 * raw_len
    if stored < min(fixed, dyn):
        kind = 0
    elif dyn < fixed:
        kind = 2
    else:
        kind = 1
    return dict(kind=kind, lf=lf, df=df, llen=llen, dlen=dlen, clen=clen, hlit=hlit, hdist=hdist,
                hclen=hclen, rle=r, bits=(stored, fixed, dyn))


def put_syms(bw, syms, lcode, llen, dcode, dlen):
    for s in syms:
        if isinstance(s, int):
            bw.put(lcode[s], llen[s])
        else:
            L, d = s
            lc, dc = LEN_CODE[L], dist_code(d)
            bw.put(lcode[257 + lc], llen[257 + lc])
            bw.put(L - LEN_BASE[lc], LEN_EXTRA[lc])
            bw.put(dcode[dc], dlen[dc])
            bw.put(d - DIST_BASE[dc], DIST_EXTRA[dc])
    bw.put(lcode[256], llen[256])


def put_block(bw, syms, raw, final, info=None):
    plan = block_plan(syms, len(raw), bw.bitpos)
    if info is not None:
        info.append(dict(kind=plan["kind"], nsyms=len(syms), raw=len(raw), bits=plan["bits"]))
    kind = plan["kind"]
    bw.put(final, 1)
    bw.put(kind, 2)
    if kind == 0:
        bw.align()
        bw.put(len(raw), 16)
        bw.put(len(raw) ^ 0xFFFF, 16)
        for b in raw:
            bw.put(b, 8)
    elif kind == 1:
        put_syms(bw, syms, canonical(FIXED_LIT_LEN), FIXED_LIT_LEN, canonical(FIXED_DIST_LEN),
                 FIXED_DIST_LEN)
    else:
        llen, dlen, clen = plan["llen"], plan["dlen"], plan["clen"]
        bw.put(plan["hlit"] - 257, 5)
        bw.put(plan["hdist"] - 1, 5)
        bw.put(plan["hclen"] - 4, 4)
        for i in range(plan["hclen"]):
            bw.put(clen[CL_ORDER[i]], 3)
        ccode = canonical(clen)
        for c, v, e in plan["rle"]:
            bw.put(ccode[c], clen[c])
            bw.put(v, e)
        put_syms(bw, syms, canonical(llen), llen, canonical(dlen), dlen)


def split_blocks(syms, SYMMAX=8192, RAWLIM=16384):
    """-> list of (symbols, raw length)"""
    blocks, cur, raw = [], [], 0
    for s in syms:
        cur.append(s)
        raw += 1 if isinstance(s, int) else s[0]
        if len(cur) >= SYMMAX or raw >= RAWLIM:
            blocks.append((cur, raw))
            cur, raw = [], 0
    blocks.append((cur, raw))       # the last block (empty when the input ended on a full one)
    return blocks


def deflate(data, info=None, stats=None, **kw):
    p = dict(DEFAULTS)
    p.update(kw)
    assert p["RAWLIM"] + 257 <= (1 << p["WB"]) - 511, "a stored block must fit in the history"
    syms = lz77(data, p["WB"], p["HB"], p["MAXCHAIN"], p["NICE"], stats)
    bw = Bits()
    pos = 0
    blocks = split_blocks(syms, p["SYMMAX"], p["RAWLIM"])
    for i, (bs, raw) in enumerate(blocks):
        put_block(bw, bs, data[pos:pos + raw], int(i == len(blocks) - 1), info)
        pos += raw
    bw.align()
    return bytes(bw.buf)


GZ_HEADER = bytes([0x1F, 0x8B, 8, 0, 0, 0, 0, 0, 0, 0xFF])


def gzip(data, info=None, stats=None, **kw):
    return (GZ_HEADER + deflate(data, info, stats, **kw)
            + struct.pack("<II", zlib.crc32(data) & 0xFFFFFFFF, len(data) & 0xFFFFFFFF))


# ---- self-test ---------------------------------------------------------------------------------
def _corpus():
    import os
    import random
    rnd = random.Random(1)
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(os.path.dirname(here))
    out = {"empty": b"", "one": b"a", "two": b"ab", "three": b"abc", "aaaa": b"a" * 1000,
           "random4k": bytes(rnd.randrange(256) for _ in range(4096)),
           "abab": b"ab" * 40000, "zeros100k": bytes(100000)}
    for name in ("netstack/rtl/net_engine.sv", "README.md", "jpeg/model/jpeg_model.py"):
        out[name] = open(os.path.join(root, name), "rb").read()
    big = b"".join(open(os.path.join(root, "netstack/rtl", f), "rb").read()
                   for f in sorted(os.listdir(os.path.join(root, "netstack/rtl"))))
    out["netstack-rtl"] = big
    words = [bytes(rnd.choice(b"etaoinshrdlu") for _ in range(rnd.randrange(1, 9))) for _ in range(300)]
    out["words"] = b" ".join(rnd.choice(words) for _ in range(30000))
    return out


if __name__ == "__main__":
    import gzip as gz
    import sys
    import time
    kw = {}
    for a in sys.argv[1:]:
        k, v = a.split("=")
        kw[k] = int(v)
    tot_in = tot_out = tot_z = 0
    for name, d in _corpus().items():
        t = time.time()
        info, st = [], {}
        g = gzip(d, info, st, **kw)
        assert gz.decompress(g) == d, name
        z = len(gz.compress(d, 6))
        tot_in, tot_out, tot_z = tot_in + len(d), tot_out + len(g), tot_z + z
        kinds = "".join("SFD"[b["kind"]] for b in info)
        print("%-28s %7d -> %7d  (gzip -6 %7d)  cand/B %.2f  blocks %s  %.1fs" % (
            name, len(d), len(g), z, st.get("candidates", 0) / max(1, len(d)), kinds[:20],
            time.time() - t))
    print("total %d -> %d (%.1f%%), gzip -6 %d (%.1f%%)" % (tot_in, tot_out, 100 * tot_out / tot_in,
                                                          tot_z, 100 * tot_z / tot_in))

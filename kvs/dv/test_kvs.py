"""Block tests of the hardware memcached server (kvs/rtl/kv_engine.sv) under Verilator.

    python3 -m pytest -q kvs/dv/test_kvs.py          (make -C kvs test)

Every test makes a list of request datagrams (memcached UDP frames, each with the "current time"
in seconds it arrives at), runs them through the RTL (dv/tb/kv_tb.sv: kv_engine + ddr_bridge +
the MIG model) and through the reference model (kvs/model/kv_model.py), and requires the same
answer datagrams, byte for byte and in the same order, and at the end the same DDR2 contents,
word for word (index, slab pages, every item header and byte).
"""
import os
import random
import struct
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(ROOT, "model"))
sys.path.insert(0, HERE)
import kv_model as M      # noqa: E402
import mcgen              # noqa: E402

BUILD = os.path.join(HERE, "build")
RTL = [os.path.join(REPO, "netstack", "rtl", "net_pkg.sv")] + \
    [os.path.join(ROOT, "rtl", l.strip()) for l in open(os.path.join(ROOT, "rtl", "kvs.f")) if l.strip()] + \
    [os.path.join(REPO, "rtl", "ddr", f) for f in ("async_fifo.sv", "ddr_bridge.sv", "mig_ui_model.sv")]
TB = os.path.join(HERE, "tb", "kv_tb.sv")
PC_IP = 0xC0A80701
SMALL = dict(hb=6, pw=8, npages=8, sweep=16, mem_aw=12)


def build(top, srcs, params, tag, extra=()):
    obj = os.path.join(BUILD, "obj_%s_%s" % (top, tag))
    exe = os.path.join(obj, "V" + top)
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    os.makedirs(obj, exist_ok=True)
    cmd = (["verilator", "--binary", "--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
            "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-INITIALDLY", "--x-initial", "unique", "--x-assign", "unique",
            "--top-module", top, "--Mdir", obj, "-o", "V" + top]
           + list(extra) + ["-G%s=%d" % kv for kv in params.items()] + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def tb_params(cfg):
    return {"HB": cfg["hb"], "PW": cfg["pw"], "NPAGES": cfg["npages"], "SWEEP": cfg["sweep"],
            "MEM_AW": cfg["mem_aw"], "DDR_STALL": cfg.get("ddr_stall", 0)}


def run_rtl(name, dgrams, cfg=SMALL, gap=0, stall=0, quiet=1, seed=1, maxcyc=None):
    """dgrams: list of (now, dport, sip, sport, payload) -> (answers, drops, memory words)"""
    params = tb_params(cfg)
    tag = "_".join("%s%d" % kv for kv in sorted(params.items()))
    exe = build("kv_tb", RTL + [TB], params, tag)
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    fin, fout, fmem = (os.path.join(d, f) for f in ("in.txt", "out.txt", "mem.txt"))
    with open(fin, "w") as f:
        for now, dport, sip, sport, pl in dgrams:
            f.write("%d %d %08x %d %d\n%s\n" % (now, dport, sip, sport, len(pl), " ".join("%02x" % b for b in pl)))
    args = [exe, "+in=" + fin, "+out=" + fout, "+mem=" + fmem, "+gap=%d" % gap, "+stall=%d" % stall,
            "+quiet=%d" % quiet, "+seed=%d" % seed,
            "+maxcyc=%d" % (maxcyc or 200_000 + 40_000 * len(dgrams)), "+verilator+rand+reset+2", "+verilator+seed+%d" % (seed + 1)]
    r = subprocess.run(args, cwd=d, capture_output=True, text=True, timeout=3600)
    assert "DONE" in r.stdout and "RULE" not in r.stdout, r.stdout[-3000:] + r.stderr[-3000:]
    out, drops = [], set()
    for line in open(fout):
        f = line.split()
        if f[0] == "DROP":
            drops.add(int(f[1]))
            continue
        out.append((int(f[0], 16), int(f[1]), int(f[2]), bytes(int(x, 16) for x in f[4:])))
    mem = {}
    for line in open(fmem):
        a, v = line.split()
        mem[int(a, 16)] = bytes.fromhex(v)[::-1]           # little-endian bytes
    return out, drops, mem, r.stdout


def run_model(dgrams, cfg=SMALL, drops=()):
    k = M.KVS(hb=cfg["hb"], pw=cfg["pw"], npages=cfg["npages"], sweep=cfg["sweep"])
    out = []
    for i, (now, dport, sip, sport, pl) in enumerate(dgrams):
        if i in drops:
            k.st["rx_dropped"] += 1
            continue
        if dport != M.PORT:
            continue
        for p in k.datagram(pl, now):
            out.append((sip, sport, M.PORT, p))
    mem = {a: v for a, v in k.mem.w.items() if v != bytes(16)}
    return out, mem, k


def check(name, dgrams, cfg=SMALL, **kw):
    rtl, drops, rmem, log = run_rtl(name, dgrams, cfg, **kw)
    if kw.get("quiet", 1):
        assert not drops, drops
    ref, mmem, k = run_model(dgrams, cfg, drops)
    for i, (a, b) in enumerate(zip(rtl, ref)):
        if a != b:
            raise AssertionError("answer %d differs\n rtl %r\n ref %r" % (i, a, b))
    assert len(rtl) == len(ref), (len(rtl), len(ref), rtl[len(ref):][:3], ref[len(rtl):][:3])
    diff = sorted(set(rmem) | set(mmem))
    bad = [a for a in diff if rmem.get(a, bytes(16)) != mmem.get(a, bytes(16))]
    if bad:
        a = bad[0]
        raise AssertionError("%d DDR2 words differ, first %#x\n rtl %s\n ref %s" % (
            len(bad), a, rmem.get(a, bytes(16)).hex(), mmem.get(a, bytes(16)).hex()))
    return rtl, k, log


def frames(texts, now=2, rid0=1, sport=40000):
    return [(now, M.PORT, PC_IP, sport, M.request(t, rid0 + i)) for i, t in enumerate(texts)]


def test_smoke():
    check("smoke", frames([b"set a 5 0 3\r\nabc\r\n", b"get a b\r\n", b"gets a\r\n", b"version\r\n",
                           b"set n 0 0 2\r\n10\r\ndecr n 1\r\nget n\r\n", b"incr n 100\r\nget n\r\n",
                           b"delete a\r\nget a\r\n", b"stats\r\n"]))


def traffic(seed, n, quirky, step=(0, 0, 0, 1, 2), flush=0.15, **genkw):
    """n random request datagrams from mcgen, the clock moving on a few seconds now and then"""
    g = mcgen.Gen(seed, quirky=quirky, flush=flush, **genkw)
    r = random.Random(seed + 7)
    now, out = 2, []
    for i in range(n):
        now += r.choice(step)
        out.append((now, M.PORT, PC_IP, 40000 + r.randrange(3), M.request(g.datagram(), r.randrange(65536))))
    return out


def test_random_plain():
    check("random_plain", traffic(11, 400, False))


def test_random_quirky():
    check("random_quirky", traffic(12, 400, True))


def test_evict():
    """values up to 2 KB over many keys: the small store (8 pages of 4 KB) evicts all the time"""
    keys = [b"key%d" % i for i in range(300)]
    _, k, _ = check("evict", traffic(13, 600, False, flush=0, keys=keys, max_vlen=1900))
    assert k.st["evictions"] > 50 and k.st["reclaimed"] > 0, k.st


def test_conflict():
    """a tiny index (8 buckets x 4 entries): keys whose two buckets are both full push one out"""
    keys = [b"c%d" % i for i in range(80)]
    cfg = dict(SMALL, hb=3)
    _, k, _ = check("conflict", traffic(17, 400, False, flush=0, keys=keys, max_vlen=40), cfg)
    assert k.st["conflict_evictions"] > 10, k.st


def test_cas():
    """cas with the right and wrong numbers, after gets, incr, append and touch"""
    t = [b"set c 0 0 1\r\na\r\ngets c\r\n", b"cas c 0 0 1 1\r\nb\r\ncas c 0 0 1 1\r\nc\r\ngets c\r\n",
         b"append c 0 0 1\r\nd\r\ngets c\r\ncas c 3 0 2 3\r\n12\r\nincr c 5\r\ngets c\r\n",
         b"touch c 100\r\ncas c 0 0 1 5 noreply\r\nz\r\ngets c\r\ncas nokey 0 0 1 1\r\nq\r\n",
         b"flush_all\r\ncas c 0 0 1 6\r\ny\r\nstats\r\n"]
    _, k, _ = check("cas", frames(t))
    assert k.st["cas_hits"] == 3 and k.st["cas_badval"] == 1 and k.st["cas_misses"] == 2, k.st


def test_expiry():
    """short lifetimes and a clock that jumps: expired items, reclaimed slots, delayed flush_all"""
    keys = [b"e%d" % i for i in range(200)]
    d = traffic(14, 600, True, step=(0, 1, 1, 3), flush=0.05, keys=keys, max_vlen=1000,
                exptimes=(b"0", b"1", b"2", b"5", b"-1", b"2592000", b"2592001"))
    d += frames([b"flush_all 3\r\n", b"set f 0 0 1\r\nx\r\nget f\r\n"], now=d[-1][0])
    d += frames([b"get f\r\nstats\r\n"], now=d[-1][0] + 5)
    _, k, _ = check("expiry", d)
    assert k.st["get_expired"] > 0 and k.st["reclaimed"] > 0, k.st


def test_big_answers():
    """answers longer than one datagram (split in 1400-byte pieces) and past 8 KB (the error)"""
    sets = [b"set b%d 0 0 1800\r\n%s\r\n" % (i, bytes([65 + i]) * 1800) for i in range(6)]
    gets = [b"get b0\r\n", b"get b0 b1 b2\r\n", b"gets b0 b1 b2 b3\r\n", b"get b0 b1 b2 b3 b4 b5\r\n",
            b"version\r\nget b0 b1 b2 b3 b4 b5\r\nversion\r\n", b"get b0 b1\r\nget b2 b3\r\nget b4\r\nstats\r\n",
            b"get b0 b1 b2 b3\r\nstats\r\nstats\r\n"]
    cfg = dict(SMALL, npages=16, mem_aw=13)
    rtl, _, _ = check("big_answers", frames(sets + gets), cfg)
    assert max(len(p[3]) for p in rtl) == 1408


def test_handshakes():
    """gaps in the input, a stack that is slow to take bytes, a DDR2 that stalls"""
    cfg = dict(SMALL, ddr_stall=30)
    check("handshakes", traffic(15, 250, True), cfg, gap=20, stall=40, seed=3)


def test_restart():
    """a client that restarts (new port, request IDs from 0 again, mid-conversation) gets answers
    like any other: the server keeps no per-client state, so nothing locks it out"""
    a = [(2, M.PORT, PC_IP, 40000, M.request(b"set r 0 0 1\r\n1\r\nget r\r\n", i)) for i in range(5)]
    b = [(3, M.PORT, PC_IP, 40001, M.request(b"incr r 1\r\nget r\r\n", i)) for i in range(5)]
    c = [(3, M.PORT, PC_IP, 40000, M.request(b"get r\r\n", 0))]
    rtl, _, _ = check("restart", a + b + c)
    assert len(rtl) == 11 and rtl[-1][3].endswith(b"VALUE r 0 1\r\n6\r\nEND\r\n")


def test_bad_frames():
    """frames memcached ignores: short, multi-datagram requests, other ports"""
    d = [(2, M.PORT, PC_IP, 40000, b"\x00\x01\x00\x00"),
         (2, M.PORT, PC_IP, 40000, struct.pack(">HHHH", 1, 0, 2, 0) + b"version\r\n"),
         (2, M.PORT, PC_IP, 40000, struct.pack(">HHHH", 1, 0, 0, 0) + b"version\r\n"),
         (2, 1234, PC_IP, 40000, M.request(b"version\r\n")),
         (2, M.PORT, PC_IP, 40000, M.request(b"")),
         (2, M.PORT, PC_IP, 40000, M.request(b"version\r\n"))]
    rtl, _, _ = check("bad_frames", d)
    assert len(rtl) == 1


def test_burst():
    """datagrams back to back: with both request slots busy the next one is dropped and counted
    (rx_dropped); every one that got in is answered exactly as the model answers it"""
    d = traffic(16, 200, False, step=(0,))
    d.append((d[-1][0], M.PORT, PC_IP, 40000, M.request(b"stats\r\n")))
    rtl, drops, _, _ = run_rtl("burst", d, quiet=0)
    ref, _, k = run_model(d, drops=drops)
    assert drops and rtl == ref, (len(drops), len(rtl), len(ref))


def fuzz(seed, n):
    """mcgen traffic with bytes flipped, inserted (NUL, CR, LF, tab, space, digits), cut out,
    copied or cut short, plus lines memcached handles in odd ways (hundreds of keys or tokens,
    keys of 249..600 bytes, lines with no end, runs of empty lines) and broken frame headers"""
    r = random.Random(seed)
    g = mcgen.Gen(seed, quirky=True, flush=0.05, max_vlen=600)

    def mutate(b):
        b = bytearray(b)
        for _ in range(r.choice([1, 1, 2, 3, 6])):
            k, i = r.random(), r.randrange(len(b) + 1)
            if k < 0.25 and b:
                b[min(i, len(b) - 1)] = r.choice([0, 9, 10, 13, 32, 0x7F, 0xFF, r.randrange(256)])
            elif k < 0.45:
                b[i:i] = r.choice([b"\r", b"\n", b" ", b"\t", b"\0", b"\r\n", b"noreply", b"-", b"9" * 25])
            elif k < 0.6:
                del b[i:i + r.randrange(1, 20)]
            elif k < 0.7:
                del b[i:]
            elif k < 0.8:
                j = r.randrange(len(b) + 1)
                b[i:i] = b[j:j + r.randrange(1, 40)]
            else:
                b[i:i] = bytes(r.randrange(256) for _ in range(r.randrange(1, 30)))
        return bytes(b)

    def odd():
        c = r.randrange(7)
        if c == 0:
            return b"get " + b" ".join(b"k%d" % r.randrange(12) for _ in range(r.randrange(20, 200))) + b"\r\n"
        if c == 1:
            return b"set " + b" ".join(b"%d" % r.randrange(100) for _ in range(r.randrange(5, 40))) + b"\r\nab\r\n"
        if c == 2:
            return b"get k1 " + b"z" * r.choice([249, 250, 251, 252, 600]) + b" k2\r\n"
        if c == 3:
            return bytes(r.choice(b"ab \t\r\0") for _ in range(r.randrange(100, 1390)))
        if c == 4:
            v = r.randrange(1300)
            return b"set k%d 0 0 %d\r\n%s\r\n" % (r.randrange(12), v, bytes(r.randrange(256) for _ in range(v)))
        if c == 5:
            return b"\r\n" * r.randrange(1, 300)
        return b"incr k%d %s\r\n" % (r.randrange(12), r.choice([b"18446744073709551615", b"1" * 30, b"0x10", b" 5"]))

    now, out = 2, []
    for _ in range(n):
        now += r.choice((0, 0, 0, 1, 3))
        if r.random() < 0.03:
            out.append((now, M.PORT, PC_IP, 40000, bytes(r.randrange(256) for _ in range(r.randrange(12)))))
            continue
        k = r.random()
        p = mutate(g.datagram()) if k < 0.4 else odd() if k < 0.6 else g.datagram()
        out.append((now, M.PORT, PC_IP, 40000 + r.randrange(3), M.request(p[:1400], r.randrange(65536))))
    return out


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_fuzz(seed):
    cfg = [SMALL, dict(SMALL, hb=3), dict(SMALL, npages=16, mem_aw=13)][seed % 3]
    check("fuzz%d" % seed, fuzz(seed, 300), cfg)

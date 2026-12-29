"""Block tests of the gzip compressor (deflate/rtl/dfl_gzip.sv) under Verilator.

    python3 -m pytest -q deflate/dv/test_deflate.py          (make -C deflate test)

Every file is compressed by the RTL and by the model (deflate/model/dfl_model.py): the two .gz
files must be byte for byte the same, and stock gunzip (and Python's zlib) must give the input
back. The corpus covers the edge cases (empty, 1-3 bytes, runs, incompressible data that goes out
stored, a block ending exactly on the last symbol, matches at the longest distance, inputs past
64 KiB where the 16-bit position tags wrap) and real text and source. The tests also run with
other parameters (small history, short chains, tiny blocks) and with random gaps in the input
and stalls on the output.
"""
import gzip
import os
import random
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(ROOT, "model"))
import dfl_model as M      # noqa: E402

BUILD = os.path.join(HERE, "build")
VCOV = os.environ.get("DFL_VCOV") == "1"
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
RTL_ALL = [os.path.join(ROOT, "rtl", l.strip()) for l in open(os.path.join(ROOT, "rtl", "deflate.f")) if l.strip()]
RTL = [f for f in RTL_ALL if not f.endswith("dfl_udp.sv")]      # the compressor alone (no netstack)


def build(top, srcs, params, tag):
    name = "%s_%s%s" % (top, tag, "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-INITIALDLY", "--top-module", top, "--Mdir", obj, "-o", "V" + top]
           + ["-G%s=%d" % kv for kv in params.items()] + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def corpus():
    """name -> bytes"""
    rnd = random.Random(7)
    out = {
        "empty": b"", "one": b"\x00", "two": b"hi", "three": b"abc", "four": b"abca",
        "run1000": b"a" * 1000, "run258": b"z" * 259, "abab": b"ab" * 30000,
        "zeros200k": bytes(200000),
        "random6k": bytes(rnd.randrange(256) for _ in range(6000)),
        "random40k": bytes(rnd.randrange(256) for _ in range(40000)),    # stored blocks
    }
    words = [bytes(rnd.choice(b"etaoinshrdlucmfw") for _ in range(rnd.randrange(1, 10))) for _ in range(400)]
    out["words"] = b" ".join(rnd.choice(words) for _ in range(20000))
    out["netstack_rtl"] = b"".join(open(os.path.join(REPO, "netstack", "rtl", f), "rb").read()
                                   for f in sorted(os.listdir(os.path.join(REPO, "netstack", "rtl"))))
    out["readme"] = open(os.path.join(REPO, "README.md"), "rb").read()
    # the same 4 KiB block again at the farthest distances the history allows (32256 is the
    # limit at WB 15: 32257 must not match)
    blk = bytes(rnd.randrange(256) for _ in range(4096))
    out["far"] = blk + bytes(rnd.randrange(256) for _ in range(32256 - 4096)) + blk + \
        bytes(rnd.randrange(256) for _ in range(32257 - 4096)) + blk
    # past 64 KiB of positions: the position tags wrap (text with repeats far apart)
    out["wrap"] = (out["words"][:30000] + bytes(rnd.randrange(256) for _ in range(40000))) * 3
    # mixed: text, noise, text (block kinds change)
    out["mixed"] = out["readme"][:20000] + bytes(rnd.randrange(256) for _ in range(20000)) + out["readme"][:5000]
    return out


def exact_block_end(params):
    """an input whose last symbol fills a block exactly (SYMMAX literals of noise): the empty
    final block"""
    rnd = random.Random(11)
    out, seen = bytearray(), set()
    while len(out) < params.get("SYMMAX", 8192):       # no 3 bytes twice: no match anywhere
        c = rnd.randrange(256)
        if len(out) >= 2 and bytes(out[-2:]) + bytes([c]) in seen:
            continue
        if len(out) >= 2:
            seen.add(bytes(out[-2:]) + bytes([c]))
        out.append(c)
    return bytes(out)


def run(name, files, params=None, gap=0, stall=0, seed=1):
    params = dict(params or {})
    p = dict(params)
    p["IN_GAP"], p["STALL"] = gap, stall
    tag = "_".join("%s%d" % kv for kv in sorted(p.items())) or "default"
    exe = build("dfl_gzip_tb", RTL + [os.path.join(HERE, "tb", "dfl_gzip_tb.sv")], p, tag)
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    paths = []
    for fn, data in files.items():
        path = os.path.join(d, fn)
        with open(path, "wb") as f:
            f.write(data)
        paths.append(path)
    with open(os.path.join(d, "list"), "w") as f:
        f.write("".join(p + "\n" for p in paths))
    args = [exe, "+list=" + os.path.join(d, "list"), "+log=" + os.path.join(d, "log"), "+seed=%d" % seed]
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
    subprocess.run(args, check=True, stdout=subprocess.DEVNULL, cwd=d)
    res = {}
    prev = [0, 0, 0]
    for line in open(os.path.join(d, "log")):
        t = line.split()
        fn = os.path.basename(t[0])
        nin, nout, clk, cand, ns, nf, nd = (int(v) for v in t[1:])
        out = open(t[0] + ".gz.out", "rb").read()
        assert len(out) == nout
        res[fn] = dict(out=out, clocks=clk, kinds=(ns - prev[0], nf - prev[1], nd - prev[2]))
        prev = [ns, nf, nd]
    for fn, data in files.items():
        out = res[fn]["out"]
        ref = M.gzip(data, **params)
        assert out == ref, "%s: RTL output differs from the model (%d vs %d bytes)" % (fn, len(out), len(ref))
        assert gzip.decompress(out) == data, fn
        r = subprocess.run(["gunzip", "-c"], input=out, capture_output=True, check=True)
        assert r.stdout == data, fn
    return res


def test_corpus():
    """the whole corpus, default parameters: byte exact with the model, gunzip gives it back"""
    files = corpus()
    files["exact_end"] = exact_block_end({})
    res = run("corpus", files)
    # the block kinds the model chose show up: stored for noise, dynamic for text
    assert res["random40k"]["kinds"][0] >= 2
    assert res["words"]["kinds"][2] >= 1
    info = []
    M.gzip(files["exact_end"], info)
    assert info[-1]["nsyms"] == 0 and len(info) == 2       # the empty final block was needed
    with open(os.path.join(BUILD, "corpus", "speed.txt"), "w") as f:
        for fn, r in res.items():
            n = len(files[fn])
            f.write("%-14s %7d B -> %7d B  %8d clocks  %.2f clk/B\n" % (
                fn, n, len(r["out"]), r["clocks"], r["clocks"] / max(1, n)))


@pytest.mark.parametrize("params", [
    dict(WB=13, HB=12, RAWLIM=7000),                 # small history: DMAX 7680, hash collisions
    dict(MAXCHAIN=2, NICE=16),                       # short chains, a short nice length
    dict(SYMMAX=64, RAWLIM=300),                     # tiny blocks: many headers, block ends
    dict(MAXCHAIN=64, NICE=258, SYMMAX=1024),
], ids=["wb13", "chain2", "tiny_blocks", "chain64"])
def test_params(params):
    files = corpus()
    for k in ("zeros200k", "wrap"):
        files.pop(k)
    files["exact_end"] = exact_block_end(params)
    run("params_" + "_".join("%s%d" % kv for kv in sorted(params.items())), files, params)


def test_gaps_and_stalls():
    """random gaps on the input, stalls on the output (the handshakes), two seeds"""
    files = {k: v for k, v in corpus().items() if k in ("words", "random6k", "mixed", "far", "run1000", "empty")}
    run("gaps1", files, gap=30, stall=40, seed=1)
    run("gaps2", files, gap=70, stall=10, seed=2)


def test_random_files():
    """random files of random kinds and lengths, tiny blocks to hit many block boundaries"""
    rnd = random.Random(2026)
    files = {}
    for i in range(24):
        kind = rnd.randrange(4)
        n = rnd.choice([0, 1, 2, 3, 4, rnd.randrange(5, 300), rnd.randrange(300, 20000)])
        if kind == 0:
            b = bytes(rnd.randrange(256) for _ in range(n))
        elif kind == 1:
            b = bytes(rnd.choice(b"ab") for _ in range(n))
        elif kind == 2:
            alpha = bytes(rnd.randrange(256) for _ in range(rnd.randrange(1, 6)))
            b = bytes(rnd.choice(alpha) for _ in range(n))
        else:
            seed = bytes(rnd.randrange(256) for _ in range(rnd.randrange(1, 40)))
            b = bytearray()
            while len(b) < n:
                b += seed if rnd.random() < 0.7 else bytes([rnd.randrange(256)])
            b = bytes(b[:n])
        files["r%02d" % i] = b
    run("random_default", files)
    run("random_tiny", files, dict(SYMMAX=32, RAWLIM=100, MAXCHAIN=4, WB=12, HB=10), gap=20, stall=20, seed=5)

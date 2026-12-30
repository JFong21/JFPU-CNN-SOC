"""Build and run the sat_core testbench (dv/tb/sat_tb.sv) under Verilator, and compare its
events, answers, models and proofs with the reference model (model/sat_model.py)."""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "model"))
import sat_model as M      # noqa: E402

BUILD = os.path.join(HERE, "build")
RTL = [os.path.join(ROOT, "rtl", f) for f in ("sat_ram.sv", "sat_fifo.sv", "sat_drat.sv", "sat_vmtf.sv", "sat_core.sv")]

# testbench sizes -> model config
SIZES = {
    "board": dict(NV=4095, CW=14, AW=15, STW=24, UNITL=6),
    "small": dict(NV=255, CW=10, AW=11, STW=10, UNITL=3),     # reductions, renumbering, memory full
}


def cfg_of(size):
    p = SIZES[size]
    return dict(NV=p["NV"], NC=(1 << p["CW"]) - 1, NL=1 << p["AW"], STW=p["STW"], UNIT=1 << p["UNITL"])


def build(size, tb="sat_tb", extra=()):
    p = SIZES[size]
    obj = os.path.join(BUILD, "obj_%s_%s" % (tb, size))
    exe = os.path.join(obj, "V" + tb)
    srcs = RTL + [os.path.join(HERE, "tb", tb + ".sv")] + list(extra)
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    os.makedirs(obj, exist_ok=True)
    cmd = ["verilator", "--binary", "--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "--top-module", tb, "--Mdir", obj, "-o", "V" + tb]
    cmd += ["-G%s=%d" % kv for kv in p.items()] + srcs
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


class Prob:
    """one problem: DIMACS clauses (lists of ints; [] = empty clause), solve settings"""
    def __init__(self, nv, cls, limit=0, maxl=2000, proof=True, stop_at=0, raw=None, name=""):
        self.nv, self.cls, self.limit, self.maxl, self.proof, self.stop_at = nv, cls, limit, maxl, proof, stop_at
        self.raw = raw            # literal codes as sent (to test invalid input), else from cls
        self.name = name

    def codes(self):
        return self.raw if self.raw is not None else [[M.lit_code(x) for x in c] for c in self.cls]


def run(name, size, probs, ce=0, bp=0, timeout=3600):
    exe = build(size)
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    fin, fout = os.path.join(d, "in.txt"), os.path.join(d, "out.txt")
    with open(fin, "w") as f:
        for p in probs:
            codes = p.codes()
            f.write("P %d %d %d %d %d %d\n" % (p.nv, p.limit, p.maxl, int(p.proof), p.stop_at, len(codes)))
            for c in codes:
                f.write("%d %s\n" % (len(c), " ".join(map(str, c))))
    args = [exe, "+in=" + fin, "+out=" + fout, "+ce=%d" % ce, "+bp=%d" % bp]
    r = subprocess.run(args, cwd=d, capture_output=True, text=True, timeout=timeout)
    assert "DONE" in r.stdout, r.stdout[-3000:] + r.stderr[-3000:]
    outs, cur = [], dict(trace=[])
    for line in open(fout):
        f = line.split()
        if not f:
            continue
        k = f[0]
        if k in ("D", "K", "G"):
            cur["trace"].append((k,) + tuple(int(x) for x in f[1:]))
        elif k in ("S", "N"):
            cur["trace"].append((k,))
        elif k == "L":
            v = [int(x) for x in f[1:]]
            cur["trace"].append(("L", v[0], v[1], tuple(v[2:])))
        elif k == "R":
            v = [int(x) for x in f[1:]]
            cur["trace"].append(("R", v[0]))
            cur["result"] = v[0]
            cur["stats"] = dict(conflicts=v[1], decisions=v[2], props=v[3], restarts=v[4], reduces=v[5])
            cur["cycles"] = v[6]
        elif k == "M":
            hexs = f[1] if len(f) > 1 else ""
            bits = [None]
            for ch in hexs:
                x = int(ch, 16)
                bits += [bool((x >> b) & 1) for b in range(4)]
            cur["model"] = bits
        elif k == "P":
            cur["proof"] = bytes.fromhex(f[1]) if len(f) > 1 else b""
            outs.append(cur)
            cur = dict(trace=[])
    assert len(outs) == len(probs), (len(outs), len(probs))
    return outs


def model_of(p, size):
    s = M.Solver(p.nv, cfg_of(size))
    for c in p.codes():
        s.add_clause(c)
    s.solve(limit=p.limit, maxlearnt=p.maxl, proof=p.proof, stop_at=p.stop_at or None)
    return s


def compare(p, o, size):
    """RTL output o == model, event for event; -> the model solver"""
    s = model_of(p, size)
    tag = p.name
    mt, rt = s.trace, o["trace"]
    for i, (a, b) in enumerate(zip(mt, rt)):
        assert a == b, "%s: event %d differs: model %r rtl %r (previous %r)" % (tag, i, a, b, mt[max(0, i - 3):i])
    assert len(mt) == len(rt), "%s: model %d events, rtl %d" % (tag, len(mt), len(rt))
    for k in ("conflicts", "decisions", "props", "restarts", "reduces"):
        assert s.stats[k] == o["stats"][k], (tag, k, s.stats[k], o["stats"][k])
    assert o["model"][1:p.nv + 1] == s.model()[1:], tag
    if p.proof:
        assert o["proof"] == bytes(s.proof), "%s: proof differs (model %d bytes, rtl %d)" % (tag, len(s.proof), len(o["proof"]))
    return s

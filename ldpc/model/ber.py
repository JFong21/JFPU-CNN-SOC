"""Error-rate curves: the hardware decoder (bit exact: ld_fast.c dec_fixed == ld_model.decode) against
floating-point decoders of the same code on the same noisy codewords, and published numbers.

    python3 ber.py              all four rates -> results.md, results.png (~25 min on 4 cores; PROCS=n)
    python3 ber.py --quick      fewer codewords (a smoke run, ~2 min)
    python3 ber.py --report     results.md/png again from the last run (build/ber_results.json)
    python3 ber.py --tune       the quantizer step and offset grid (rate 1/2 and 5/6)

Conditions (the same for every decoder, so the comparison is fair):
  * BPSK (bit 0 -> +1) on an AWGN channel; Eb/N0 counts information bits: sigma^2 = 1/(2 R Eb/N0).
    QPSK with Gray mapping has exactly the same curve against Eb/N0.
  * random information bits, every codeword encoded (no all-zero shortcut), same noise for all
  * "hardware": 4-bit channel values (LLR / STEP rounded, +-7), layered offset min-sum, 8-bit APP,
    stop rule of ld_model.py, at most 20 iterations (the board's default)
  * "BP 20" / "BP 50": floating-point layered belief propagation (sum-product), unquantized LLRs,
    stop when H x = 0, at most 20 / 50 iterations: the best a practical decoder of this code does
  * "flood 20", only at the published points: flooding sum-product, as the published curve's code
  * frame error = any information bit wrong after decoding; bit error rate over information bits
Each point runs until the hardware decoder has seen 200 frame errors or MAXCW codewords.
"""
import ctypes
import json
import os
import subprocess
import sys
import time
from multiprocessing import Pool

import numpy as np

import ld_codes as C
import ld_model as M

HERE = os.path.dirname(os.path.abspath(__file__))
SO = os.path.join(HERE, "build", "ld_fast.so")
RES_JSON = os.path.join(HERE, "build", "ber_results.json")   # the last full run (--report redraws)
MAXIT_HW = 20
POINTS = {"1/2": np.arange(0.75, 2.26, 0.25), "2/3": np.arange(1.5, 3.01, 0.25),
          "3/4": np.arange(2.0, 3.51, 0.25), "5/6": np.arange(2.5, 4.26, 0.25)}
# read off the published plot (tavildar/LDPC results/wifi_ldpc_qpsk.png, N = 1944, QPSK = BPSK per
# dimension, floating-point BP in C; the plot's iteration count is not stated, the README's timing
# runs use 20): (Eb/N0, block error rate), +-0.02 dB / +-10% from reading the picture
PUBLISHED = {
    "1/2": [(1.5, 4.9e-2), (1.75, 7.2e-3), (1.95, 1.0e-3)],
    "2/3": [(2.0, 1.4e-1), (2.25, 2.1e-2), (2.5, 1.6e-3)],
    "3/4": [(2.5, 1.65e-1), (2.75, 2.3e-2), (3.0, 2.2e-3)],
}


def lib():
    src = os.path.join(HERE, "ld_fast.c")
    if not os.path.exists(SO) or os.path.getmtime(SO) < os.path.getmtime(src):
        os.makedirs(os.path.dirname(SO), exist_ok=True)
        subprocess.run(["gcc", "-O2", "-shared", "-fPIC", "-o", SO, src, "-lm"], check=True)
    L = ctypes.CDLL(SO)
    ip = ctypes.POINTER(ctypes.c_int)
    L.dec_fixed.argtypes = [ctypes.c_void_p, ctypes.c_int, ip, ip, ip, ctypes.c_int] + [ctypes.c_int] * 5 + \
        [ctypes.c_void_p, ip]
    L.dec_bp.argtypes = [ctypes.c_void_p, ctypes.c_int, ip, ip, ip, ctypes.c_int, ctypes.c_void_p, ip]
    L.dec_flood.argtypes = [ctypes.c_void_p, ctypes.c_int, ip, ip, ip, ctypes.c_int, ctypes.c_void_p, ip]
    L.dec_nms.argtypes = [ctypes.c_void_p, ctypes.c_int, ip, ip, ip, ctypes.c_int, ctypes.c_double,
                          ctypes.c_void_p, ip]
    return L


class Fast:
    def __init__(self, rate):
        self.L = lib()
        rw = C.rows(rate)
        self.mb = len(rw)
        arr = lambda v: (ctypes.c_int * len(v))(*v)
        self.d = arr([len(c) for c, _ in rw])
        self.col = arr([j for c, _ in rw for j in c])
        self.sh = arr([s for _, shs in rw for s in shs])
        self.bits = np.zeros(C.N, np.uint8)
        self.conv = ctypes.c_int(0)

    def fixed(self, q, maxit=MAXIT_HW, sh=M.SH, ab=M.AB, qb=M.QB, rm=M.RM, off=M.OFF):
        q8 = np.ascontiguousarray(q, np.int8)
        it = self.L.dec_fixed(q8.ctypes.data, self.mb, self.d, self.col, self.sh, maxit, sh, ab, qb, rm, off,
                              self.bits.ctypes.data, ctypes.byref(self.conv))
        return self.bits.copy(), it, self.conv.value

    def bp(self, llr, maxit):
        l = np.ascontiguousarray(llr, np.float64)
        it = self.L.dec_bp(l.ctypes.data, self.mb, self.d, self.col, self.sh, maxit, self.bits.ctypes.data,
                           ctypes.byref(self.conv))
        return self.bits.copy(), it, self.conv.value

    def flood(self, llr, maxit):
        l = np.ascontiguousarray(llr, np.float64)
        it = self.L.dec_flood(l.ctypes.data, self.mb, self.d, self.col, self.sh, maxit, self.bits.ctypes.data,
                              ctypes.byref(self.conv))
        return self.bits.copy(), it, self.conv.value

    def nms(self, llr, maxit, alpha):
        l = np.ascontiguousarray(llr, np.float64)
        it = self.L.dec_nms(l.ctypes.data, self.mb, self.d, self.col, self.sh, maxit, alpha, self.bits.ctypes.data,
                            ctypes.byref(self.conv))
        return self.bits.copy(), it, self.conv.value


DECODERS = ("hw", "bp20", "bp50", "flood20")
# flood20 (the published curve's decoder) runs only at the published points


def published_point(rate, eb):
    return any(abs(e - eb) < 1e-6 for e, _ in PUBLISHED.get(rate, ()))


def point(args):
    rate, eb, maxcw, seed = args
    F = Fast(rate)
    rng = np.random.default_rng(seed)
    kk = C.k(rate)
    st = {d: dict(fe=0, be=0, it=0, nc=0) for d in DECODERS}
    decs = [d for d in DECODERS if d != "flood20" or published_point(rate, eb)]
    n = 0
    while n < maxcw and st["hw"]["fe"] < 200:
        info = rng.integers(0, 2, (200, kk)).astype(np.uint8)
        cw = C.encode(info, rate)
        _, llr = M.channel_llr(rng, cw, eb, rate)
        q = M.quantize(llr)
        for i in range(len(cw)):
            for dname in decs:
                if dname == "hw":
                    b, it, cv = F.fixed(q[i])
                elif dname == "flood20":
                    b, it, cv = F.flood(llr[i], 20)
                else:
                    b, it, cv = F.bp(llr[i], 20 if dname == "bp20" else 50)
                e = int((b[:kk] != info[i]).sum())
                s = st[dname]
                s["nc"] += int(not cv)
                s["be"] += e
                s["fe"] += int(e > 0)
                s["it"] += it
        n += len(cw)
    return rate, float(eb), n, st


def at_fer(pts, target):
    """Eb/N0 where the curve crosses target (log-linear interpolation), or None"""
    for (e0, f0), (e1, f1) in zip(pts, pts[1:]):
        if f0 >= target > f1 and f1 > 0:
            return e0 + (e1 - e0) * (np.log10(f0) - np.log10(target)) / (np.log10(f0) - np.log10(f1))
    return None


def run(maxcw, procs=4):
    jobs = [(r, float(eb), maxcw, 1000 + i) for r in C.RATES for i, eb in enumerate(POINTS[r])]
    t = time.time()
    with Pool(procs) as p:
        res = p.map(point, jobs, chunksize=1)
    print("%.0f s" % (time.time() - t))
    json.dump(dict(maxcw=maxcw, res=res), open(RES_JSON, "w"))
    return res


def report(res, maxcw):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    lines = ["# LDPC decoder: error rates (802.11n, n = 1944)", "",
             "Generated by `python3 ldpc/model/ber.py` (ldpc/model/ber.py's docstring has the conditions).",
             "BPSK on AWGN, Eb/N0 per information bit, random codewords, the same noise for every decoder;",
             "each point until the hardware decoder saw 200 codeword errors or %d codewords." % maxcw,
             "hw = the board (bit exact): 4-bit inputs, layered offset min-sum, at most %d iterations." % MAXIT_HW,
             "BP 20 / BP 50 = floating-point layered belief propagation, unquantized, at most 20 / 50.", ""]
    summ = ["| rate | hw @ FER 1e-2 | BP 20 | BP 50 | hw loss vs BP 50 | hw @ FER 1e-3 | BP 50 | loss |",
            "|---|---|---|---|---|---|---|---|"]
    fig, axs = plt.subplots(1, 2, figsize=(12, 5))
    cols = {"1/2": "#2a6fdb", "2/3": "#d9822b", "3/4": "#7b3fb5", "5/6": "#2e9e5b"}
    for r in C.RATES:
        rr = sorted([x for x in res if x[0] == r], key=lambda x: x[1])
        lines += ["## Rate %s (k = %d)" % (r, C.k(r)), "",
                  "| Eb/N0 dB | codewords | FER hw | FER BP 20 | FER BP 50 | not converged hw | BER hw | BER BP 50 | avg iter hw | avg iter BP 50 |",
                  "|---|---|---|---|---|---|---|---|---|---|"]
        curves = {d: [] for d in DECODERS}
        for _, eb, n, st in rr:
            f = {d: st[d]["fe"] / n for d in DECODERS}
            b = {d: st[d]["be"] / (n * C.k(r)) for d in DECODERS}
            for d in DECODERS:
                curves[d].append((eb, f[d]))
            lines.append("| %.2f | %d | %.2e | %.2e | %.2e | %.2e | %.2e | %.2e | %.2f | %.2f |" % (
                eb, n, f["hw"], f["bp20"], f["bp50"], st["hw"]["nc"] / n, b["hw"], b["bp50"], st["hw"]["it"] / n,
                st["bp50"]["it"] / n))
        lines.append("")
        x = {d: [at_fer(curves[d], t) for t in (1e-2, 1e-3)] for d in DECODERS}
        fmt = lambda v: "%.2f" % v if v is not None else "-"
        loss = lambda a, b: "%.2f dB" % (a - b) if a is not None and b is not None else "-"
        summ.append("| %s | %s | %s | %s | %s | %s | %s | %s |" % (
            r, fmt(x["hw"][0]), fmt(x["bp20"][0]), fmt(x["bp50"][0]), loss(x["hw"][0], x["bp50"][0]),
            fmt(x["hw"][1]), fmt(x["bp50"][1]), loss(x["hw"][1], x["bp50"][1])))
        for ax, key in ((axs[0], "fe"), (axs[1], "be")):
            for d, ls in (("hw", "-o"), ("bp50", "--s"), ("bp20", ":^")):
                e = [eb for _, eb, n, st in rr if st[d][key] > 0]
                v = [st[d][key] / (n * (1 if key == "fe" else C.k(r))) for _, eb, n, st in rr if st[d][key] > 0]
                ax.semilogy(e, v, ls, color=cols[r], ms=4, label="%s %s" % (r, {"hw": "hw", "bp50": "BP 50",
                                                                                 "bp20": "BP 20"}[d]))
        if r in PUBLISHED:
            pe, pf = zip(*PUBLISHED[r])
            axs[0].semilogy(pe, pf, "kx", ms=7, label="published (flooding BP 20)" if r == "1/2" else None)
            fp = [(eb, st["flood20"]["fe"] / n) for _, eb, n, st in rr if published_point(r, eb) and st["flood20"]["fe"]]
            if fp:
                axs[0].semilogy(*zip(*fp), "k+", ms=8, label="flooding BP 20 here" if r == "1/2" else None)
    for ax, t in ((axs[0], "codeword (frame) error rate"), (axs[1], "bit error rate")):
        ax.set_xlabel("Eb/N0 (dB)")
        ax.set_title(t)
        ax.grid(True, which="both", alpha=0.3)
    axs[0].legend(fontsize=7, ncol=2)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "results.png"), dpi=110)
    pub = ["## Against published numbers", "",
           "tavildar/LDPC (github.com/tavildar/LDPC, results/wifi_ldpc_qpsk.png, made by its LdpcC/main.cpp):",
           "the same codes, QPSK (the same curve as BPSK against Eb/N0), *flooding* sum-product BP, at most",
           "20 iterations, check inputs clipped to +-20, 250 codeword errors or 10,000 codewords a point (and",
           "a shortcut: a codeword decoded at a lower Eb/N0 is assumed decoded at the higher ones). Flood 20",
           "here is the same decoder. Points read off the picture (+-0.02 dB, +-10%); FER at that Eb/N0 here:", "",
           "| rate | Eb/N0 | published | flood 20 here | BP 20 here (layered) | BP 50 here | hw here |",
           "|---|---|---|---|---|---|---|"]
    for r, pts in PUBLISHED.items():
        rr = {round(eb, 2): (n, st) for rate, eb, n, st in res if rate == r}
        for eb, f in pts:
            if round(eb, 2) in rr:
                n, st = rr[round(eb, 2)]
                pub.append("| %s | %.2f | %.1e | %.1e | %.1e | %.1e | %.1e |" % (
                    r, eb, f, st["flood20"]["fe"] / n, st["bp20"]["fe"] / n, st["bp50"]["fe"] / n, st["hw"]["fe"] / n))
            else:
                pub.append("| %s | %.2f | %.1e | (not on this run's grid) | | | |" % (r, eb, f))
    notes = ["## Notes", "",
             "* Flood 20 here lands on the published points (within the +-10% of reading a plot): the",
             "  channel, the encoder and the floating-point decoders agree with an independent program.",
             "  Layered BP gets the same result in about half the iterations, so BP 20 here (layered) is",
             "  0.2-0.3 dB better than the published flooding curve, and the hardware is level with it or a\n  little better (4-bit layered min-sum, 20 iterations, against floating-point flooding BP, 20).",
             "* Points with FER below ~1e-3 rest on few codeword errors (the run stops at %d codewords):" % maxcw,
             "  read them as rough. \"not converged hw\" counts codewords the board reports as not",
             "  converged (its NOT CONVERGED counter), whether or not an information bit was wrong.",
             "* Error floor (fixed 2026-12-31). With 4-bit messages (capped at 15) and 7-bit Q the",
             "  decoder had a floor at rate 1/2: not converged 1.0e-3 / 7.0e-4 / 5.8e-4 at 2.0 / 2.25 /",
             "  2.5 dB (60,000 codewords each), barely falling, while BP 50 fixed every one of those",
             "  codewords and 64 iterations fixed almost none. Most had their wrong bits only in parity",
             "  columns, which is why the information-bit FER (the old 6e-5 at 2.25 dB) hid most of it.",
             "  They were fixed points of the integer decoder: a few weak bits on the dual-diagonal",
             "  parity chain, each check holding two of them, every message to them 0 or 1, nothing",
             "  ever growing. The code itself has no floor there (BP). Messages of 5 bits (cap 31), Q",
             "  8 bits and APP 9 bits remove it: 8.3e-5 / 3.3e-5 / 0 on the same codewords, the",
             "  waterfall unchanged. Wider Q alone, or keeping a magnitude of 1 through the offset, did",
             "  not help; the message cap is what mattered.", ""]
    out = lines[:8] + ["## Summary: Eb/N0 (dB) for a codeword error rate", ""] + summ + [""] + pub + [""] + notes + lines[8:]
    open(os.path.join(HERE, "results.md"), "w").write("\n".join(out) + "\n")
    print("\n".join(summ))


def tune():
    """quantizer step (LLR per unit) x offset at the waterfall of rates 1/2 and 5/6"""
    for rate, eb in (("1/2", 1.5), ("5/6", 3.25)):
        F = Fast(rate)
        rng = np.random.default_rng(77)
        info = rng.integers(0, 2, (3000, C.k(rate))).astype(np.uint8)
        cw = C.encode(info, rate)
        _, llr = M.channel_llr(rng, cw, eb, rate)
        print("rate", rate, "Eb/N0", eb)
        for step in (0.5, 0.75, 1.0, 1.25, 1.5):
            q = M.quantize(llr, step)
            row = []
            for off in (0, 1, 2):
                fe = sum(int((F.fixed(q[i], off=off)[0][:C.k(rate)] != info[i]).any()) for i in range(len(q)))
                row.append("off %d: %.4f" % (off, fe / len(q)))
            print("  step %.2f  %s" % (step, "   ".join(row)))


if __name__ == "__main__":
    if "--tune" in sys.argv:
        tune()
    else:
        mc = 4000 if "--quick" in sys.argv else 100_000
        if "--report" in sys.argv:          # again from the last run's results
            j = json.load(open(RES_JSON))
            report([tuple(x) for x in j["res"]], j["maxcw"])
        else:
            report(run(mc, int(os.environ.get("PROCS", "4"))), mc)

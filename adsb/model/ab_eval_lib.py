"""Scoring decoders against the generator's truth: ours (the model) and dump1090 on the same file."""
import os
import shutil
import subprocess
import tempfile

import numpy as np

import ab_model as M

DUMP1090 = os.environ.get("DUMP1090") or shutil.which("dump1090") or "/tmp/ext/dump1090/dump1090"
D_OFS = (8 + 56) * 12          # dump1090's timestamp: the preamble + 64 us (+ its phase 4..8)


def have_dump1090():
    return os.path.exists(DUMP1090)


def run_dump1090(iq):
    """-> [dict(tick, hex)] as dump1090-fa (--ifile, UC8, --raw --mlat, its default 1-bit fix) decodes them"""
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, "s.bin")
        np.asarray(iq, np.uint8).tofile(f)
        out = subprocess.run([DUMP1090, "--ifile", f, "--iformat", "UC8", "--raw", "--mlat"],
                             capture_output=True, text=True, timeout=3600).stdout
    msgs = []
    for l in out.split("\n"):
        l = l.strip()
        if l.startswith("@") and l.endswith(";"):
            msgs.append(dict(tick=int(l[1:13], 16) - D_OFS - 6, hex=l[13:-1].lower()))
    return msgs


def ours(iq, cfg=None):
    rx = M.decode_stream(iq, cfg)
    return rx, [dict(tick=r["tick"], hex=M.bits_to_bytes(r["bits"]).hex(), corrected=r["corrected"]) for r in rx.msgs]


def score_seq(truth, got):
    """content-only matching (dump1090's file timestamps jump between its buffers): each decoded
    message takes the earliest unmatched transmitted message with the same bits"""
    from collections import defaultdict, deque
    q = defaultdict(deque)
    for i in np.argsort([t["tick"] for t in truth]):
        q[M.bits_to_bytes(truth[i]["bits"]).hex()].append(i)
    found = [False] * len(truth)
    false = 0
    bad = []
    for g in got:
        if q[g["hex"]]:
            found[q[g["hex"]].popleft()] = True
        else:
            false += 1
            bad.append(g)
    return dict(found=found, false=false, dup=0, bad=bad)


def score(truth, got, tol=36):
    """-> dict(found=[bool per truth], false=n decoded matching nothing, dup=n)"""
    import bisect
    th = [M.bits_to_bytes(t["bits"]).hex() for t in truth]
    ticks = [t["tick"] for t in truth]
    order = np.argsort(ticks)
    st = [ticks[i] for i in order]
    found = [False] * len(truth)
    false = dup = 0
    bad = []
    for g in got:
        lo = bisect.bisect_left(st, g["tick"] - tol)
        hi = bisect.bisect_right(st, g["tick"] + tol)
        hit = None
        for k in range(lo, hi):
            i = order[k]
            if th[i] == g["hex"]:
                hit = i
                break
        if hit is None:
            false += 1
            bad.append(g)
        elif found[hit]:
            dup += 1
        else:
            found[hit] = True
    return dict(found=found, false=false, dup=dup, bad=bad)

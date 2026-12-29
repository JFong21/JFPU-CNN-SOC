#!/usr/bin/env python3
"""Each mutant is a small bug put into a copy of the RTL; the proof it is aimed at must FAIL.

    python3 chesshw/formal/mutants.py        (make -C chesshw formal-mut, ~5 min)
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
RTL = os.path.join(os.path.dirname(HERE), "rtl")
MUTANTS = [
    ("att", "ch_att.sv", "if (open) att[f][y * 8 + x] = 1'b1;\n                                    open = open && empty[y * 8 + x];",
     "open = open && empty[y * 8 + x];\n                                    if (open) att[f][y * 8 + x] = 1'b1;",
     "a slider stops before the first piece instead of on it"),
    ("att", "ch_att.sv", "if (fy > 0 && fx < 7) att[f][f - 7] = 1'b1;", "if (fy > 0 && fx < 7) att[f][f - 8] = 1'b1;",
     "black pawn attacks straight ahead"),
    ("att", "ch_att.sv", "dy = (i == 0 || i == 7) ? 2", "dy = (i == 0 || i == 6) ? 2", "one knight jump wrong"),
    ("iter", "ch_iter.sv", "10'(it_last.f) + 10'd1;", "10'(it_last.f);", "same-target search includes the last move"),
    ("iter", "ch_iter.sv", "m[i] = 10'(i) >= lb;", "m[i] = 10'(i) > lb;", "bound off by one: skips a move"),
    ("iter", "ch_iter.sv", "it_last.pr != 2'd3;", "it_last.pr != 2'd2;", "promotion to a bishop skipped"),
    ("iter", "ch_iter.sv", "tvm_r    <= tv_r & from_bound(lbT) & ~from_bound(10'(it_max) * 10'd64 + 10'd64);",
     "tvm_r    <= tv_r & from_bound(lbT);", "ignores the victim-rank limit"),
]


def run(proof, fname, old, new):
    d = tempfile.mkdtemp(prefix="chmut_")
    src = os.path.join(HERE, proof)
    for f in os.listdir(src):
        if f.endswith((".sv", ".sby")):
            shutil.copy(os.path.join(src, f), d)
    text = open(os.path.join(RTL, fname)).read()
    assert text.count(old) == 1, (fname, old)
    for f in ("ch_pkg.sv", fname):
        t = open(os.path.join(RTL, f)).read()
        open(os.path.join(d, f), "w").write(t.replace(old, new) if f == fname else t)
    sby = open(os.path.join(d, proof + ".sby")).read()
    sby = re.sub(r"\.\./\.\./rtl/", "", sby)
    open(os.path.join(d, proof + ".sby"), "w").write(sby)
    p = subprocess.run(["sby", "-f", proof + ".sby", "prove"], cwd=d, capture_output=True, text=True)
    m = re.findall(r"DONE \((\w+)", p.stdout)
    shutil.rmtree(d, ignore_errors=True)
    return m[-1] if m else "ERROR"


bad = 0
for proof, fname, old, new, what in MUTANTS:
    st = run(proof, fname, old, new)
    ok = st == "FAIL"
    bad += not ok
    print("%-6s %-5s %s" % ("caught" if ok else "MISSED(%s)" % st, proof, what), flush=True)
print("\n%d/%d mutants caught" % (len(MUTANTS) - bad, len(MUTANTS)))
sys.exit(1 if bad else 0)

#!/usr/bin/env python3
"""Run sby tasks given as path/to/file.sby:task, print one line each and a summary.

Exits nonzero if any task does not end in DONE (PASS).
"""
import os
import re
import subprocess
import sys
import time

here = os.path.dirname(os.path.abspath(__file__))
results = []
for spec in sys.argv[1:]:
    sby, task = spec.split(":")
    d, f = os.path.split(os.path.join(here, sby))
    t0 = time.time()
    p = subprocess.run(["sby", "-f", f, task], cwd=d, capture_output=True, text=True)
    m = re.findall(r"DONE \((\w+)", p.stdout)
    status = m[-1] if m else "ERROR"
    dt = time.time() - t0
    line = f"{status:6s} {dt:7.1f}s  {sby}:{task}"
    if status != "PASS":
        fails = [l.split("summary:")[-1].strip() for l in p.stdout.splitlines()
                 if "failed assertion" in l or "unreached cover" in l or "ERROR" in l]
        line += "".join(f"\n         {x}" for x in fails[:4])
    print(line, flush=True)
    results.append((status, spec))

bad = [s for st, s in results if st != "PASS"]
summary = f"\n{len(results) - len(bad)}/{len(results)} passed"
print(summary)
with open(os.path.join(here, "results.txt"), "w") as fh:
    fh.write("\n".join(f"{st} {s}" for st, s in results) + summary + "\n")
sys.exit(1 if bad else 0)

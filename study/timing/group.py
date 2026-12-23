#!/usr/bin/env python3
"""group.py <synth input .v> [N] < depth.py output : worst path per (start block -> end block).
Blocks come from the cells' src attributes: an RTL file name (read_slang flow), or a line of
the synthesized .v mapped to its module (sv2v flow). est = raw x 0.865, the factor that lines
depth.py up with Vivado's post-synth reports of the core (docs/learn/31-open-source-timing.md)."""
import sys, re, bisect
SCALE = 0.865
lines = open(sys.argv[1]).read().split("\n")
starts = [(i + 1, m.group(1)) for i, l in enumerate(lines) for m in [re.match(r"\s*module\s+(\S+)", l)] if m]
nums = [s[0] for s in starts]
base = sys.argv[1].split("/")[-1]
def block(src, fallback):
    if not src: return fallback
    f, _, ln = src.partition(":")
    ln = ln.split(".")[0]
    if f == base and ln.isdigit():
        return starts[bisect.bisect_right(nums, int(ln)) - 1][1].split("\\")[-1]
    return re.sub(r"\.s?v$", "", f) if f.endswith("v") else fallback
best = {}
for l in sys.stdin:
    m = re.match(r"\s*([\d.]+) ns\s+(\d+) lvl\s+from (\S+)(?: @(\S+))?.*?-> (\S+?)@(\S*) (\S+)", l)
    if not m: continue
    t, lv, st, ssrc, ep, esrc, net = m.groups()
    k = (block(ssrc, st.split(":")[0]), block(esrc, ep.split(".")[0]))
    if k not in best: best[k] = (float(t), int(lv), st[:60], ep, net[:60])
N = int(sys.argv[2]) if len(sys.argv) > 2 else 30
print(f"{'raw':>6s} {'est':>6s} lvl  start block -> end block   (end pin, start register)")
for k, v in sorted(best.items(), key=lambda kv: -kv[1][0])[:N]:
    print(f"{v[0]:6.2f} {v[0]*SCALE:6.2f} {v[1]:3d}  {k[0]:>16s} -> {k[1]:<18s} {v[3]:12s} {v[2]}")

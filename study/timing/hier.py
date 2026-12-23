import re, sys, functools
t = open(sys.argv[1]).read()
t, hier = t.split("=== design hierarchy ===")
blocks = re.split(r"\n=== (\S+) ===\n", t)
mods = {}
for i in range(1, len(blocks), 2):
    c = {}
    for m in re.finditer(r"^\s+(\d+)\s+(\S+)\s*$", blocks[i + 1], re.M):
        c[m.group(2)] = int(m.group(1))
    mods[blocks[i]] = c
def short(n):
    if n.startswith("$paramod"): return n.split("\\")[1]
    return n.split("$")[0]   # read_slang --best-effort-hierarchy: module$instance.path
def summ(c):
    lut = sum(v for k, v in c.items() if k.startswith("LUT"))
    lr = 4 * (c.get("RAM32M", 0) + c.get("RAM64M", 0)) + 2 * (c.get("RAM32X1D", 0) + c.get("RAM64X1D", 0)) + c.get("RAM128X1D", 0) * 4 + c.get("SRL16E", 0) + c.get("SRLC32E", 0)
    ff = sum(v for k, v in c.items() if k.startswith("FD"))
    return (lut, lr, ff, c.get("DSP48E1", 0), c.get("RAMB36E1", 0), c.get("RAMB18E1", 0), c.get("CARRY4", 0))
@functools.lru_cache(None)
def tot(n):
    s = list(summ(mods[n]))
    for k, v in mods[n].items():
        if k in mods and k != n:
            s = [a + v * b for a, b in zip(s, tot(k))]
    return tuple(s)
top = sys.argv[2]
T = tot(top)
print(f"{'block':34s} {'LUT':>6s} {'LUTRAM':>6s} {'FF':>6s} {'DSP':>4s} {'BRAM':>5s}")
def row(name, s, ind):
    print(f"{'  '*ind + name:34.34s} {s[0]:6d} {s[1]:6d} {s[2]:6d} {s[3]:4d} {s[4] + s[5]/2:5.1f}")
row(top, T, 0)
def walk(n, ind, mult):
    kids = sorted(((k, v) for k, v in mods[n].items() if k in mods and k != n), key=lambda kv: -tot(kv[0])[0] * kv[1])
    for k, v in kids:
        s = tuple(x * v * mult for x in tot(k))
        if s[0] + s[1] >= int(sys.argv[3]) or s[3] or s[4] or s[5]:
            row(short(k) + (f" x{v}" if v > 1 else ""), s, ind)
            if ind < int(sys.argv[4]): walk(k, ind + 1, v * mult)
walk(top, 1, 1)

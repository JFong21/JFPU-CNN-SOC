#!/usr/bin/env python3
"""depth.py <net.json> [top] [-n N] [--clock-domain-free]

Deterministic post-synthesis path estimate on a Yosys synth_xilinx JSON netlist,
in the spirit of Vivado's post-synth timing: a fixed delay per primitive plus a
fanout-based net delay, no placement. Prints the N worst register-to-register paths
with their start/end registers and logic levels.

Delays are rough Artix-7 -1 numbers (DS181/Vivado reports); they are calibrated against
the old Vivado OOC reports of the core in the write-up. Estimates only.
"""
import json, sys, heapq, re
from collections import defaultdict

args = [a for a in sys.argv[1:] if not a.startswith("-")]
N = 10
if "-n" in sys.argv:
    N = int(sys.argv[sys.argv.index("-n") + 1]); args = [a for a in args if a != str(N)]
path = args[0]
mods = json.load(open(path))["modules"]
top = args[1] if len(args) > 1 else [k for k, v in mods.items() if v.get("attributes", {}).get("top")][0]
m = mods[top]
cells = m["cells"]

# names for nets: prefer public names
names = {}
for n, v in m["netnames"].items():
    pub = not n.startswith("$")
    for i, b in enumerate(v["bits"]):
        if not isinstance(b, int):
            continue
        cur = names.get(b)
        if cur is None or (cur[0] is False and pub) or (cur[0] == pub and len(n) < len(cur[1])):
            names[b] = (pub, n if len(v["bits"]) == 1 else f"{n}[{i}]")
def nname(b):
    return names.get(b, (0, f"net{b}"))[1]

# ---- delay model (ns) ----
NET_BASE, NET_FO = 0.45, 0.012       # net delay = base + per-fanout, capped
NET_CAP = 1.6
LUT = 0.124
MUXF7 = 0.25
CLK2Q = {"FD": 0.456, "RAMB": 2.454, "RAMBREG": 0.882, "DSP": 0.43, "SRL": 1.3, "LUTRAM": 1.2}
SETUP = {"D": 0.06, "CE": 0.20, "R": 0.40, "S": 0.40, "CLR": 0.40, "PRE": 0.40,
         "RAMB": 0.55, "DSPA_M": 3.0, "DSP": 0.6, "LUTRAMW": 0.6}

drv = {}                 # bit -> (cell, port)
sinks = defaultdict(list)
for cn, c in cells.items():
    pd = c.get("port_directions", {})
    for p, bits in c["connections"].items():
        d = pd.get(p)
        if d is None:
            d = "output" if p in ("O", "Q", "O5", "O6", "P", "CO", "DO", "DOADO", "DOBDO", "SPO", "DPO") else "input"
        for i, b in enumerate(bits):
            if not isinstance(b, int):
                continue
            if d == "output":
                drv[b] = (cn, p, i)
            else:
                sinks[b].append((cn, p, i))

def src(c):
    a = c.get("attributes", {}).get("src", "")
    a = a.split("|")[0]
    return re.sub(r".*/", "", a)

def kind(t):
    if t.startswith("FD"): return "FD"
    if t.startswith("LUT"): return "LUT"
    if t in ("MUXF7", "MUXF8"): return "MUXF"
    if t == "CARRY4": return "CARRY"
    if t == "INV": return "LUT"
    if t.startswith("RAMB"): return "RAMB"
    if t.startswith("RAM32") or t.startswith("RAM64") or t.startswith("RAM128") or t.startswith("RAM256"): return "LUTRAM"
    if t.startswith("SRL"): return "SRL"
    if t == "DSP48E1": return "DSP"
    return "OTHER"

def regd(c, p):
    v = c["parameters"].get(p)
    return v is not None and int(v, 2) != 0 if isinstance(v, str) else bool(v)

# arrival time per net bit; compute by memoized DFS over combinational cells
sys.setrecursionlimit(1000000)
arr = {}            # bit -> (time, levels, prev_bit, startname)
def net_delay(b):
    fo = len(sinks.get(b, []))
    return min(NET_BASE + NET_FO * fo, NET_CAP)

def start_of(cn, c, p):
    k = kind(c["type"])
    if k == "FD": return CLK2Q["FD"]
    if k == "RAMB":
        reg = regd(c, "DOA_REG") if "A" in p else regd(c, "DOB_REG")
        return CLK2Q["RAMBREG"] if reg else CLK2Q["RAMB"]
    if k == "DSP": return CLK2Q["DSP"] if regd(c, "PREG") else None
    return None

visiting = set()
def arrival(b):
    if b in arr: return arr[b]
    if b not in drv:
        arr[b] = (0.0, 0, None, "port:" + nname(b)); return arr[b]
    cn, p, i = drv[b]; c = cells[cn]; k = kind(c["type"])
    t0 = start_of(cn, c, p)
    if t0 is not None and k in ("FD", "RAMB") or (k == "DSP" and t0 is not None):
        lab = nname(b)
        if lab.startswith("$") and k == "FD":
            dbits = c["connections"].get("D", [])
            if dbits and isinstance(dbits[0], int): lab = "(D)" + nname(dbits[0])
        r = (t0, 0, None, f"{c['type']}:{lab} @{src(c)}")
    elif k in ("LUT", "MUXF", "CARRY", "LUTRAM", "SRL", "DSP", "OTHER"):
        if b in visiting:
            arr[b] = (0.0, 0, None, "loop"); return arr[b]
        visiting.add(b)
        best = None
        for q, bits in c["connections"].items():
            if c.get("port_directions", {}).get(q, "input") != "input": continue
            if k == "CARRY":
                # only inputs that can reach this output bit
                if q in ("S", "DI"):
                    ins = [(x, j) for j, x in enumerate(bits) if j <= i]
                else:
                    ins = [(x, 0) for x in bits]
            elif k == "LUTRAM":
                if not (q.startswith("ADDR") or q in ("A", "DPRA", "A0", "A1", "A2", "A3", "A4", "A5")): continue
                # RAM32M/RAM64M: output DOx reads at ADDRx only (ADDRD is port D's address, the
                # write address; it reaches DOD, not DOA..DOC)
                if c["type"] in ("RAM32M", "RAM64M") and q.startswith("ADDR") and p.startswith("DO") \
                        and q[-1] != p[-1]: continue
                ins = [(x, 0) for x in bits]
            elif k == "SRL":
                if q not in ("A0", "A1", "A2", "A3", "A"): continue
                ins = [(x, 0) for x in bits]
            elif k == "DSP":
                continue
            else:
                ins = [(x, 0) for x in bits]
            for x, j in ins:
                if not isinstance(x, int): continue
                ta, lv, _, st = arrival(x)
                dedicated = (q == "CI") or (k == "MUXF" and q in ("I0", "I1"))
                ta += 0.0 if dedicated else net_delay(x)
                if k == "LUT": d = LUT; dl = 1
                elif k == "MUXF": d = MUXF7; dl = 1
                elif k == "CARRY":
                    if q == "CI": d = 0.114 if p == "CO" else 0.35
                    else: d = 0.45 + 0.114 * (i - j) if p == "CO" else 0.40 + 0.08 * (i - j)
                    dl = 1 if q != "CI" else 0
                else: d = LUT; dl = 1
                cand = (ta + d, lv + dl, x, st)
                if best is None or cand[0] > best[0]: best = cand
        visiting.discard(b)
        if best is None:
            t = CLK2Q["LUTRAM"] if k == "LUTRAM" else (CLK2Q["SRL"] if k == "SRL" else 0.0)
            best = (t, 0, None, f"{c['type']}:{nname(b)}")
        if k == "DSP" and best[2] is None: best = (3.5, 0, None, f"DSP-comb:{nname(b)}")
        r = best
    else:
        r = (0.0, 0, None, "src:" + nname(b))
    arr[b] = r
    return r

# endpoints
ends = []
for cn, c in cells.items():
    k = kind(c["type"]); pd = c.get("port_directions", {})
    for p, bits in c["connections"].items():
        if pd.get(p, "input") != "input" or p in ("C", "CLK") and k in ("FD", "DSP") or "CLK" in p: continue
        if k == "FD":
            su = SETUP.get(p, 0.06)
        elif k == "RAMB":
            su = SETUP["RAMB"]
        elif k == "DSP":
            if p in ("A", "B") and not regd(c, "AREG" if p == "A" else "BREG") and regd(c, "MREG"): su = SETUP["DSPA_M"]
            elif p in ("A", "B", "C", "D") and (regd(c, p + "REG")): su = 0.3
            else: su = SETUP["DSP"]
        elif k == "LUTRAM" and (p.startswith("DI") or p in ("D", "WE") or p.startswith("WADR") or p.startswith("ADDR")):
            su = SETUP["LUTRAMW"]
        elif k == "SRL" and p in ("D", "CE"):
            su = 0.3
        else:
            continue
        for b in bits:
            if not isinstance(b, int): continue
            ta, lv, prev, st = arrival(b)
            tot = ta + net_delay(b) + su
            ends.append((tot, lv, b, st, f"{c['type']}.{p}@{src(c)}", cn))

ends.sort(key=lambda e: -e[0])
seen = set(); out = []
for e in ends:
    key = (e[3], e[4])
    if key in seen: continue
    seen.add(key); out.append(e)
    if len(out) >= N: break
TRACE = [int(x) for x in sys.argv[sys.argv.index("--trace") + 1].split(",")] if "--trace" in sys.argv else []
for k, (tot, lv, b, st, ep, cn) in enumerate(out):
    print(f"{tot:6.2f} ns  {lv:2d} lvl  from {st} -> {ep} {nname(b)}")
    if k in TRACE:
        x = b
        while x is not None:
            t, l, pv, _ = arr[x]
            dc = drv.get(x)
            c = cells[dc[0]] if dc else None
            print(f"        {t:6.2f}  fo={len(sinks.get(x, [])):4d}  {c['type'] if c else '-':9s} {src(c) if c else '':28.28s} {nname(x)[:90]}")
            x = pv

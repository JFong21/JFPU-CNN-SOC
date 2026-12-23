# crit.py <out dir> <pnr log>: name the start and end flops of nextpnr's critical path
import json, re, sys
d, log = sys.argv[1], sys.argv[2]
j = json.load(open(f"{d}/net.json"))["modules"]
m = j[next(iter(j))] if len(j) == 1 else j[[k for k in j if j[k].get("attributes", {}).get("top")][0]]
names = {}
for n, v in m["netnames"].items():
    for i, b in enumerate(v["bits"]):
        if isinstance(b, int) and (b not in names or (names[b].startswith("$") and not n.startswith("$"))):
            names[b] = f"{n}[{i}]"
txt = open(log).read()
blk = txt[txt.rindex("Critical path report for clock"):]
blk = blk[:blk.index("routing")]
srcs = re.findall(r"Source (\S+)\.(\w+)", blk); sinks = re.findall(r"Sink (\S+)\.(\w+)", blk)
def nm(cell, pin):
    c = m["cells"].get(cell)
    if not c: return cell
    bits = c["connections"].get(pin, [])
    return f"{c['type']} {pin}={names.get(bits[0]) if bits else '?'}" + (f" Q={names.get(c['connections']['Q'][0])}" if 'Q' in c['connections'] else "")
print("from:", nm(*srcs[0])); print("to:  ", nm(*sinks[-1]))
print("levels:", sum(1 for s in srcs[1:] if not 'carry4' in s[0]), "LUT/MUX +", len({s[0] for s in srcs if 'carry4' in s[0]}), "CARRY4")
print(re.search(r"([\d.]+) ns logic, ([\d.]+) ns", txt[txt.rindex("Critical path report for clock"):]).group(0) if True else "")

"""Convert SingleStepTests/sm83 JSON files (MIT, https://github.com/SingleStepTests/sm83) into
the plain text the C++ bench (tb_cpu.cpp) reads. One test per three lines:

  I pc sp a f b c d e h l ime n  addr val ...      initial state + RAM
  C n  addr data kind ...                          bus per M-cycle (kind 0 idle 1 read 2 write,
                                                   data -1 when the test leaves it open)
  F pc sp a f b c d e h l ime n  addr val ...      final state (ime = ime | ei) + RAM
"""
import json
import sys

REGS = ("pc", "sp", "a", "f", "b", "c", "d", "e", "h", "l")


def state(s):
    ime = s.get("ime", 0) | s.get("ei", 0)
    ram = s["ram"]
    return " ".join(str(s[r]) for r in REGS) + f" {ime} {len(ram)} " + " ".join(f"{a} {v}" for a, v in ram)


def main(out, files, limit):
    with open(out, "w") as fo:
        for fn in files:
            for t in json.load(open(fn))[:limit]:
                fo.write("I " + state(t["initial"]) + "\n")
                cyc = []
                for a, d, k in t["cycles"]:
                    kind = 1 if k[0] == "r" else 2 if k[1] == "w" else 0
                    cyc.append(f"{a if a is not None else 0} {d if d is not None else -1} {kind}")
                fo.write(f"C {len(cyc)} " + " ".join(cyc) + "\n")
                fo.write("F " + state(t["final"]) + "\n")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[3:], int(sys.argv[2]))

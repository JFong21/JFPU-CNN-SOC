#!/usr/bin/env python3
"""Send a shader program to the GPU on the Nexys A7 over the USB-UART (1 Mbaud).

    python3 gpu/host/gp_load.py prog.gsl --port COM6           compile, load, start
    python3 gpu/host/gp_load.py prog.s   --port /dev/ttyUSB1   assemble, load, start
    python3 gpu/host/gp_load.py demo.gsl --port COM6 --set zoomspeed=3   change a uniform live
    python3 gpu/host/gp_load.py --port COM6 --stat             frame time, divergence numbers
                                     (add --mhz 75 or 50 for a build at that clock)
    python3 gpu/host/gp_load.py --port COM6 --halt | --go

Commands (gpu/rtl/gp_load.sv): 'I' addr16 n16 words (halts), 'C' addr16 n16 words (live),
'G' start from frame 0, 'H' halt, 'Q' status -> 'S' + 8 words. Each but 'Q' answers 'K'.
Needs pyserial (pip install pyserial).
"""
import argparse
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import gp_asm   # noqa: E402
import gpc      # noqa: E402

CHUNK = 256          # words a packet


def pk_words(cmd, addr, words):
    out = b""
    for k in range(0, len(words), CHUNK):
        part = words[k:k + CHUNK]
        out += cmd + struct.pack("<HH", addr + k, len(part)) + b"".join(struct.pack("<I", w & 0xFFFFFFFF) for w in part)
    return out


def program_bytes(imem, cmem):
    """the whole load: instructions, constant memory (dense runs), go.  -> (bytes, number of 'K')."""
    b = pk_words(b"I", 0, imem)
    nk = (len(imem) + CHUNK - 1) // CHUNK
    addrs = sorted(cmem)
    i = 0
    while i < len(addrs):
        j = i
        while j + 1 < len(addrs) and addrs[j + 1] == addrs[j] + 1:
            j += 1
        run = [cmem[a] for a in addrs[i:j + 1]]
        b += pk_words(b"C", addrs[i], run)
        nk += (len(run) + CHUNK - 1) // CHUNK
        i = j + 1
    return b + b"G", nk + 1


def build(path):
    src = open(path).read()
    if path.endswith(".gsl"):
        _, imem, cmem, syms = gpc.compile_src(src)
    else:
        imem, cmem, _ = gp_asm.assemble(src)
        syms = {}
    return imem, cmem, syms


STAT = ["clocks of the last frame", "instructions", "lane-instructions", "stack pops", "frames shown",
        "state", "frames in the last second", "magic"]


def parse_stat(b):
    assert b[:1] == b"S" and len(b) == 33, b
    return list(struct.unpack("<8I", b[1:]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("prog", nargs="?")
    ap.add_argument("--port", required=True)
    ap.add_argument("--set", action="append", default=[], help="uniform=value (needs the .gsl)")
    ap.add_argument("--stat", action="store_true")
    ap.add_argument("--halt", action="store_true")
    ap.add_argument("--go", action="store_true")
    ap.add_argument("--mhz", type=float, default=100.0, help="logic clock of the build (build.tcl -clk_mhz)")
    a = ap.parse_args()
    import serial
    s = serial.Serial(a.port, 1_000_000, timeout=2)
    if a.prog:
        imem, cmem, syms = build(a.prog)
        if a.set:
            for kv in a.set:
                name, val = kv.split("=")
                u = syms[name]
                v = int(round(float(val) * 65536)) if u["type"] == "fix" else int(val, 0)
                s.write(pk_words(b"C", u["addr"], [v]))
                assert s.read(1) == b"K", "no answer"
                print("%s = %s" % (name, val))
        else:
            data, nk = program_bytes(imem, cmem)
            s.write(data)
            got = s.read(nk)
            assert got == b"K" * nk, "board answered %r" % got
            print("%d instructions, %d constant words loaded" % (len(imem), len(cmem)))
    if a.halt or a.go:
        s.write(b"H" if a.halt else b"G")
        assert s.read(1) == b"K"
    if a.stat:
        s.write(b"Q")
        st = parse_stat(s.read(33))
        for name, v in zip(STAT, st):
            print("%-28s %d" % (name, v))
        if st[1]:
            print("%-28s %.2f of 16" % ("threads active / instruction", st[2] / st[1]))
            print("%-28s %.2f ms at %g MHz" % ("frame time", st[0] / (a.mhz * 1e3), a.mhz))


if __name__ == "__main__":
    main()

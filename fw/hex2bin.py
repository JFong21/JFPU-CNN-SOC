#!/usr/bin/env python3
"""$readmemh file (one word per line, any width) -> little-endian binary: hex2bin.py in.hex out.bin"""
import sys

out = bytearray()
for line in open(sys.argv[1]):
    line = line.split("//")[0].strip()
    if line:
        out += int(line, 16).to_bytes(len(line) // 2, "little")
open(sys.argv[2], "wb").write(out)

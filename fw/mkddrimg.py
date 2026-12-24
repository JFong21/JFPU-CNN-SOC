#!/usr/bin/env python3
"""Finish a DDR2 program image (fw/link_ddr.ld, guide 37).

    mkddrimg.py prog.bin prog.ddr.hex [prog.img]

Fills in the header's checksum (word 3) and writes:
  prog.ddr.hex  one 128-bit DDR2 word per line, for the simulation's DDR2 model ($readmemh)
  prog.img      the patched binary, what host/load_ddr.py sends to the boot loader

The checksum is fw/ddrboot.c's: over the 32-bit words after the header,
s = (s rotated left by 1) + word.
"""
import struct
import sys

MAGIC = 0x5550464A


def checksum(words):
    s = 0
    for w in words:
        s = (((s << 1) | (s >> 31)) + w) & 0xFFFFFFFF
    return s


def main():
    data = bytearray(open(sys.argv[1], "rb").read())
    data += b"\0" * (-len(data) % 16)
    magic, length, entry, _ = struct.unpack_from("<4I", data, 0)
    if magic != MAGIC:
        sys.exit(f"{sys.argv[1]}: no image header (magic {magic:#x})")
    if length > len(data) or length % 16:
        sys.exit(f"{sys.argv[1]}: header length {length} doesn't fit the {len(data)}-byte binary")
    data = data[:length]
    words = struct.unpack_from(f"<{(length - 16) // 4}I", data, 16)
    struct.pack_into("<I", data, 12, checksum(words))
    with open(sys.argv[2], "w", newline="\n") as f:
        for i in range(0, length, 16):
            f.write("%032x\n" % int.from_bytes(data[i:i + 16], "little"))
    if len(sys.argv) > 3:
        open(sys.argv[3], "wb").write(data)
    print(f"{sys.argv[2]}: {length} bytes, entry {entry:#010x}")


if __name__ == "__main__":
    main()

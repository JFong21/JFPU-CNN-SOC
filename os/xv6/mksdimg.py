#!/usr/bin/env python3
"""Make a microSD card image for xv6 (guide 44): an MBR partition table with one partition of type
0xDA ("non-FS data", so a PC leaves it alone) starting at 1 MiB, the usual place, holding fs.img.

    mksdimg.py <fs.img> <sd.img>

The kernel (sd.c) looks for that partition; a card without a partition table has the file system
from sector 0. The image is what a real card holds: `dd if=sd.img of=/dev/sdX bs=1M` (that erases
the card's own file system), or in the simulation the card model's +sd_image=.
"""
import struct
import sys

START = 2048                  # sectors: 1 MiB


def main():
    fs = open(sys.argv[1], "rb").read()
    nsec = (len(fs) + 511) // 512
    mbr = bytearray(512)
    # partition 1: not bootable, CHS fields unused (0xFE/0xFF/0xFF: "use the LBA"), type 0xDA
    mbr[446:462] = struct.pack("<B3sB3sII", 0x00, b"\xfe\xff\xff", 0xDA, b"\xfe\xff\xff", START, nsec)
    mbr[510:512] = b"\x55\xaa"
    img = bytes(mbr) + bytes(512 * (START - 1)) + fs + bytes(nsec * 512 - len(fs))
    open(sys.argv[2], "wb").write(img)


if __name__ == "__main__":
    main()

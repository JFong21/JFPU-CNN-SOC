#!/usr/bin/env python3
"""Make a microSD card image for xv6 (guides 44 and 67): an MBR partition table, then the partitions.

    mksdimg.py <fs.img> <sd.img>                       the file system only (guide 44)
    mksdimg.py <fs.img> <sd.img> --kernel <xv6.img>    a bootable card for the board (guide 67)

The file system goes in a partition of type 0xDA ("non-FS data", so a PC leaves it alone); the
kernel (sd.c) looks for that partition, and a card without a partition table has the file system
from sector 0.

With --kernel, the first partition, at 1 MiB (the usual place), has type 0x7F (set aside for
one's own use) and holds the kernel image as fw/mkddrimg.py made it (header with magic, length,
entry point and checksum, then the program). fw/sdboot.c, the board's boot loader, reads it into
DDR2 and starts it. The kernel partition is 4 MiB (the boot loader takes up to 3 MiB); the file
system's partition starts right after it.

Writing the image to a card erases everything on it:
  Windows   balenaEtcher or Win32 Disk Imager ("Write"), choosing the card's drive letter
  Linux     dd if=sd.img of=/dev/sdX bs=1M conv=fsync     (check X with lsblk first!)
In the simulation the image is the card model's +sd_image=.
"""
import argparse
import struct

ALIGN = 2048                  # sectors: 1 MiB
KERNEL_SECS = 8192            # 4 MiB for the kernel partition
MAGIC = 0x5550464A


def entry(ptype, start, nsec):
    # not bootable, CHS fields unused (0xFE/0xFF/0xFF: "use the LBA")
    return struct.pack("<B3sB3sII", 0x00, b"\xfe\xff\xff", ptype, b"\xfe\xff\xff", start, nsec)


def build(fs, kernel=None):
    """the whole card image as bytes"""
    if kernel is not None:
        magic, length = struct.unpack_from("<2I", kernel, 0)
        if magic != MAGIC or length != len(kernel):
            raise SystemExit("kernel: not a fw/mkddrimg.py image (use os/xv6/build/xv6.img)")
        if len(kernel) > (3 << 20):
            raise SystemExit("kernel: more than the boot loader's 3 MiB")
    nfs = (len(fs) + 511) // 512
    parts, data = [], []
    start = ALIGN
    if kernel is not None:
        parts.append(entry(0x7F, start, KERNEL_SECS))
        data.append((start, kernel))
        start += KERNEL_SECS
    parts.append(entry(0xDA, start, nfs))
    data.append((start, fs))
    end = start + nfs
    img = bytearray(end * 512)
    for i, p in enumerate(parts):
        img[446 + 16 * i:462 + 16 * i] = p
    img[510:512] = b"\x55\xaa"
    for s, d in data:
        img[s * 512:s * 512 + len(d)] = d
    return bytes(img)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("fs")
    ap.add_argument("out")
    ap.add_argument("--kernel", help="xv6.img (fw/mkddrimg.py's output) for a bootable card")
    a = ap.parse_args()
    fs = open(a.fs, "rb").read()
    kernel = open(a.kernel, "rb").read() if a.kernel else None
    open(a.out, "wb").write(build(fs, kernel))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Check an xv6 file system image from the host (guide 44): the card image after a power cut and
xv6's recovery must be a consistent file system.

    fsck.py <image> [--cat PATH] [--ls PATH]

<image> is a bare fs.img or a card image with xv6's MBR partition (type 0xDA, os/xv6/mksdimg.py).
Checks (layout from kernel/fs.h and mkfs/mkfs.c):
  - the superblock's magic and layout
  - every directory has "." (itself) and ".." (its parent), every entry names an allocated inode
  - every block an inode uses (direct, the indirect block, indirect) is a data block, used once,
    marked in the bitmap; and every block the bitmap marks is used by some inode (no leaks)
  - a file's block list matches its size; nlink = the directory entries naming it (not ".")
  - no allocated inode outside the tree (an orphan)
  - the log is empty (header n = 0) once xv6 has booted, or --log-ok to allow a pending log
Exit code 0 and "fsck: clean" when all of that holds; otherwise one line per problem.
Also usable as a module: Fs(image).read("/path").
"""
import argparse
import struct
import sys

BSIZE = 1024
NDIRECT = 12
NINDIRECT = BSIZE // 4
FSMAGIC = 0x10203040
T_DIR, T_FILE, T_DEVICE = 1, 2, 3
DINODE = struct.Struct("<hhhhI13I")         # type, major, minor, nlink, size, addrs[13]
IPB = BSIZE // DINODE.size
ROOTINO = 1


class Fs:
    def __init__(self, path):
        data = open(path, "rb").read()
        off = 0
        if data[510:512] == b"\x55\xaa":
            for i in range(4):
                e = data[446 + 16 * i: 462 + 16 * i]
                if e[4] == 0xDA:
                    off = struct.unpack("<I", e[8:12])[0] * 512
                    break
        self.img = data[off:]
        (self.magic, self.size, self.nblocks, self.ninodes, self.nlog, self.logstart,
         self.inodestart, self.bmapstart) = struct.unpack("<8I", self.block(1)[:32])

    def block(self, b):
        return self.img[b * BSIZE:(b + 1) * BSIZE]

    def inode(self, inum):
        blk = self.block(self.inodestart + inum // IPB)
        f = DINODE.unpack_from(blk, (inum % IPB) * DINODE.size)
        return dict(type=f[0], major=f[1], minor=f[2], nlink=f[3], size=f[4], addrs=list(f[5:]))

    def blocks_of(self, ino):
        """the data blocks of an inode in order, and the indirect block (or 0)"""
        bl = [a for a in ino["addrs"][:NDIRECT]]
        ind = ino["addrs"][NDIRECT]
        if ind:
            bl += list(struct.unpack("<%dI" % NINDIRECT, self.block(ind)))
        return bl, ind

    def data(self, ino):
        bl, _ = self.blocks_of(ino)
        n = (ino["size"] + BSIZE - 1) // BSIZE
        return b"".join(self.block(b) for b in bl[:n])[:ino["size"]]

    def entries(self, inum):
        d = self.data(self.inode(inum))
        for i in range(0, len(d), 16):
            num, name = struct.unpack("<H14s", d[i:i + 16])
            if num:
                yield name.rstrip(b"\0").decode("latin-1"), num

    def lookup(self, path):
        inum = ROOTINO
        for part in [p for p in path.split("/") if p]:
            inum = dict(self.entries(inum)).get(part)
            if inum is None:
                return None
        return inum

    def read(self, path):
        inum = self.lookup(path)
        return None if inum is None else self.data(self.inode(inum))

    def bitmap(self, b):
        blk = self.block(self.bmapstart + b // (BSIZE * 8))
        bi = b % (BSIZE * 8)
        return (blk[bi // 8] >> (bi % 8)) & 1

    def log_n(self):
        return struct.unpack("<i", self.block(self.logstart)[:4])[0]

    def check(self, log_ok=False):
        errs = []
        if self.magic != FSMAGIC:
            return ["bad superblock magic 0x%x" % self.magic]
        datastart = self.bmapstart + self.size // (BSIZE * 8) + 1
        if self.size - datastart != self.nblocks:
            errs.append("superblock: %d data blocks, layout says %d" % (self.nblocks, self.size - datastart))
        if not log_ok and self.log_n() != 0:
            errs.append("the log holds %d uncommitted-or-uninstalled blocks" % self.log_n())
        used = {}
        refs = {}
        seen = set()

        def use(b, who):
            if not datastart <= b < self.size:
                errs.append("%s uses block %d, outside the data blocks" % (who, b))
            elif b in used:
                errs.append("block %d used by %s and %s" % (b, used[b], who))
            else:
                used[b] = who

        def walk(inum, parent, path):
            if inum in seen:
                return
            seen.add(inum)
            ino = self.inode(inum)
            if ino["type"] not in (T_DIR, T_FILE, T_DEVICE):
                errs.append("%s: inode %d is free (type %d)" % (path, inum, ino["type"]))
                return
            bl, ind = self.blocks_of(ino)
            n = (ino["size"] + BSIZE - 1) // BSIZE
            if n > NDIRECT + NINDIRECT:
                errs.append("%s: size %d too big" % (path, ino["size"]))
                return
            for i, b in enumerate(bl):
                if i < n and b == 0:
                    errs.append("%s: hole at block %d of %d" % (path, i, n))
                if i >= n and b != 0 and (i < NDIRECT or ind):
                    errs.append("%s: block %d beyond the size (%d bytes) is %d" % (path, i, ino["size"], b))
                if b and i < n:
                    use(b, path)
            if ind:
                if n <= NDIRECT:
                    errs.append("%s: an indirect block it doesn't need" % path)
                use(ind, path + " (indirect)")
            if ino["type"] == T_DIR:
                ents = list(self.entries(inum))
                names = dict(ents)
                if names.get(".") != inum:
                    errs.append("%s: '.' is %s, not %d" % (path, names.get("."), inum))
                if names.get("..") != parent:
                    errs.append("%s: '..' is %s, not %d" % (path, names.get(".."), parent))
                for name, num in ents:
                    if name != ".":
                        refs[num] = refs.get(num, 0) + 1
                    if name not in (".", ".."):
                        if not 0 < num < self.ninodes:
                            errs.append("%s/%s: inode %d out of range" % (path, name, num))
                            continue
                        walk(num, inum, path.rstrip("/") + "/" + name)

        walk(ROOTINO, ROOTINO, "/")
        for inum in range(1, self.ninodes):
            ino = self.inode(inum)
            if ino["type"] != 0 and inum not in seen:
                errs.append("inode %d (type %d, nlink %d) is in no directory" % (inum, ino["type"], ino["nlink"]))
            if inum in seen and ino["nlink"] != refs.get(inum, 0):
                errs.append("inode %d: nlink %d, %d directory entries" % (inum, ino["nlink"], refs.get(inum, 0)))
        for b in range(datastart, self.size):
            if self.bitmap(b) and b not in used:
                errs.append("block %d is marked used but nothing uses it" % b)
            if not self.bitmap(b) and b in used:
                errs.append("block %d is used by %s but free in the bitmap" % (b, used[b]))
        for b in range(datastart):
            if not self.bitmap(b):
                errs.append("metadata block %d is free in the bitmap" % b)
        return errs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image")
    ap.add_argument("--cat")
    ap.add_argument("--ls")
    ap.add_argument("--log-ok", action="store_true")
    a = ap.parse_args()
    fs = Fs(a.image)
    if a.cat:
        d = fs.read(a.cat)
        if d is None:
            sys.exit("fsck: no %s" % a.cat)
        sys.stdout.write(d.decode("latin-1"))
        return
    if a.ls:
        inum = fs.lookup(a.ls)
        for name, num in fs.entries(inum):
            ino = fs.inode(num)
            print("%-14s %d %3d %d" % (name, ino["type"], num, ino["size"]))
        return
    errs = fs.check(a.log_ok)
    for e in errs:
        print("fsck:", e)
    if errs:
        sys.exit(1)
    print("fsck: clean (%d inodes in use, %d data blocks in use)" % (
        sum(fs.inode(i)["type"] != 0 for i in range(1, fs.ninodes)),
        sum(fs.bitmap(b) for b in range(fs.bmapstart + fs.size // (BSIZE * 8) + 1, fs.size))))


if __name__ == "__main__":
    main()

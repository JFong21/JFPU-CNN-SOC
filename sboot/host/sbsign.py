#!/usr/bin/env python3
"""Secure boot signing tool (guide 49): keys, signed images, and a PC check of what the ROM checks.

    sbsign.py keygen KEY.json [--levels H10/W8,H10/W8] [--test] [--seed HEX]
    sbsign.py pubhash KEY.json [--svh FILE]           SHA-256 of the public key (the KEYHASH fuse)
    sbsign.py sign KEY.json IMG OUT [--svn N] [--debug] [--hex OUT.ddr.hex] [--index N]
    sbsign.py verify OUT --keyhash HEX [--min-svn N]  the boot ROM's checks, in Python

IMG is a DDR2 program image (fw/mkddrimg.py's .img: header "JFPU", length, entry, checksum). The
signed file is the image followed by a signature block:

    +0   "JFSB"
    +4   flags      bit 0: allow JTAG debug once this image has booted
    +8   svn        security version: the ROM refuses images below the board's MIN_SVN
    +12  siglen     bytes of HSS signature
    +16  the HSS public key (60 bytes)
    +76  the HSS signature (siglen bytes)
(the three numbers little-endian). The signature covers the image and the block's first 16 bytes,
so the flags and the version can't be changed either. The ROM checks the public key against the
KEYHASH it was built with, then the signature (fw/sboot.c).

LMS keys are stateful: each signature uses up one one-time key, and two signatures from the same one
let anyone forge. The key file keeps the next unused index, and `sign` saves the advanced index
*before* it writes the signature. So never restore an older copy of a real key file, or sign from
two copies at once: both would hand out the same one-time keys again. --index picks one by hand, and is refused unless the key file is
marked as a test key (test keys are public anyway: sboot/keys/).
"""
import argparse
import hashlib
import json
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import hsslms as H  # noqa: E402

IMG_MAGIC = 0x5550464A
SB_MAGIC = b"JFSB"
FLAG_DEBUG = 1
DDR_IMG = 0x80100000
IMG_MAX = 3 << 20
TEST_WARNING = ("TEST KEY - NOT SECRET. Its private half is in a public repository, so anyone can sign "
                "images with it. Never build a board you rely on with this key's hash.")


def parse_levels(s):
    out = []
    for part in s.split(","):
        h, w = part.split("/")
        out.append((H.lms_by_name("LMS_SHA256_M32_" + h), H.lmots_by_name("LMOTS_SHA256_N32_" + w)))
    return out


def load_key(path):
    d = json.load(open(path))
    levels = [(H.LMS[l["lms"]], H.LMOTS[l["lmots"]]) for l in d["levels"]]
    return d, H.HssKey(levels, bytes.fromhex(d["seed"]), bytes.fromhex(d["I"]), d["next_index"])


def save_key(path, d):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(d, f, indent=2)
        f.write("\n")
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def pubhash(pub):
    return hashlib.sha256(pub).digest()


def cmd_keygen(a):
    if os.path.exists(a.key):
        sys.exit("%s exists: a new key would orphan every image signed with it" % a.key)
    if a.seed and not a.test:
        sys.exit("--seed is for test keys only: anyone who learns or guesses the seed can sign")
    levels = parse_levels(a.levels)
    seed = bytes.fromhex(a.seed) if a.seed else os.urandom(32)
    I = hashlib.sha256(b"jfpu-hss-I" + seed).digest()[:16] if a.seed else os.urandom(16)
    d = {"warning": TEST_WARNING if a.test else "PRIVATE KEY: keep it secret and backed up together with next_index",
         "test_key": bool(a.test),
         "levels": [{"lms": l.code, "lmots": o.code, "name": H.NAMES[l.code] + "/" + H.NAMES[1000 + o.code]}
                    for l, o in levels],
         "seed": seed.hex(), "I": I.hex(), "next_index": 0}
    k = H.HssKey(levels, seed, I)
    d["public_key"] = k.pub.hex()
    d["keyhash"] = pubhash(k.pub).hex()
    d["capacity"] = k.capacity
    save_key(a.key, d)
    print("%s: %d signatures, KEYHASH %s" % (a.key, k.capacity, d["keyhash"]))


def cmd_pubhash(a):
    d, k = load_key(a.key)
    kh = pubhash(k.pub)
    assert kh.hex() == d["keyhash"], "key file's keyhash doesn't match its key"
    print(kh.hex())
    if a.svh:
        with open(a.svh, "w", newline="\n") as f:
            f.write("// SHA-256 of the HSS public key in %s (sboot/host/sbsign.py pubhash).\n"
                    % os.path.basename(a.key))
            if d.get("test_key"):
                f.write("// %s\n" % TEST_WARNING)
            f.write("`define SB_KEYHASH 256'h%s\n" % kh.hex())


def read_image(path):
    data = open(path, "rb").read()
    if len(data) < 32:
        sys.exit("%s: too short for an image" % path)
    magic, length, entry, _ = struct.unpack_from("<4I", data, 0)
    if magic != IMG_MAGIC or length != len(data) or length % 16 or length > IMG_MAX:
        sys.exit("%s: not a finished DDR2 image (fw/mkddrimg.py)" % path)
    if not DDR_IMG <= entry < DDR_IMG + length:
        sys.exit("%s: entry point %#x outside the image" % (path, entry))
    return data


def ddr_hex(blob, path):
    blob = blob + b"\0" * (-len(blob) % 16)
    with open(path, "w", newline="\n") as f:
        for i in range(0, len(blob), 16):
            f.write("%032x\n" % int.from_bytes(blob[i:i + 16], "little"))


def cmd_sign(a):
    d, k = load_key(a.key)
    img = read_image(a.img)
    if a.index is not None:
        if not d.get("test_key"):
            sys.exit("--index is for test keys only: a real key must never reuse a one-time key")
        index = a.index
    else:
        index = d["next_index"]
        d["next_index"] = index + 1
        save_key(a.key, d)          # used up before the signature exists, even if we crash now
    if index >= k.capacity:
        sys.exit("key exhausted (%d signatures)" % k.capacity)
    hdr = SB_MAGIC + struct.pack("<III", FLAG_DEBUG if a.debug else 0, a.svn, k.sig_len())
    sig = k.sign(img + hdr, index=index)
    assert len(sig) == k.sig_len() and H.hss_verify(k.pub, img + hdr, sig)
    blob = img + hdr + k.pub + sig
    open(a.out, "wb").write(blob)
    if a.hex:
        ddr_hex(blob, a.hex)
    print("%s: %d-byte image + %d-byte signature block, svn %d%s, one-time key %d" %
          (a.out, len(img), len(blob) - len(img), a.svn, ", debug allowed" if a.debug else "", index))


def check(blob, keyhash, min_svn=0, n=None):
    """What fw/sboot.c checks, in order: (0, info) or (reason, text)."""
    if len(blob) < 32:
        return 1, "no image"
    magic, length, entry, _ = struct.unpack_from("<4I", blob, 0)
    if magic != IMG_MAGIC or length < 32 or length > IMG_MAX or length % 16 or not DDR_IMG <= entry < DDR_IMG + length:
        return 1, "bad image header"
    if len(blob) < length + 76 or blob[length:length + 4] != SB_MAGIC:
        return 2, "no signature block"
    flags, svn, siglen = struct.unpack_from("<III", blob, length + 4)
    total = length + 76 + siglen
    if siglen > 16384 or total > IMG_MAX or len(blob) < total or (n is not None and n != total):
        return 2, "truncated or oversized"
    pub = blob[length + 16:length + 76]
    if pubhash(pub) != keyhash:
        return 3, "wrong key"
    if not H.hss_verify(pub, blob[:length + 16], blob[length + 76:total]):
        return 4, "bad signature"
    if svn < min_svn:
        return 5, "old version (rollback)"
    return 0, "good: entry %#x, svn %d, flags %#x" % (entry, svn, flags)


def cmd_verify(a):
    blob = open(a.img, "rb").read()
    r, text = check(blob, bytes.fromhex(a.keyhash), a.min_svn, len(blob))
    print(text)
    sys.exit(r)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("keygen")
    g.add_argument("key")
    g.add_argument("--levels", default="H10/W8,H10/W8", help="HSS levels, top first (default 2 x H10/W8)")
    g.add_argument("--test", action="store_true", help="mark it a public test key")
    g.add_argument("--seed", help="derive the key from this seed (test keys: reproducible)")
    g = sub.add_parser("pubhash")
    g.add_argument("key")
    g.add_argument("--svh", help="also write it as `define SB_KEYHASH for the RTL")
    g = sub.add_parser("sign")
    g.add_argument("key")
    g.add_argument("img")
    g.add_argument("out")
    g.add_argument("--svn", type=int, default=0)
    g.add_argument("--debug", action="store_true", help="allow JTAG debug after this image boots")
    g.add_argument("--hex", help="also write the DDR2 model's image (one 128-bit word per line)")
    g.add_argument("--index", type=int, help="one-time key to use (test keys only)")
    g = sub.add_parser("verify")
    g.add_argument("img")
    g.add_argument("--keyhash", required=True)
    g.add_argument("--min-svn", type=int, default=0)
    a = ap.parse_args()
    {"keygen": cmd_keygen, "pubhash": cmd_pubhash, "sign": cmd_sign, "verify": cmd_verify}[a.cmd](a)


if __name__ == "__main__":
    main()

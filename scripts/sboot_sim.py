#!/usr/bin/env python3
"""Secure boot, end to end in the SoC model (guide 49; make sb-test).

    sboot_sim.py --hw sim/obj/sboot/Vsoc_top --sw sim/obj/sboot_sw/Vsoc_top [--min-svn 1] [--quick]

Signs the DDR2 test programs with the TEST key (sboot/keys/), then boots the SECURE model with:
  good images        sbhello (reports the boot, tries to undo the lock), sbtest (the ROM's verifier on
                     the engine against RFC 8554's test cases), ddrcoremark, ddrmnist: each must start
                     and pass; MEASURE must be the signature's Q as Python computes it
  refused images     a code byte changed, the debug flag or the version changed after signing, signed
                     with another key, another key's signature under the trusted public key, the
                     signature cut short, no signature block, an older version than MIN_SVN, nothing
                     at all: each must be refused for the right reason and never start
  the UART           an empty DDR2: a cut-off file, then an altered one, then a good one sent with
                     sboot/host/sb_load.py: 'E'+'2', 'E'+'4', 'K', and the program runs
  JTAG               the debugger reads IDCODE 0 and can't halt the CPU while the ROM runs and after
                     an image that doesn't allow debug; after one that does, IDCODE is 0x1DEB0001 and
                     it halts the CPU; its system reset (ndmreset) closes the gate again until the ROM
                     has checked the image again. On the sboot_sw model (SB_DBG_OK=0, a production
                     board) the same debug-signed image boots but the gate stays shut
  boot time          cycles from the ROM's start to the jump, with the engine and in software, for
                     each good image (sim/sboot/boot_times.csv)
"""
import argparse
import csv
import os
import socket
import struct
import subprocess
import sys
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "sboot", "host"))
import hsslms as H  # noqa: E402
import sbsign  # noqa: E402
import sb_load  # noqa: E402

OUT = os.path.join(ROOT, "sim", "sboot")
FW = os.path.join(ROOT, "fw", "build")
FAILS = []


def check(cond, what):
    print("  %-70s %s" % (what, "ok" if cond else "FAIL"))
    if not cond:
        FAILS.append(what)


def ddr_hex(blob, name):
    path = os.path.join(OUT, name + ".ddr.hex")
    sbsign.ddr_hex(blob, path)
    return path


def sign(key, img, svn=1, debug=False, index=0):
    d, k = sbsign.load_key(key)
    hdr = sbsign.SB_MAGIC + struct.pack("<III", sbsign.FLAG_DEBUG if debug else 0, svn, k.sig_len())
    return img + hdr + k.pub + k.sign(img + hdr, index=index)


def run(model, image, cycles, extra=()):
    args = [model, "+ddr_image=" + image, "+sw=0x8000", "+cycles=%d" % cycles] + list(extra)
    p = subprocess.run(args, capture_output=True, text=True, timeout=3600)
    return p.returncode, p.stdout


def boot_cycles(out):
    for line in out.split("\n"):
        if "verified in" in line:
            return int(line.split("verified in ")[1].split()[0])
    return None


def q_of(blob):
    """The bottom-level message digest Q of a signed blob: what the ROM records in MEASURE."""
    length = struct.unpack_from("<I", blob, 4)[0]
    siglen = struct.unpack_from("<I", blob, length + 12)[0]
    pub, sig, msg = blob[length + 16:length + 76], blob[length + 76:length + 76 + siglen], blob[:length + 16]
    L = int.from_bytes(pub[:4], "big")
    off = 4
    key = pub[4:]
    for _ in range(L - 1):
        n = H.lms_sig_len(sig, off)
        key = sig[off + n:off + n + 56]
        off += n + 56
    q = int.from_bytes(sig[off:off + 4], "big")
    return H.lmots_message_digest(int.from_bytes(sig[off + 4:off + 8], "big"), key[8:24], q, sig[off + 8:off + 40], msg)


# ---- JTAG over the model's remote_bitbang port ---------------------------------------------------
class Jtag:
    def __init__(self, port):
        for _ in range(100):
            try:
                self.s = socket.create_connection(("127.0.0.1", port))
                break
            except OSError:
                time.sleep(0.1)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.cmd, self.nread = bytearray(), 0

    def clk(self, tms, tdi=0, read=False):
        self.cmd += bytes([ord("0") + (tms << 1 | tdi)])
        if read:
            self.cmd += b"R"
            self.nread += 1
        self.cmd += bytes([ord("0") + (4 | tms << 1 | tdi)])

    def flush(self):
        self.s.sendall(bytes(self.cmd))
        got = b""
        while len(got) < self.nread:
            got += self.s.recv(self.nread - len(got))
        self.cmd, self.nread = bytearray(), 0
        return [c - ord("0") for c in got]

    def reset(self):
        for _ in range(6):
            self.clk(1)
        self.clk(0)
        self.flush()

    def shift(self, ir, value, n):
        if ir:
            self.clk(1); self.clk(1); self.clk(0); self.clk(0)        # -> Shift-IR
        else:
            self.clk(1); self.clk(0); self.clk(0)                     # -> Shift-DR
        for i in range(n):
            self.clk(1 if i == n - 1 else 0, (value >> i) & 1, read=True)
        self.clk(1); self.clk(0)                                      # Update, Run-Test/Idle
        for _ in range(8):
            self.clk(0)
        bits = self.flush()
        return sum(b << i for i, b in enumerate(bits))

    def idcode(self):
        self.reset()
        return self.shift(False, 0, 32)

    def dmi(self, addr, data=0, write=False):
        self.shift(True, 0x11, 5)
        self.shift(False, (addr << 34) | (data << 2) | (2 if write else 1), 41)
        r = self.shift(False, 0, 41)                                  # nop: the result comes back
        return (r >> 2) & 0xFFFFFFFF

    def quit(self):
        self.s.sendall(b"Q")


def jtag_session(model, image, port, steps, cycles=40_000_000):
    """Start the model with +jtag, wait for console lines, run JTAG steps. Returns the console."""
    p = subprocess.Popen([model, "+ddr_image=" + image, "+sw=0", "+jtag=%d" % port, "+cycles=%d" % cycles],
                         stdout=subprocess.PIPE, text=True)
    line = p.stdout.readline()
    assert "remote_bitbang" in line, line
    j = Jtag(port)
    out = []

    def wait_for(text):
        while True:
            l = p.stdout.readline()
            if not l:
                return False
            out.append(l)
            if text in l:
                return True
    steps(j, wait_for)
    j.quit()
    rest, _ = p.communicate(timeout=600)
    return "".join(out) + rest


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hw", required=True)
    ap.add_argument("--sw", required=True)
    ap.add_argument("--min-svn", type=int, default=1)
    ap.add_argument("--quick", action="store_true", help="skip the slow software-ROM timings")
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    key = os.path.join(ROOT, "sboot", "keys", "TEST-ONLY-key.json")
    wrong = os.path.join(ROOT, "sboot", "keys", "TEST-ONLY-wrong-key.json")
    svn = max(a.min_svn, 1)

    print("signing (TEST key, one-time keys chosen by hand: the test key is public)")
    imgs = {n: open(os.path.join(FW, n + ".img"), "rb").read() for n in ("sbhello", "sbtest", "ddrcoremark", "ddrmnist")}
    good = {"sbhello": sign(key, imgs["sbhello"], svn, index=0),
            "sbtest": sign(key, imgs["sbtest"], svn, index=2),
            "ddrcoremark": sign(key, imgs["ddrcoremark"], svn, index=3),
            "ddrmnist": sign(key, imgs["ddrmnist"], svn, index=4)}
    hello_dbg = sign(key, imgs["sbhello"], svn, debug=True, index=1)
    h = good["sbhello"]
    L = len(imgs["sbhello"])
    bad = {}
    b = bytearray(h); b[0x40] ^= 0x01; bad["code byte changed"] = (bytes(b), "the signature does not match")
    b = bytearray(h); b[L + 4] |= 1; bad["debug flag set after signing"] = (bytes(b), "the signature does not match")
    b = bytearray(h); b[L + 8] += 4; bad["version raised after signing"] = (bytes(b), "the signature does not match")
    other = sign(wrong, imgs["sbhello"], svn, index=0)
    bad["signed with another key"] = (other, "signed with another key")
    b = bytearray(other); b[L + 16:L + 76] = h[L + 16:L + 76]
    bad["another key's signature, trusted key's name on it"] = (bytes(b), "the signature does not match")
    bad["signature cut in half"] = (h[:L + 76 + (len(h) - L - 76) // 2], "the signature does not match")
    bad["no signature block"] = (h[:L], "no signature block, or the wrong length")
    if a.min_svn > 0:
        bad["older version (svn %d < MIN_SVN %d)" % (a.min_svn - 1, a.min_svn)] = (
            sign(key, imgs["sbhello"], a.min_svn - 1, index=5), "older than the minimum security version")
    bad["nothing in DDR2"] = (b"", "no image or a bad header")

    print("good images (the engine)")
    times = []
    for name, blob in good.items():
        rc, out = run(a.hw, ddr_hex(blob, name), 400_000_000)
        cyc = boot_cycles(out)
        check(rc == 0 and cyc is not None and "REFUSED" not in out, "%s boots and passes (%s cycles to verify)" % (name, cyc))
        times.append([name, len(blob) - (len(blob) - struct.unpack_from("<I", blob, 4)[0]), len(blob), cyc])
        if name == "sbhello":
            check("sbhello: lock holds" in out and "BOOT=0x80000001" in out, "sbhello: VERIFIED|LOCKED, no debug, and the lock holds")
            meas = out.split("MEASURE=")[1].split()[0]
            mq = b"".join(struct.pack("<I", int(meas[8 * k:8 * k + 8], 16)) for k in range(8))
            check(mq == q_of(blob), "MEASURE is the signature's message digest Q")
        if name == "sbtest":
            check("all good, all altered copies refused" in out, "sbtest: RFC 8554 test cases verify on the engine, altered copies don't")

    print("refused images")
    for what, (blob, why) in bad.items():
        rc, out = run(a.hw, ddr_hex(blob, "bad"), 3_000_000)
        check(("REFUSED: " + why) in out and "sbhello" not in out and "verified" not in out,
              "%s: refused (%s)" % (what, why))

    print("the UART (empty DDR2)")
    port = 5571
    empty = ddr_hex(b"", "empty")
    p = subprocess.Popen([a.hw, "+ddr_image=" + empty, "+sw=0x8000", "+tcp=%d" % port, "+cycles=40000000"],
                         stdout=subprocess.PIPE, text=True)
    line = p.stdout.readline()
    import serial
    s = serial.serial_for_url("socket://127.0.0.1:%d" % port, timeout=300)
    cut = h[:len(h) - 100]
    r1 = sb_load.send(s, cut)
    r2 = sb_load.send(s, bad["code byte changed"][0])
    r3 = sb_load.send(s, h)
    s.close()
    out, _ = p.communicate(timeout=1200)
    check(r1 == (False, sb_load.REASONS[b"2"]), "a cut-off file: E2 (%s)" % (r1,))
    check(r2 == (False, sb_load.REASONS[b"4"]), "an altered file: E4 (%s)" % (r2,))
    check(r3 == (True, None) and "lock holds" in out and p.returncode == 0, "the good file: K, and it runs")

    print("JTAG")

    def no_debug(j, wait_for):
        check(j.idcode() == 0, "while the ROM checks the image: IDCODE reads 0")
        wait_for("lock holds")
        check(j.idcode() == 0, "after an image without the debug flag: IDCODE reads 0")
        j.dmi(0x10, 1, write=True); j.dmi(0x10, 0x80000001, write=True)
        check(j.dmi(0x11) & 0x200 == 0, "  ... and a halt request does nothing")
    out = jtag_session(a.hw, ddr_hex(h, "jtag1"), 5581, no_debug)
    check("lock holds" in out and "LOCK BROKEN" not in out, "the program ran on undisturbed")

    def with_debug(j, wait_for):
        check(j.idcode() == 0, "while the ROM checks a debug image: IDCODE reads 0")
        wait_for("lock holds")
        check(j.idcode() == 0x1DEB0001, "after it booted: IDCODE 0x1DEB0001")
        j.dmi(0x10, 1, write=True); j.dmi(0x10, 0x80000001, write=True)
        check(j.dmi(0x11) & 0x200 != 0, "  ... and the debugger halts the CPU")
        j.dmi(0x10, 0x00000003, write=True)          # ndmreset: the system reset
        check(j.idcode() == 0, "its system reset closes the gate while the ROM checks again")
        wait_for("lock holds")
        check(j.idcode() == 0x1DEB0001, "  ... and it opens again once the image has passed again")
    out = jtag_session(a.hw, ddr_hex(hello_dbg, "jtag2"), 5582, with_debug)
    check(out.count("sboot: verified") == 2 and "JTAG debug allowed" in out, "two boots, both checked, both allow debug")

    # the sboot_sw model is a production board (SB_DBG_OK=0): the same debug-signed image boots,
    # but the debugger stays shut out (signatures aren't tied to a board)
    def prod_board(j, wait_for):
        wait_for("lock holds")
        check(j.idcode() == 0, "production board (DBG_OK=0), debug-signed image booted: IDCODE reads 0")
        j.dmi(0x10, 1, write=True); j.dmi(0x10, 0x80000001, write=True)
        check(j.dmi(0x11) & 0x200 == 0, "  ... and a halt request does nothing")
    out = jtag_session(a.sw, ddr_hex(hello_dbg, "jtag3"), 5583, prod_board, cycles=120_000_000)
    check("debug flag ignored" in out and "BOOT=0x80000001" in out and "lock holds" in out,
          "  ... it ran, with DBG_EN clear (BOOT=0x80000001)")

    print("boot time: the engine against software SHA-256")
    rows = []
    for name, ilen, blen, cyc_hw in times:
        cyc_sw = None
        if not a.quick:
            rc, out = run(a.sw, ddr_hex(good[name], name), 400_000_000)
            cyc_sw = boot_cycles(out)
            check(rc == 0 and cyc_sw is not None, "%s boots with the software ROM (%s cycles)" % (name, cyc_sw))
        rows.append([name, struct.unpack_from("<I", good[name], 4)[0], blen, cyc_hw, cyc_sw])
    with open(os.path.join(OUT, "boot_times.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["image", "image_bytes", "signed_bytes", "verify_cycles_engine", "verify_cycles_software"])
        w.writerows(rows)
    for r in rows:
        print("  %-12s %7d B  engine %9s cycles (%6.2f ms at 100 MHz)  software %10s cycles%s" %
              (r[0], r[1], r[3], r[3] / 1e5 if r[3] else 0, r[4],
               "  (%.0fx)" % (r[4] / r[3]) if r[3] and r[4] else ""))

    print("SB TEST", "FAIL: " + "; ".join(FAILS) if FAILS else "PASS")
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    main()

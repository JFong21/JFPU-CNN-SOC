"""RTL tests for the microSD controller (sd/rtl/sd_spi.sv) against the card model
(sd/model/sd_card.sv, written from the SD specification).

  python3 -m pytest -q sd/dv/test_sd.py          (make -C sd test)

Simulator: Verilator (--binary --timing). dv/tb/sd_tb.sv runs the controller and the card from a
command file written here and logs what came back; the checks are here: every register, the
card's responses (CRC7 of CSD/CID, the CRC16 of every block, recomputed in Python), the card's
image block by block, and the card's own count of protocol violations (always 0).
SD_VCOV=1 builds with line/toggle coverage (build/cov/*.dat).
"""
import os
import random
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(HERE, "build")
VCOV = os.environ.get("SD_VCOV") == "1"
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
SRCS = [os.path.join(ROOT, "rtl", "sd_pkg.sv"), os.path.join(ROOT, "rtl", "sd_spi.sv"),
        os.path.join(ROOT, "model", "sd_card.sv"), os.path.join(ROOT, "model", "sd_img.c"),
        os.path.join(HERE, "tb", "sd_tb.sv")]

# registers
ID, CTRL, CLKDIV, ARG, CMD, STATUS, RESP0, RESP1, DLEN, TIMEOUT, TOKEN, CRC, BUF = (
    0x000, 0x004, 0x008, 0x00C, 0x010, 0x014, 0x018, 0x01C, 0x020, 0x024, 0x028, 0x02C, 0x800)
R1, R1B, R2, R3 = 0, 1, 2, 3
NONE, RD, WR = 0, 1, 2
BUSY, DONE, ERR = 1 << 0, 1 << 1, 1 << 2
E_RTO, E_DTO, E_DCRC, E_DTOK, E_WCRC, E_WERR, E_BTO, E_R1, E_NOCARD, E_ABORT = (1 << b for b in range(8, 18))
ERRS = 0x3FF << 8
CD, PWR = 1 << 24, 1 << 25


def crc7(data):
    c = 0
    for b in data:
        for i in range(7, -1, -1):
            fb = ((c >> 6) ^ (b >> i)) & 1
            c = (c << 1) & 0x7F
            if fb:
                c ^= 0x09
    return c


def crc16(data):
    c = 0
    for b in data:
        for i in range(7, -1, -1):
            fb = ((c >> 15) ^ (b >> i)) & 1
            c = (c << 1) & 0xFFFF
            if fb:
                c ^= 0x1021
    return c


def build(sdhc=1):
    name = "sd_h%d%s" % (sdhc, "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "Vsd_tb")
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in SRCS):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=Vsd_tb -DVTOP_H=Vsd_tb.h",
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-TIMESCALEMOD", "--top-module", "sd_tb", "--Mdir", obj, "-o", "Vsd_tb",
           "-GSDHC=%d" % sdhc] + SRCS)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


class Cmds:
    def __init__(self):
        self.lines = []

    def w(self, a, d, sel=0xF):
        self.lines.append("W %x %x %x" % (a, d & 0xFFFFFFFF, sel))

    def r(self, a):
        self.lines.append("R %x" % a)

    def poll(self, a, m, v):
        self.lines.append("P %x %x %x" % (a, m, v))

    def wait(self, n):
        self.lines.append("C %d" % n)

    def k(self, idx, arg=0, rt=R1, dt=NONE):
        self.lines.append("K %d %x %d %d" % (idx, arg & 0xFFFFFFFF, rt, dt))

    def acmd41(self, arg=0x40000000, tries=200):
        self.lines.append("A %x %d" % (arg, tries))

    def inj(self, name, v):
        self.lines.append("I %s %d" % (name, v))

    def stats(self):
        self.lines.append("S")

    def image(self, blk):
        self.lines.append("G %d" % blk)

    def power_on(self):
        self.w(CTRL, 1)
        self.wait(110_000)                    # the spec's 1 ms of supply ramp before the clocks
        self.w(CMD, 1 << 10)                  # 80 clocks with CS high
        self.poll(STATUS, DONE, DONE)
        self.w(STATUS, DONE)

    def init(self, hcs=True, fast=True, crc=True):
        """The spec's SPI start-up (4.2 + 7.2.1): CMD0, CMD8, ACMD41 until ready, CMD58, CMD59."""
        self.power_on()
        self.k(0)
        self.k(8, 0x1AA, R3)
        self.acmd41(0x40000000 if hcs else 0)
        self.k(58, 0, R3)
        if crc:
            self.k(59, 1)
        if fast:
            self.w(CLKDIV, 1)

    def fill(self, data):
        for i in range(0, len(data), 4):
            self.w(BUF + i, int.from_bytes(bytes(data[i:i + 4]), "little"))

    def dump(self, n=512):
        for i in range(0, n, 4):
            self.r(BUF + i)

    def write_block(self, addr, data):
        self.fill(data)
        self.k(24, addr, R1, WR)

    def read_block(self, addr):
        self.k(17, addr, R1, RD)
        self.dump()


class Log:
    def __init__(self, path):
        self.k, self.r, self.a, self.s, self.g = [], [], [], [], {}
        for line in open(path):
            p = line.split()
            if p[0] == "K":
                self.k.append(dict(idx=int(p[1]), status=int(p[2], 16), resp0=int(p[3], 16),
                                   resp1=int(p[4], 16), token=int(p[5], 16), crc=int(p[6], 16),
                                   clocks=int(p[7])))
            elif p[0] == "R":
                self.r.append((int(p[1], 16), int(p[2], 16)))
            elif p[0] == "A":
                self.a.append(dict(tries=int(p[1]), r1=int(p[2], 16), status=int(p[3], 16)))
            elif p[0] == "S":
                v = [int(x) for x in p[1:]]
                self.s.append(dict(zip(["n_cmd", "n_rd", "n_wr", "n_wr_crc", "n_cmd_crc", "violations",
                                        "dead", "n_ignored"], v)))
            elif p[0] == "G":
                self.g[int(p[1])] = bytes.fromhex(p[2])

    def blocks(self, start=0):
        """the buffer dumps among the reads, 512 bytes each, in order"""
        data = b"".join(d.to_bytes(4, "little") for a, d in self.r[start:] if a >= BUF)
        return [data[i:i + 512] for i in range(0, len(data), 512)]


def run(name, cmds, sdhc=1, image=None, check_violations=True):
    exe = build(sdhc)
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    for f in os.listdir(out):
        if f != "card.img":
            os.remove(os.path.join(out, f))
    cmds.stats()
    cmds.lines.append("Q")
    cf = os.path.join(out, "cmd.txt")
    open(cf, "w").write("\n".join(cmds.lines) + "\n")
    args = [exe, "+cmd=" + cf, "+out=" + out]
    if image:
        args.append("+sd_image=" + image)
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
    r = subprocess.run(args, cwd=out, capture_output=True, text=True)
    open(os.path.join(out, "sim.txt"), "w").write(r.stdout + r.stderr)
    assert r.returncode == 0, r.stdout[-2000:] + r.stderr[-2000:]
    log = Log(os.path.join(out, "log.txt"))
    if check_violations:
        assert log.s[-1]["violations"] == 0, "the card saw protocol violations:\n" + r.stdout[-3000:]
    return log


def ok(k, r1=0x00):
    assert k["status"] & ERRS == 0, "%s: errors %x" % (k, k["status"] & ERRS)
    assert k["status"] & (DONE | BUSY) == DONE
    assert k["resp0"] & 0xFF == r1, "R1 %02x, wanted %02x" % (k["resp0"] & 0xFF, r1)


def check_init(log, hcs=True):
    k = log.k
    ok(k[0], 0x01)                            # CMD0: idle
    ok(k[1], 0x01)                            # CMD8: R7 echoes 2.7-3.6 V + the pattern
    assert k[1]["resp1"] == 0x000001AA
    assert log.a[0]["r1"] == 0x00 and 1 < log.a[0]["tries"] < 200
    ok(k[2])
    assert k[2]["resp1"] >> 30 == (3 if hcs else 2)     # OCR: powered up, CCS
    assert (k[2]["resp1"] >> 15) & 0x1FF == 0x1FF        # 2.7-3.6 V


def rand_block(rng):
    return bytes(rng.randrange(256) for _ in range(512))


# ---------------------------------------------------------------------------------------------
def test_registers():
    c = Cmds()
    for a in (ID, CTRL, CLKDIV, DLEN, TIMEOUT, STATUS, RESP0, TOKEN):
        c.r(a)
    c.w(CLKDIV, 0x37)
    c.w(ARG, 0x12345678)
    c.w(ARG, 0xAB000000, 0x8)                 # byte lanes
    c.w(DLEN, 16)
    c.w(TIMEOUT, 0xABCDEF)
    c.w(CTRL, 3)
    c.wait(10)
    for a in (CLKDIV, ARG, DLEN, TIMEOUT, CTRL, STATUS):
        c.r(a)
    c.w(DLEN, 0)
    c.r(DLEN)
    c.r(0x030)                                # unused register: 0
    c.w(CTRL, 0)
    c.r(STATUS)
    log = run("regs", c)
    r = [d for _, d in log.r]
    assert r[0] == 0x53445031                 # "SDP1"
    assert r[1] == 0                          # power off at reset
    assert r[2] == 124                        # 100 MHz / 250 = 400 kHz
    assert r[3] == 512
    assert r[4] == 100_000_000 // 2048        # ~0.5 s
    assert r[5] & (BUSY | DONE | ERR | PWR) == 0 and r[5] & CD
    assert r[6] == 0xFFFF and r[7] == 0xFF
    assert r[8:14] == [0x37, 0xAB345678, 16, 0xABCDEF, 3, CD | PWR]
    assert r[14] == 512 and r[15] == 0
    assert r[16] & PWR == 0


def test_init_sdhc():
    c = Cmds()
    c.init()
    c.w(DLEN, 16)
    c.k(9, 0, R1, RD)                         # CSD
    c.dump(16)
    c.k(10, 0, R1, RD)                        # CID
    c.dump(16)
    c.k(13, 0, R2)
    log = run("init_sdhc", c)
    check_init(log)
    csd_k, cid_k = log.k[4], log.k[5]
    ok(csd_k)
    ok(cid_k)
    d = b"".join(x.to_bytes(4, "little") for a, x in log.r if a >= BUF)
    csd, cid = d[:16], d[16:32]
    for reg, k in ((csd, csd_k), (cid, cid_k)):
        assert reg[15] == (crc7(reg[:15]) << 1) | 1, "register CRC7"
        assert k["crc"] >> 16 == k["crc"] & 0xFFFF == crc16(reg)
    assert csd[0] >> 6 == 1                   # CSD 2.0
    c_size = ((csd[7] & 0x3F) << 16) | (csd[8] << 8) | csd[9]
    assert (c_size + 1) * 1024 == 2048        # 1 MB: the model's default
    assert cid[1:3] == b"JF" and cid[3:8] == b"SIMSD"
    ok(log.k[6])
    assert log.k[6]["resp0"] >> 8 == 0        # R2: no errors


def test_init_sdsc():
    """a standard-capacity card: byte addresses, CMD16, CSD 1.0"""
    rng = random.Random(7)
    blk = rand_block(rng)
    c = Cmds()
    c.init()
    c.k(16, 512)
    c.k(16, 1024)                             # only 512 on this card: parameter error
    c.w(DLEN, 16)
    c.k(9, 0, R1, RD)
    c.dump(16)
    c.w(DLEN, 512)
    c.write_block(3 * 512, blk)
    c.read_block(3 * 512)
    c.k(17, 3 * 512 + 4, R1, RD)              # not on a block boundary: address error
    c.image(3)
    log = run("init_sdsc", c, sdhc=0)
    check_init(log, hcs=False)
    ok(log.k[4])
    ok(log.k[5], 0x40)
    assert log.k[5]["status"] & ERRS == 0     # no data command: the R1 is for software
    csd = b"".join(x.to_bytes(4, "little") for a, x in log.r[:4])
    assert csd[0] >> 6 == 0                   # CSD 1.0
    c_size = ((csd[6] & 3) << 10) | (csd[7] << 2) | (csd[8] >> 6)
    mult = ((csd[9] & 3) << 1) | (csd[10] >> 7)
    assert (c_size + 1) << (mult + 2) == 2048
    ok(log.k[7])
    ok(log.k[8])
    assert log.blocks(4)[0] == blk and log.g[3] == blk
    k = log.k[9]
    assert k["resp0"] & 0xFF == 0x20 and k["status"] & E_R1


def test_hcs_missing():
    """an SDHC card never leaves idle if the host doesn't say it handles high capacity"""
    c = Cmds()
    c.power_on()
    c.k(0)
    c.k(8, 0x1AA, R3)
    c.acmd41(0, tries=12)
    c.k(17, 0, R1, RD)                        # still idle: illegal in the idle state
    log = run("hcs_missing", c)
    assert log.a[0]["tries"] == 12 and log.a[0]["r1"] == 0x01
    k = log.k[2]
    assert k["resp0"] & 0xFF == 0x05 and k["status"] & E_R1


def test_command_before_clocks():
    """CMD0 without the 74 power-up clocks: the card ignores it (and calls it a violation)"""
    c = Cmds()
    c.w(CTRL, 1)
    c.wait(110_000)
    c.k(0)
    c.w(CMD, 1 << 10)
    c.poll(STATUS, DONE, DONE)
    c.k(0)
    log = run("before_clocks", c, check_violations=False)
    assert log.k[0]["status"] & E_RTO
    ok(log.k[1], 0x01)
    assert log.s[-1]["violations"] == 1


def test_rw_random():
    rng = random.Random(1)
    blocks = {}
    c = Cmds()
    c.init()
    for _ in range(12):
        b = rng.randrange(2048)
        blocks[b] = rand_block(rng)
        c.write_block(b, blocks[b])
    order = list(blocks)
    rng.shuffle(order)
    for b in order:
        c.read_block(b)
    for b in blocks:
        c.image(b)
    c.k(17, 2047, R1, RD)                     # the last block
    c.k(17, 2048, R1, RD)                     # past the end: parameter error, no data
    c.k(24, 2048, R1, WR)
    log = run("rw_random", c)
    check_init(log)
    ks = log.k[4:]
    for k in ks[:12]:
        ok(k)
        assert k["token"] == 0x05             # data response: accepted
    got = log.blocks()
    for i, b in enumerate(order):
        k = ks[12 + i]
        ok(k)
        assert got[i] == blocks[b], "block %d read back wrong" % b
        assert k["crc"] >> 16 == k["crc"] & 0xFFFF == crc16(blocks[b])
    for b in blocks:
        assert log.g[b] == blocks[b]
    ok(ks[24])
    for k in ks[25:27]:
        assert k["resp0"] & 0xFF == 0x40 and k["status"] & E_R1
    assert log.s[-1]["n_wr"] == 12 and log.s[-1]["n_rd"] == 13
    # 25 MHz: a block on the wire is 4,096 bits x 4 clocks
    rd = [k["clocks"] for k in ks[12:24]]
    assert all(16_384 < x < 18_500 for x in rd), rd


def test_read_crc_error():
    rng = random.Random(2)
    blk = rand_block(rng)
    c = Cmds()
    c.init()
    c.write_block(9, blk)
    c.inj("rd_crc", 1)
    c.read_block(9)
    c.read_block(9)                           # the retry
    log = run("read_crc", c)
    k1, k2 = log.k[5], log.k[6]
    assert k1["status"] & ERRS == E_DCRC and k1["status"] & ERR
    assert k1["crc"] >> 16 != k1["crc"] & 0xFFFF
    assert k1["crc"] >> 16 == crc16(blk)
    ok(k2)
    assert log.blocks()[1] == blk


def test_read_error_token():
    c = Cmds()
    c.init()
    c.inj("rd_err", 1)
    c.k(17, 4, R1, RD)
    c.k(13, 0, R2)
    c.k(13, 0, R2)                            # R2's error bits clear once read
    c.k(17, 4, R1, RD)
    log = run("read_err_tok", c)
    k = log.k[4]
    assert k["status"] & ERRS == E_DTOK and k["token"] == 0x04
    assert log.k[5]["resp0"] >> 8 == 0x10     # card ECC failed
    assert log.k[6]["resp0"] >> 8 == 0x00
    ok(log.k[7])


def test_read_no_token():
    c = Cmds()
    c.init()
    c.w(TIMEOUT, 20)                          # 20 x 1024 clocks
    c.inj("rd_notok", 1)
    c.k(17, 4, R1, RD)
    c.k(17, 4, R1, RD)
    log = run("read_no_tok", c)
    k = log.k[4]
    assert k["status"] & ERRS == E_DTO
    assert 20 * 1024 <= k["clocks"] < 20 * 1024 + 2000
    ok(log.k[5])


def test_no_response():
    c = Cmds()
    c.init()
    c.inj("noresp", 2)
    c.k(13, 0, R2)
    c.k(17, 0, R1, RD)
    c.k(13, 0, R2)
    log = run("no_resp", c)
    for k in log.k[4:6]:
        assert k["status"] & ERRS == E_RTO and k["resp0"] & 0xFF == 0xFF
        assert k["clocks"] < 30 * 32          # 16 bytes + framing at 25 MHz
    ok(log.k[6])


def test_command_crc_error():
    c = Cmds()
    c.init()
    c.inj("cmd_flip", 1)
    c.k(13, 0, R2)                            # CRCs on (CMD59): the card refuses it
    c.k(13, 0, R2)
    c.k(59, 0)                                # CRCs off
    c.inj("cmd_flip", 1)
    c.k(16, 512)                              # now the noise gets through (SDHC ignores CMD16)
    log = run("cmd_crc", c)
    assert log.k[4]["resp0"] & 0xFF == 0x08   # R1 com CRC error
    ok(log.k[5])
    ok(log.k[6])
    ok(log.k[7])
    assert log.s[-1]["n_cmd_crc"] == 1


def test_illegal_command():
    c = Cmds()
    c.init()
    c.k(2)                                    # ALL_SEND_CID: SD mode only
    c.k(5)
    c.k(55)
    c.k(13, 0, R1)                            # ACMD13 isn't modelled: illegal
    c.k(13, 0, R2)
    log = run("illegal", c)
    assert log.k[4]["resp0"] & 0xFF == 0x04
    assert log.k[5]["resp0"] & 0xFF == 0x04
    ok(log.k[6])
    assert log.k[7]["resp0"] & 0xFF == 0x04
    ok(log.k[8])


def test_write_crc_error():
    rng = random.Random(3)
    old, new = rand_block(rng), rand_block(rng)
    c = Cmds()
    c.init()
    c.write_block(5, old)
    c.inj("wr_flip", 1)
    c.write_block(5, new)                     # noise on the line: the card refuses it
    c.image(5)
    c.write_block(5, new)
    c.image(5)
    c.k(59, 0)                                # CRCs off: the same noise now lands in the card
    c.inj("wr_flip", 1)
    c.write_block(6, new)
    c.image(6)
    log = run("write_crc", c)
    ok(log.k[4])
    k = log.k[5]
    assert k["status"] & ERRS == E_WCRC and k["token"] == 0x0B
    assert log.g[5] == new                    # (the last G for block 5 wins: check the order)
    ok(log.k[6])
    ok(log.k[8])
    assert log.g[6] != new and sum(a != b for a, b in zip(log.g[6], new)) == 1
    assert log.s[-1]["n_wr_crc"] == 1


def test_write_crc_error_keeps_old():
    rng = random.Random(4)
    old, new = rand_block(rng), rand_block(rng)
    c = Cmds()
    c.init()
    c.write_block(5, old)
    c.inj("wr_flip", 1)
    c.write_block(5, new)
    c.image(5)
    log = run("write_crc_old", c)
    assert log.k[5]["status"] & E_WCRC
    assert log.g[5] == old


def test_write_error():
    rng = random.Random(5)
    c = Cmds()
    c.init()
    c.inj("wr_err", 1)
    c.write_block(7, rand_block(rng))
    c.k(13, 0, R2)
    c.image(7)
    log = run("write_err", c)
    k = log.k[4]
    assert k["status"] & ERRS == E_WERR and k["token"] == 0x0D
    assert log.k[5]["resp0"] >> 8 == 0x04     # R2: error
    assert log.g[7] == bytes(512)


def test_busy():
    """write busy: the controller waits it out; past TIMEOUT it gives up with E_BTO"""
    rng = random.Random(6)
    c = Cmds()
    c.init()
    c.inj("busy_us", 300)
    c.write_block(1, rand_block(rng))         # 300 us busy < 0.5 s timeout: fine
    c.w(TIMEOUT, 50)                          # ~512 us
    c.inj("busy_us", 2000)
    c.write_block(2, rand_block(rng))
    c.wait(200_000)                           # let the card finish before the next command
    c.k(13, 0, R2)
    c.k(38 + 0, 0, R1B)                       # ERASE without a range: an R1b command, illegal here
    log = run("busy", c)
    ok(log.k[4])
    assert 30_000 + 16_384 < log.k[4]["clocks"] < 30_000 + 20_000
    k = log.k[5]
    assert k["status"] & ERRS == E_BTO
    assert 50 * 1024 <= k["clocks"] < 50 * 1024 + 40_000
    ok(log.k[6])
    assert log.k[7]["resp0"] & 0xFF == 0x04


def test_abort():
    rng = random.Random(8)
    blk = rand_block(rng)
    c = Cmds()
    c.init()
    c.write_block(3, blk)
    c.w(CMD, 17 | (RD << 8))                  # start a read ...
    c.w(ARG, 0)
    c.wait(3000)
    c.w(CTRL, 1 | 4)                          # ... and stop it in the middle
    c.r(STATUS)                               # still busy: the byte on the wire finishes first
    c.poll(STATUS, DONE, DONE)
    c.r(STATUS)
    c.w(STATUS, DONE)
    c.read_block(3)
    log = run("abort", c)
    assert log.r[0][1] & BUSY
    st = log.r[1][1]
    assert st & ERRS == E_ABORT and st & (DONE | BUSY) == DONE
    ok(log.k[5])
    assert log.blocks(2)[0] == blk


def test_power_cycle():
    """power off forgets the card's state but not its data; pins go low while off"""
    rng = random.Random(9)
    blk = rand_block(rng)
    c = Cmds()
    c.init()
    c.write_block(11, blk)
    c.w(CTRL, 0)                              # off
    c.r(STATUS)
    c.k(17, 11, R1, RD)                       # no power: refused at once
    c.wait(1000)
    c.w(CLKDIV, 124)
    c.init()                                  # the whole start-up again
    c.read_block(11)
    log = run("power_cycle", c)
    assert log.r[0][1] & PWR == 0
    assert log.k[5]["status"] & ERRS == E_NOCARD
    check_init(Log_slice(log, 6))
    ok(log.k[10])
    assert log.blocks(1)[0] == blk


class Log_slice:
    def __init__(self, log, k0):
        self.k = log.k[k0:]
        self.a = log.a[1:]


def test_no_card():
    c = Cmds()
    c.inj("present", 0)
    c.w(CTRL, 1)
    c.wait(10)
    c.r(STATUS)
    c.k(0)
    c.inj("present", 1)
    c.wait(10)
    c.r(STATUS)
    log = run("no_card", c)
    assert log.r[0][1] & CD == 0
    assert log.k[0]["status"] & ERRS == E_NOCARD
    assert log.r[1][1] & CD


def test_interrupt():
    """irq = IE && DONE (sd_tb checks it every clock); DONE clears by writing 1"""
    c = Cmds()
    c.w(CTRL, 3)
    c.wait(110_000)
    c.w(CMD, 1 << 10)
    c.poll(STATUS, DONE, DONE)
    c.r(STATUS)
    c.w(STATUS, DONE)
    c.r(STATUS)
    c.w(CMD, 0)                               # CMD0 ...
    c.w(CMD, 13)                              # ... a second CMD write while busy is ignored
    c.poll(STATUS, DONE, DONE)
    c.r(RESP0)
    c.w(CTRL, 1)                              # IE off: irq low, DONE stays
    c.r(STATUS)
    log = run("irq", c)
    assert log.r[0][1] & DONE and log.r[1][1] & DONE == 0
    assert log.r[2][1] & 0xFF == 0x01         # CMD0's R1: the second write didn't take
    assert log.r[3][1] & DONE


def test_clock_divider():
    """CLKDIV sets SCK; 0 counts as 1 (25 MHz). The card checks both limits"""
    rng = random.Random(10)
    blk = rand_block(rng)
    c = Cmds()
    c.init(fast=False)
    c.w(CLKDIV, 0)
    c.write_block(1, blk)
    c.w(CLKDIV, 3)
    c.read_block(1)
    log = run("clkdiv", c)
    k1, k2 = log.k[4], log.k[5]
    ok(k1)
    ok(k2)
    assert 16_384 < k1["clocks"] < 40_000 + 18_500
    assert 32_768 < k2["clocks"] < 37_000     # 12.5 MHz
    assert log.blocks()[0] == blk


def test_power_cut():
    """the card dies while programming its 3rd write: writes 1-2 are on it, 3 is not"""
    rng = random.Random(11)
    blks = [rand_block(rng) for _ in range(4)]
    c = Cmds()
    c.inj("cut", 3)
    c.inj("cut_stop", 0)
    c.init()
    for i, b in enumerate(blks):
        c.write_block(20 + i, b)
    for i in range(4):
        c.image(20 + i)
    log = run("power_cut", c)
    ok(log.k[4])
    ok(log.k[5])
    assert log.k[6]["status"] & ERRS          # no busy end (dead card: MISO floats high, though)
    assert log.k[7]["status"] & E_RTO
    assert log.g[20] == blks[0] and log.g[21] == blks[1]
    assert log.g[22] == bytes(512) and log.g[23] == bytes(512)
    assert log.s[-1]["dead"] == 1


def test_image_file():
    """the card's image survives the simulation: a second run reads what the first wrote"""
    rng = random.Random(12)
    blk = rand_block(rng)
    out = os.path.join(BUILD, "image_file")
    os.makedirs(out, exist_ok=True)
    img = os.path.join(out, "card.img")
    seed = bytes(rng.randrange(256) for _ in range(4096))
    open(img, "wb").write(seed)
    c = Cmds()
    c.init()
    c.read_block(2)
    c.write_block(5, blk)
    log = run("image_file", c, image=img)
    assert log.blocks()[0] == seed[1024:1536]
    data = open(img, "rb").read()
    assert data[5 * 512:6 * 512] == blk and data[:4096] == seed[:2560] + blk + seed[3072:4096]
    c = Cmds()
    c.init()
    c.read_block(5)
    log = run("image_file", c, image=img)
    assert log.blocks()[0] == blk


def test_byte_lanes_and_values():
    """registers take only their byte lanes; every bit of each register and response moves"""
    c = Cmds()
    c.w(CTRL, 3, 0x2)                         # CTRL is in lane 0: nothing happens
    c.w(CLKDIV, 0x55, 0x2)
    c.w(DLEN, 0x10, 0x1)                      # DLEN needs lanes 0 and 1
    c.w(TIMEOUT, 0xFFFFFFFF, 0x8)             # TIMEOUT is 24 bits: lane 3 is nothing
    c.w(STATUS, 2, 0x2)
    c.w(0x600, 0xFFFFFFFF)                    # an unmapped word
    for a in (CTRL, CLKDIV, DLEN, TIMEOUT, 0x600):
        c.r(a)
    for v in (0x1FF, 0x0, 0x155, 0xAA):
        c.w(DLEN, v)
        c.r(DLEN)
    c.w(TIMEOUT, 0xFFFFFF)
    c.r(TIMEOUT)
    c.w(TIMEOUT, 100_000_000 // 2048)
    c.w(CLKDIV, 0xFF)                         # the slowest SCK: 196 kHz
    c.w(CTRL, 1)
    c.wait(110_000)
    c.w(CMD, 1 << 10)
    c.poll(STATUS, DONE, DONE)
    c.w(STATUS, DONE)
    c.w(CLKDIV, 124)
    c.k(0)
    c.k(8, 0x1AA, R3)
    c.acmd41()
    c.k(58, 0, R3)
    c.w(CLKDIV, 1)
    for arg in (0xFFFFFFFF, 0x00000000, 0xA5A5A5A5, 0x5A5A5A5A):
        c.k(13, arg, R2)                      # SEND_STATUS ignores its argument
    c.k(8, 0x2AA, R3)                         # a voltage the card doesn't take: echoed as 0
    c.k(55, 0, R3)                            # R1 + whatever follows: 4 bytes of 0xFF
    c.k(8, 0x1AA, R3)                         # ACMD8 doesn't exist: illegal command
    c.k(17, 5000, R1, RD)                     # past the end: R1 = out of range, no data phase
    log = run("lanes", c)
    r = [d for _, d in log.r]
    assert r[:5] == [0, 124, 512, 100_000_000 // 2048, 0]
    assert r[5:9] == [0x1FF, 512, 0x155, 0xAA]
    assert r[9] == 0xFFFFFF
    for k in log.k[3:7]:
        ok(k)
    assert log.k[7]["resp1"] == 0x000000AA
    assert log.k[8]["resp1"] == 0xFFFFFFFF
    assert log.k[9]["resp0"] & 0xFF == 0x04
    assert log.k[10]["status"] & ERRS == E_R1 and log.k[10]["resp0"] & 0xFF == 0x40

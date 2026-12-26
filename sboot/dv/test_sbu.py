"""RTL tests for the secure boot unit (sboot/rtl/sbu.sv, sha256_core.sv).

  python3 -m pytest -q sboot/dv/test_sbu.py        (make -C sboot test)

Simulator: Verilator (--binary --timing). dv/tb/sbu_tb.sv runs a bus script written here and logs
what it read; the checks are here, against Python's hashlib and sboot/host/hsslms.py:
  - SHA-256: FIPS 180-4's examples (empty, "abc", the 448- and 896-bit messages, a million 'a') and
    128 of NIST's ACVP SHA2-256 vectors (sboot/vectors/acvp_sha256.txt), through both M windows,
    with the next block written while the last one is compressed
  - the chain mode against hsslms.chain() for random I, q, i, j, tmp and lengths 0..255
  - MBUSY: writes to M, CHAIN_N and CTRL are ignored while M is in use
  - the lock: BOOT/SVN/MEASURE write until LOCKED and never after (until reset), DBG_EN needs
    VERIFIED, dbg_en = LOCKED && VERIFIED && DBG_EN, partial-word writes ignored, KEYHASH/MIN_SVN
SBU_VCOV=1 builds with line/toggle coverage (build/cov/*.dat).
"""
import hashlib
import os
import random
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(HERE, "build")
VCOV = os.environ.get("SBU_VCOV") == "1"
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
SRCS = [os.path.join(ROOT, "rtl", "sha256_core.sv"), os.path.join(ROOT, "rtl", "sbu.sv"),
        os.path.join(HERE, "tb", "sbu_tb.sv")]
sys.path.insert(0, os.path.join(ROOT, "host"))
import hsslms  # noqa: E402

ID, CTRL, STATUS, CHAIN_N, M_BE, M_LE, H_BE, H_LE = 0x000, 0x004, 0x008, 0x00C, 0x040, 0x080, 0x0C0, 0x0E0
KEYHASH, MIN_SVN, CONFIG, BOOT, SVN, MEASURE = 0x100, 0x120, 0x124, 0x140, 0x144, 0x160
INIT, START, CHAIN = 1, 2, 4
BUSY, MBUSY = 1, 2
VERIFIED, DBG_EN, LOCKED = 1, 2, 1 << 31
TB_KEYHASH = bytes(range(32))
TB_MIN_SVN = 3


def build(dbg_ok=1):
    name = "sbu" + ("_cov" if VCOV else "") + ("" if dbg_ok else "_nodbg")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "Vsbu_tb")
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in SRCS):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=Vsbu_tb -DVTOP_H=Vsbu_tb.h",
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "--top-module", "sbu_tb", "-GDBG_OK=%d" % dbg_ok, "--Mdir", obj, "-o", "Vsbu_tb"] + SRCS)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


class Script:
    def __init__(self):
        self.lines = []

    def w(self, a, d):
        self.lines.append("w %x %x" % (a, d & 0xFFFFFFFF))

    def s(self, a, d, sel):
        self.lines.append("s %x %x %x" % (a, d & 0xFFFFFFFF, sel))

    def r(self, a):
        self.lines.append("r %x" % a)

    def p(self, a, mask, val):
        self.lines.append("p %x %x %x" % (a, mask, val))

    def d(self):
        self.lines.append("d")

    def idle(self, n):
        self.lines.append("i %x" % n)

    def reset(self):
        self.lines.append("x")

    def run(self, tag, dbg_ok=1):
        exe = build(dbg_ok)
        os.makedirs(BUILD, exist_ok=True)
        sc = os.path.join(BUILD, tag + ".script")
        lg = os.path.join(BUILD, tag + ".log")
        open(sc, "w").write("\n".join(self.lines) + "\n")
        env = dict(os.environ)
        if VCOV:
            os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
            env["VERILATOR_COV_FILE"] = os.path.join(BUILD, "cov", tag + ".dat")
        subprocess.run([exe, "+script=" + sc, "+log=" + lg], check=True, stdout=subprocess.DEVNULL, env=env)
        out = []
        for line in open(lg):
            f = line.split()
            out.append(int(f[2], 16) if f[0] == "r" else int(f[1]))
        return out


def pad(msg):
    L = len(msg) * 8
    msg = msg + b"\x80" + b"\0" * ((55 - len(msg)) % 64) + struct.pack(">Q", L)
    assert len(msg) % 64 == 0
    return msg


def hash_msg(s, msg, le):
    """Queue the commands hashing msg: block k+1 is written while block k compresses."""
    p = pad(msg)
    for k in range(0, len(p), 64):
        s.p(STATUS, MBUSY, 0)
        for i in range(16):
            w = p[k + 4 * i:k + 4 * i + 4]
            if le:
                s.w(M_LE + 4 * i, struct.unpack("<I", w)[0])
            else:
                s.w(M_BE + 4 * i, struct.unpack(">I", w)[0])
        s.w(CTRL, START | (INIT if k == 0 else 0))
    s.p(STATUS, BUSY, 0)
    for i in range(8):
        s.r((H_LE if le else H_BE) + 4 * i)


def digest_of(vals, le):
    return b"".join(struct.pack("<I" if le else ">I", v) for v in vals)


def results(out):
    return [v for v in out]


def fips_msgs():
    return [b"", b"abc", b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq",
            b"abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu",
            b"a" * 1000000]


def acvp_msgs():
    out = []
    for line in open(os.path.join(ROOT, "vectors", "acvp_sha256.txt")):
        if line.startswith("#"):
            continue
        n, msg, md = line.split()
        out.append((bytes.fromhex(msg) if msg != "-" else b"", bytes.fromhex(md)))
        assert len(out[-1][0]) * 8 == int(n)
    return out


def test_sha_fips_examples():
    msgs = fips_msgs()
    known = ["e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
             "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
             "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1",
             "cf5b16a778af8380036ce59e7b0492370b249b11e8f07a51afac45037afee9d1",
             "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0"]
    s = Script()
    for i, m in enumerate(msgs):
        hash_msg(s, m, le=(i % 2 == 1))
    out = s.run("fips")
    vals = [v for v in out]
    k = 0
    for i, m in enumerate(msgs):
        n_blocks = len(pad(m)) // 64
        k += n_blocks          # the MBUSY polls
        k += 1                 # the BUSY poll
        d = digest_of(vals[k:k + 8], le=(i % 2 == 1))
        k += 8
        assert d.hex() == known[i] == hashlib.sha256(m).hexdigest(), i


def test_sha_acvp():
    vecs = acvp_msgs()
    s = Script()
    for i, (m, _) in enumerate(vecs):
        hash_msg(s, m, le=(i % 2 == 0))
    out = s.run("acvp")
    k = 0
    for i, (m, md) in enumerate(vecs):
        k += len(pad(m)) // 64 + 1
        assert digest_of(out[k:k + 8], le=(i % 2 == 0)) == md, i
        k += 8
    assert len(vecs) == 128


def test_block_rate():
    """One block takes 65 cycles in the engine, plus a cycle for the request to leave the queue:
    polled from the CTRL write's ack, BUSY drops after 66-70 cycles (polls are 2 cycles apart)."""
    s = Script()
    s.w(CTRL, INIT | START)
    s.p(STATUS, BUSY, 0)
    s.w(CTRL, START)
    s.r(STATUS)
    s.p(STATUS, BUSY, 0)
    out = s.run("rate")
    assert 64 <= out[0] <= 70, out[0]
    assert out[1] & BUSY
    assert 62 <= out[2] <= 68, out[2]


def chain_cmds(s, I, q, i, j, tmp, n, le_tmp=False):
    blk = I + struct.pack(">IH", q, i) + bytes([j]) + tmp + b"\0" * 9
    s.p(STATUS, MBUSY, 0)
    for k in range(14):
        s.w(M_BE + 4 * k, struct.unpack(">I", blk[4 * k:4 * k + 4])[0])
    s.w(CHAIN_N, n)
    s.w(CTRL, CHAIN)
    s.p(STATUS, BUSY, 0)
    for k in range(8):
        s.r(H_LE + 4 * k)


def test_chain_mode():
    ots = hsslms.LMOTS[4]
    rnd = random.Random(49)
    cases = [(0, 0), (0, 1), (254, 1), (0, 255), (100, 30), (255, 0), (200, 55)]
    cases += [(rnd.randrange(256), None) for _ in range(12)]
    s, exp = Script(), []
    for j, n in cases:
        if n is None:
            n = rnd.randrange(0, 256 - j)
        I = rnd.randbytes(16)
        q, i = rnd.randrange(1 << 32), rnd.randrange(1 << 16)
        tmp = rnd.randbytes(32)
        chain_cmds(s, I, q, i, j, tmp, n)
        exp.append((n, hsslms.chain(ots, I, q, i, tmp, j, j + n)))
    out = s.run("chain")
    k = 0
    prev = None
    for n, want in exp:
        k += 2                      # MBUSY poll, BUSY poll
        got = digest_of(out[k:k + 8], le=True)
        k += 8
        if n == 0:
            assert got == prev or prev is None   # no steps: H is left as it was
        else:
            assert got == want
        prev = got


def test_chain_rate():
    s = Script()
    chain_cmds(s, b"\1" * 16, 1, 2, 0, b"\3" * 32, 200)
    out = s.run("chain_rate")
    # 200 steps of 65 cycles, plus a cycle each to start the next
    assert 200 * 65 <= out[1] <= 200 * 67 + 10, out[1]


def test_mbusy_ignores_writes():
    """While a request waits or a chain runs, M, CHAIN_N and CTRL can't be changed."""
    ots = hsslms.LMOTS[4]
    I, tmp = bytes(range(16)), bytes(range(32, 64))
    s = Script()
    blk = I + struct.pack(">IH", 7, 9) + bytes([10]) + tmp + b"\0" * 9
    for k in range(14):
        s.w(M_BE + 4 * k, struct.unpack(">I", blk[4 * k:4 * k + 4])[0])
    s.w(CHAIN_N, 20)
    s.w(CTRL, CHAIN)
    # all of these land while the chain runs
    s.r(STATUS)
    for k in range(16):
        s.w(M_BE + 4 * k, 0xFFFFFFFF)
        s.w(M_LE + 4 * k, 0x12345678)
    s.w(CHAIN_N, 99)
    s.w(CTRL, INIT | START)
    s.r(CHAIN_N)
    s.r(M_BE)
    s.p(STATUS, BUSY | MBUSY, 0)
    for k in range(8):
        s.r(H_LE + 4 * k)
    # a START waiting behind a running block holds M too
    s.w(CTRL, INIT | START)
    s.w(CTRL, START)               # queued: the engine is busy
    s.r(STATUS)
    s.w(M_BE, 0xABCDEF01)          # ignored: the queued block hasn't started
    s.p(STATUS, MBUSY, 0)
    s.r(M_BE)
    s.w(M_BE, 0xABCDEF01)          # taken: M is free once the queued block has begun
    s.r(M_BE)
    s.p(STATUS, BUSY, 0)
    out = s.run("mbusy")
    assert out[0] & MBUSY and out[0] & BUSY
    assert out[1] == 20
    assert out[2] == struct.unpack(">I", I[:4])[0]
    assert digest_of(out[4:12], le=True) == hsslms.chain(ots, I, 7, 9, tmp, 10, 30)
    assert out[12] & MBUSY
    assert out[14] == struct.unpack(">I", I[:4])[0]
    assert out[15] == 0xABCDEF01


def test_windows_and_ids():
    s = Script()
    s.r(ID)
    s.w(M_BE + 8, 0x11223344)
    s.r(M_BE + 8)
    s.r(M_LE + 8)
    s.w(M_LE + 12, 0x11223344)
    s.r(M_BE + 12)
    for k in range(8):
        s.r(KEYHASH + 4 * k)
    s.r(MIN_SVN)
    s.r(0xFFC)                     # unmapped: 0
    s.w(KEYHASH, 0)                # read only
    s.r(KEYHASH)
    out = s.run("ids")
    assert out[0] == 0x53423031
    assert out[1] == 0x11223344 and out[2] == 0x44332211 and out[3] == 0x44332211
    assert digest_of(out[4:12], le=True) == TB_KEYHASH
    assert out[12] == TB_MIN_SVN and out[13] == 0 and out[14] == struct.unpack("<I", TB_KEYHASH[:4])[0]


def test_production_board_keeps_jtag_shut():
    """DBG_OK = 0: a debug-signed image's DBG_EN never takes, so dbg_en stays 0 (signatures aren't
    tied to one board, so a production board must not trust the image's debug flag)."""
    s = Script()
    s.r(CONFIG)
    s.w(BOOT, VERIFIED | DBG_EN)
    s.r(BOOT); s.d()
    s.w(BOOT, VERIFIED | DBG_EN | LOCKED)
    s.r(BOOT); s.d()
    out = s.run("nodbg", dbg_ok=0)
    assert out == [0, VERIFIED, 0, LOCKED | VERIFIED, 0]
    s = Script()
    s.r(CONFIG)
    assert s.run("dbgok") == [1]


def test_lock():
    meas = bytes(range(100, 132))
    s = Script()
    s.r(BOOT); s.d()
    s.w(BOOT, DBG_EN)              # DBG_EN without VERIFIED: not taken
    s.r(BOOT); s.d()
    s.w(BOOT, VERIFIED | DBG_EN)   # not locked yet: no debug
    s.r(BOOT); s.d()
    s.w(SVN, 5)
    for k in range(8):
        s.w(MEASURE + 4 * k, struct.unpack("<I", meas[4 * k:4 * k + 4])[0])
    s.s(BOOT, VERIFIED | DBG_EN | LOCKED, 0x8)   # partial word: ignored
    s.r(BOOT)
    s.w(BOOT, VERIFIED | DBG_EN | LOCKED)
    s.r(BOOT); s.d()
    # locked: nothing changes
    s.w(BOOT, 0)
    s.w(SVN, 1)
    s.w(MEASURE, 0)
    s.r(BOOT); s.r(SVN); s.d()
    for k in range(8):
        s.r(MEASURE + 4 * k)
    # hashing still works when locked
    hash_msg(s, b"abc", le=False)
    # reset unlocks; an unverified lock keeps debug off
    s.reset()
    s.r(BOOT); s.r(SVN); s.r(MEASURE); s.d()
    s.w(BOOT, LOCKED)
    s.w(BOOT, VERIFIED | DBG_EN | LOCKED)
    s.r(BOOT); s.d()
    out = s.run("lock")
    assert out[0:2] == [0, 0]
    assert out[2:4] == [0, 0]
    assert out[4:6] == [VERIFIED | DBG_EN, 0]
    assert out[6] == VERIFIED | DBG_EN
    assert out[7:9] == [LOCKED | VERIFIED | DBG_EN, 1]
    assert out[9:12] == [LOCKED | VERIFIED | DBG_EN, 5, 1]
    assert digest_of(out[12:20], le=True) == meas
    k = 20 + 2
    assert digest_of(out[k:k + 8], le=False) == hashlib.sha256(b"abc").digest()
    k += 8
    assert out[k:k + 4] == [0, 0, 0, 0]
    assert out[k + 4:k + 6] == [LOCKED, 0]

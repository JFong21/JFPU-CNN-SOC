"""Tests for the acoustic modem: the model on its own, then the RTL bit exact against it.

  python3 -m pytest -q dv/test_modem.py          (make -C modem test)

Simulator: Verilator (--binary --timing). Stimulus and logs are in dv/tb/*.sv; the checks are
here. Every RTL test compares integers with model/ammodel.py: the transmitter's samples and
its audio pin, and in the receiver the preamble detection, every symbol's block shift and soft
scale, every soft value written, the header and the message bytes.
"""
import os
import subprocess
import sys

import numpy as np
import pytest
from scipy import signal

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(ROOT, "model"))
import ammodel as M        # noqa: E402
import channel as C        # noqa: E402
SP = M.SP

BUILD = os.path.join(HERE, "build")
MEM = os.path.join(ROOT, "mem")
SPMEM = os.path.join(REPO, "spectro", "mem")
BFMEM = os.path.join(REPO, "beamformer", "mem")
RTL = [os.path.join(ROOT, l.strip()) for l in open(os.path.join(ROOT, "rtl", "am.f")) if l.strip()]
VFLAGS = ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint", "-Wno-style",
          "+define+BF_NMIC_OVERRIDE=2", "-I" + os.path.join(ROOT, "rtl"),
          "-I" + os.path.join(REPO, "beamformer", "rtl"), "-I" + os.path.join(REPO, "spectro", "rtl")]
PARAMS = ['-GMEM="%s"' % MEM, '-GSPMEM="%s"' % SPMEM]

# AM_VCOV=1: build with Verilator line/branch/toggle coverage; every run writes
# build/cov/<name>.dat (make -C modem cov merges them against dv/coverage_waivers.txt)
VCOV = os.environ.get("AM_VCOV") == "1"
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")

MSG = b"Hello from the Nexys A7!"


def _build(name, top, srcs, params):
    obj = os.path.join(BUILD, "obj_" + name + ("_cov" if VCOV else ""))
    exe = os.path.join(obj, "V" + top)
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    os.makedirs(obj, exist_ok=True)       # Verilator makes --Mdir but not its parents
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + VFLAGS + ["--top-module", top, "--Mdir", obj, "-o", "V" + top]
           + list(params) + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def _run(exe, name, args):
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    extra = []
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        extra = ["+cov=" + os.path.join(BUILD, "cov", name + ".dat")]
    subprocess.run([exe] + [a.replace("@OUT", out) for a in args] + extra, check=True,
                   stdout=subprocess.DEVNULL, cwd=out)
    return out


def build_tx():
    srcs = [os.path.join(ROOT, "rtl", "am_pkg.sv"), os.path.join(ROOT, "rtl", "am_tx.sv"),
            os.path.join(HERE, "tb", "am_tx_tb.sv")]
    return _build("tx", "am_tx_tb", srcs, PARAMS[:1])


def build_rx():
    srcs = [os.path.join(ROOT, "rtl", "am_pkg.sv"), os.path.join(REPO, "spectro", "rtl", "sp_pkg.sv"),
            os.path.join(REPO, "spectro", "rtl", "sp_fft.sv"), os.path.join(ROOT, "rtl", "am_vit.sv"),
            os.path.join(ROOT, "rtl", "am_rx.sv"), os.path.join(HERE, "tb", "am_rx_tb.sv")]
    return _build("rx", "am_rx_tb", srcs, PARAMS)


def build_board():
    srcs = RTL + [os.path.join(ROOT, "board", "nexys_a7_modem_top.sv"),
                  os.path.join(HERE, "tb", "am_board_tb.sv")]
    return _build("board", "am_board_tb", srcs, PARAMS + ['-GBFMEM="%s"' % BFMEM])


def read_tx_log(path):
    S, B = [], []
    for line in open(path):
        k, v = line.split()
        if k == "S":
            S.append(int(v))
        else:
            B.append(v)
    return np.array(S, dtype=np.int64), B


def frame_in(S, ref):
    """Where the frame ref sits in the logged samples S (zeros around it), and whether it is
    exactly there."""
    nz = np.nonzero(S)[0]
    st = int(nz[0])
    got = S[st:st + len(ref)]
    return st, len(got) == len(ref) and np.array_equal(got, ref) and not np.any(S[st + len(ref):])


def check_ds(S, B):
    """The audio pin, step by step, is the model's delta-sigma of the logged samples."""
    n = len(B)
    bits = np.array([int(c) for b in B for c in b], dtype=np.uint8)
    assert len(bits) == n * (M.CLK_PER_S // M.DS_DIV)
    assert np.array_equal(bits, M.delta_sigma(S[:n]))


# ---- the model on its own ----------------------------------------------------------------------
def test_model_fft_matches_spectro():
    """The numpy FFT here is spectro's fixed-point FFT, integer for integer."""
    rng = np.random.default_rng(1)
    for _ in range(3):
        x = rng.integers(-32768, 32768, M.N)
        re, im = M.fft(x)
        r2, i2 = SP.fft(list(x))
        assert list(re) == r2 and list(im) == i2


def test_model_viterbi_fast_is_exact():
    rng = np.random.default_rng(2)
    for n in (30, 200):
        soft = list(rng.integers(-28, 29, 2 * n))
        assert M.viterbi_fast(soft, n) == M.viterbi(soft, n)[0]


def test_model_codes():
    """CRC-16 over data + CRC is 0; the scrambler is the 802.11 one (period 127); a clean coded
    block decodes back."""
    msb = [(byte >> (7 - i)) & 1 for byte in b"123456789" for i in range(8)]
    assert M.crc16_bits(msb) == 0x29B1                 # CRC-16/CCITT-FALSE check value
    b = M.bytes_to_bits(b"123456789")                  # (the modem sends bytes LSB first)
    c = M.crc16_bits(b)
    assert M.crc16_bits(b + [(c >> (15 - i)) & 1 for i in range(16)]) == 0
    s = M.lfsr_seq(254)
    assert s[:127] == s[127:] and len(set(tuple(s[i:i + 7]) for i in range(127))) == 127
    u = list(np.random.default_rng(3).integers(0, 2, 100)) + [0] * 6
    cw = M.conv_encode(u)
    assert M.viterbi([7 if v == 0 else -7 for v in cw], len(u))[0] == u


@pytest.mark.parametrize("mode", [0, 1, 2, 3])
def test_model_loopback(mode):
    """Clean loopback in every mode, shortest and longest message."""
    for msg in (b"x", bytes(range(256))[:M.MAXLEN]):
        x = M.tx(msg, mode, vol=2)
        assert len(x) == M.SYM * (5 + M.n_payload_syms(len(msg), mode))
        ev = M.rx(np.concatenate([np.zeros(1500, int), x, np.zeros(1500, int)]))
        assert len(ev) == 1 and ev[0]["ok"] and ev[0]["data"] == msg and ev[0]["mode"] == mode
        # the timing estimate is within the cyclic prefix
        assert abs(ev[0]["s"] - (1500 + M.CP)) < 16


def test_model_delta_sigma_stable():
    """Full-scale frames (vol 3 clips at +-24575) never overflow the modulator's integrators,
    and its output, low-passed, is the input."""
    x = M.tx(bytes(range(64)), 0, vol=3)
    bits = M.delta_sigma(x)                            # asserts on overflow
    a = bits.astype(float) * 2 - 1
    b, aa = signal.butter(4, 6000, fs=M.F_CLK / M.DS_DIV)
    y = signal.lfilter(b, aa, a)[::M.CLK_PER_S // M.DS_DIV] * M.DS_FS
    # align by cross-correlation (the filter delays by a sample or so), then compare
    xc = np.correlate(y[:4000], x[:4000].astype(float), "full")
    lag = max(int(np.argmax(xc)) - 3999, 0)
    n = len(x) - lag
    e = y[lag:lag + n] - x[:n]
    print("delta-sigma error", np.sqrt(np.mean(e ** 2) / np.mean(x[:n].astype(float) ** 2)))
    assert np.sqrt(np.mean(e ** 2)) < 0.2 * np.sqrt(np.mean(x[:n].astype(float) ** 2))


# ---- RTL: transmitter ---------------------------------------------------------------------------
@pytest.mark.parametrize("mode,vol,msg", [(0, 2, MSG), (1, 3, bytes(range(200, 256)) + b"!"),
                                          (2, 0, b"A"), (3, 1, MSG)])
def test_tx(mode, vol, msg):
    exe = build_tx()
    name = "tx_m%d" % mode
    os.makedirs(os.path.join(BUILD, name), exist_ok=True)
    mf = os.path.join(BUILD, name, "msg.hex")
    with open(mf, "w") as f:
        f.write("".join("%02x\n" % c for c in msg))
    out = _run(exe, name, ["+MSG=" + mf, "+LEN=%d" % len(msg), "+MODE=%d" % mode,
                           "+VOL=%d" % vol, "+OUT=@OUT/log.txt", "+GO_AT=7777"])
    S, B = read_tx_log(os.path.join(out, "log.txt"))
    _, ok = frame_in(S, M.tx(msg, mode, vol))
    assert ok
    check_ds(S, B)


# ---- RTL: receiver -------------------------------------------------------------------------------
def rx_rtl(samples, name):
    exe = build_rx()
    os.makedirs(os.path.join(BUILD, name), exist_ok=True)
    inf = os.path.join(BUILD, name, "in.txt")
    np.savetxt(inf, np.asarray(samples), fmt="%d")
    out = _run(exe, name, ["+IN=" + inf, "+OUT=@OUT/log.txt"])
    return [l.split() for l in open(os.path.join(out, "log.txt"))]


def check_rx(log, samples):
    """Every reported number equals the model's."""
    tr = []
    ev = M.rx(samples, trace=tr)
    D = [(int(l[1]), int(l[2])) for l in log if l[0] == "D"]
    assert D == [(e["det"] & 0xFFFF, e["s"] & 0xFFFF) for e in ev]
    V = [tuple(int(v) for v in l[1:]) for l in log if l[0] == "C"]
    assert V == [(int(e["ver"][0]), e["ver"][1], e["ver"][2]) for e in ev if "ver" in e]
    syms = [t for t in tr if t["sym"] != "ver"]
    Y = [tuple(int(v) for v in l[1:]) for l in log if l[0] == "Y"]
    assert Y == [(t["sym"], t["sh"], t["zs"] or 0) for t in syms
                 if t["sym"] != 1 or ev[t["frame"]]["ver"][0]]
    want = []
    for t in syms:
        if t["soft"] is not None:
            rep = M.HDR_REP if t["sym"] <= 1 + M.HDR_SYMS else M.REPS[ev[t["frame"]]["mode"]]
            want += M.combine(t["soft"], rep)
    W = [int(l[2]) for l in log if l[0] == "W"]
    assert W == want
    H = [tuple(int(v) for v in l[1:]) for l in log if l[0] == "H"]
    assert H == [(int(e["hdr_ok"]), e["len"], e["mode"]) for e in ev if e["hdr_tried"]]
    Mm = [(int(l[1]), int(l[2]), bytes.fromhex(l[3])) for l in log if l[0] == "M"]
    assert Mm == [(int(e["ok"]), e["len"], e["data"]) for e in ev if e["pay_done"]]
    return ev


@pytest.mark.parametrize("mode,room,snr,ppm,seed", [(0, "near", 20, 100, 3), (1, "desk", 15, -150, 4),
                                                    (2, "desk", 5, 200, 5), (3, "room", 20, 0, 6)])
def test_rx(mode, room, snr, ppm, seed):
    x = M.tx(MSG, mode, vol=2)
    y = C.air(x, room, snr, ppm, seed=seed, lead=0.1, tail=0.1)
    log = rx_rtl(y, "rx_m%d" % mode)
    ev = check_rx(log, y)
    if mode < 3:
        assert any(e["ok"] and e["data"] == MSG for e in ev)


def test_rx_back_to_back():
    """Two frames 3 ms apart (the second's preamble arrives while the first's payload is
    still in the Viterbi), then a frame whose header is corrupted: the detector picks up the
    next frame right after it."""
    a = M.tx(b"first", 0, 2)
    b = M.tx(b"second message", 1, 2)
    c = M.tx(b"third", 0, 2).copy()
    c[3 * M.SYM:4 * M.SYM] = 0                         # wipe a header symbol
    d = M.tx(b"fourth", 2, 2)
    gap = np.zeros(150, int)
    x = np.concatenate([gap, a, gap, b, gap, c, gap, d, gap])
    y = C.air(x, "near", 25, 50, seed=8, lead=0.02, tail=0.05)
    log = rx_rtl(y, "rx_b2b")
    ev = check_rx(log, y)
    got = [e["data"] for e in ev if e["ok"]]
    assert got == [b"first", b"second message", b"fourth"]


# ---- RTL: the whole board from its pins -------------------------------------------------------
def pdm_file(name, audio16):
    """16-bit audio at FS -> the mic's PDM bits (low clock half = channel 1, the default)."""
    bits = C.to_pdm(audio16)
    path = os.path.join(BUILD, name)
    os.makedirs(path, exist_ok=True)
    fn = os.path.join(path, "pdm.hex")
    with open(fn, "w") as f:
        f.write("".join("%x\n" % (int(a) | (int(b) << 1)) for a, b in bits))
    return fn, bits


def uart_text(out):
    return bytes(int(l, 16) for l in open(os.path.join(out, "uart.txt")))


def test_board_rx():
    """Mic pin -> front end (beamformer model, bit for bit) -> receiver -> UART pin."""
    x = M.tx(MSG, 1, vol=2)
    y = C.air(x, "desk", 20, 100, seed=11, lead=0.05, tail=0.05, level=1500)
    fn, bits = pdm_file("board_rx", y)
    exe = build_board()
    nsmp = len(bits) // 64
    out = _run(exe, "board_rx", ["+pdm=" + fn, "+out=@OUT", "+run=%d" % ((nsmp + 600) * 2048)])
    aud = [int(l) for l in open(os.path.join(out, "audio.txt"))]
    exp = SP.audio(bits)[:, 1]
    assert aud[:len(exp)] == list(exp)
    ev = M.rx(np.array(aud))
    assert uart_text(out) == M.uart_text(ev) == MSG + b"\r\n"


def test_board_tx_uart():
    """The PC types a line (and a second one while the first frame plays, which is dropped);
    the board sends it: transmitter samples and the audio pin bit exact, LEDs show sending."""
    line = b"sound modem test 123"
    exe = build_board()
    path = os.path.join(BUILD, "board_tx")
    os.makedirs(path, exist_ok=True)
    fn = os.path.join(path, "uart.hex")
    with open(fn, "w") as f:
        f.write("".join("%02x\n" % c for c in line + b"\r" + b"dropped\n"))
    ref = M.tx(line, 2, vol=1)
    sw = (2 << 2) | 1
    out = _run(exe, "board_tx", ["+uart=" + fn, "+uart_at=1000", "+sw=%x" % sw, "+out=@OUT",
                                 "+run=%d" % (300000 + (len(ref) + 400) * 2048)])
    S, B = read_tx_log(os.path.join(out, "tx.txt"))
    _, ok = frame_in(S, ref)
    assert ok
    check_ds(S, B)


def test_board_button():
    """BTNC sends the canned text in the mode on SW3..2."""
    exe = build_board()
    ref = M.tx(b"Hello from the Nexys A7, over sound!", 0, vol=0)
    out = _run(exe, "board_btn", ["+btn_at=3000", "+sw=0", "+out=@OUT",
                                  "+run=%d" % (20000 + (len(ref) + 300) * 2048)])
    S, B = read_tx_log(os.path.join(out, "tx.txt"))
    _, ok = frame_in(S, ref)
    assert ok
    check_ds(S, B)


def test_board_loopback():
    """The board hears itself: its own audio pin bits (the model's, which test_tx* show are
    the RTL's) -> the board's 4th-order low-pass -> speaker -> a small room -> mic -> PDM ->
    the board's receiver prints the message."""
    x = M.tx(MSG, 0, vol=2)
    bits = M.delta_sigma(np.concatenate([x, np.zeros(200, int)]))
    a = bits.astype(float) * 2 - 1
    fs_ds = M.F_CLK / M.DS_DIV
    b, aa = signal.butter(4, 15000, fs=fs_ds)
    v = signal.lfilter(b, aa, a)[::M.CLK_PER_S // M.DS_DIV] * 32768
    y = C.air(v, "near", 25, 0, seed=12, lead=0.05, tail=0.05, level=1500)
    fn, pb = pdm_file("board_loop", y)
    exe = build_board()
    nsmp = len(pb) // 64
    out = _run(exe, "board_loop", ["+pdm=" + fn, "+out=@OUT", "+run=%d" % ((nsmp + 600) * 2048)])
    assert uart_text(out) == MSG + b"\r\n"


def test_rx_note_then_frame():
    """Short notes (14 ms on, 10 ms off) with a 256-sample period (harmonics of 190.7 Hz) fire
    the detector over and over; the frame check throws each one out within a symbol, and a frame
    sent right after them still gets through. (A note held steady never ends a stretch: the
    detector gives up on it after LMAX + GAP samples.)"""
    n = int(0.25 * M.FS)
    t = np.arange(n)
    note = sum(np.cos(2 * np.pi * h * t / 256 + h * 1.3) / h for h in range(2, 12)) * 3000
    note *= (t % 1200) < 700
    x = np.concatenate([note, np.zeros(300), M.tx(MSG, 0, 2) / 2])
    y = C.air(x, "near", 30, 0, seed=9, lead=0.02, tail=0.05)
    log = rx_rtl(y, "rx_note")
    ev = check_rx(log, y)
    assert sum(1 for e in ev if "ver" in e and not e["ver"][0]) >= 3
    assert [e["data"] for e in ev if e["ok"]] == [MSG]

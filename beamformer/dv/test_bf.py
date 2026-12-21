"""Whole-chain RTL tests: PDM bits in, every intermediate stage, the direction, the audio and
the Ethernet frames out, all compared bit for bit with model/bfmodel.py.

  python3 -m pytest -q dv/test_bf.py         (make -C beamformer test)

The simulator is Verilator (--binary --timing). Stimulus and monitors are in dv/tb/bf_tb.sv,
which is what makes a few million clocks take seconds; checking happens here.
"""
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "model"))
import bfmodel as M          # noqa: E402
import acoustics as A        # noqa: E402
import fcov                  # noqa: E402  (dv/fcov.py)

BUILD = os.path.join(HERE, "build")
RTL = [os.path.join(ROOT, l.strip()) for l in open(os.path.join(ROOT, "rtl", "bf.f")) if l.strip()]
FPB = M.CIC_R * M.FIR_DEC       # PDM frames per audio sample (64)
# BF_VCOV=1: build with Verilator line/branch/toggle coverage; every simulation writes
# build/cov/<name>.dat (make -C beamformer cov merges them against dv/coverage_waivers.txt)
VCOV = os.environ.get("BF_VCOV") == "1"


def build(block_log2, board=False):
    obj = os.path.join(BUILD, "obj_L%d%s%s" % (block_log2, "_board" if board else "",
                                                "_cov" if VCOV else ""))
    exe = os.path.join(obj, "Vbf_tb")
    srcs = RTL + [os.path.join(HERE, "tb", "bf_tb.sv")]
    extra = []
    if board:
        srcs += [os.path.join(HERE, "tb", "xilinx_stubs.sv"),
                 os.path.join(ROOT, "board", "nexys_a7_bf_top.sv")]
        extra = ["+define+BOARD"]
    if VCOV:
        extra += ["--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    # the coverage build swaps Verilator's own main for dv/tb/bf_cov_main.cpp, which saves it
    top = ["--cc", "--exe", "--build", os.path.join(HERE, "tb", "bf_cov_main.cpp")] if VCOV else ["--binary"]
    cmd = ["verilator"] + top + ["--timing", "-j", "0", "-O3", "--assert",
           "-Wno-fatal", "-Wno-lint", "-Wno-style", "-I" + os.path.join(ROOT, "rtl"),
           "--top-module", "bf_tb", "--Mdir", obj, "-o", "Vbf_tb",
           "-GBLOCK_LOG2=%d" % block_log2,
           '-GCOEF_INIT="%s"' % os.path.join(ROOT, "mem", "fir_coef.hex"),
           '-GDELAY_INIT="%s"' % os.path.join(ROOT, "mem", "delay_tab.hex")] + extra + srcs
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def simulate(name, bits, block_log2=8, sw=0, board=False, swseq=None, swhold=2000):
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    pdm = os.path.join(out, "pdm.hex")
    packed = (np.asarray(bits, dtype=np.int64) << np.arange(M.NMIC)).sum(axis=1)
    with open(pdm, "w") as f:
        f.write("\n".join("%02x" % v for v in packed) + "\n")
    exe = build(block_log2, board)
    args = [exe, "+pdm=" + pdm, "+out=" + out, "+sw=%x" % sw]
    if swseq is not None:
        with open(os.path.join(out, "swseq_in.hex"), "w") as f:
            f.write("".join("%04x\n" % v for v in swseq))
        args += ["+swseq=" + os.path.join(out, "swseq_in.hex"), "+swhold=%d" % swhold]
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
    subprocess.run(args, check=True, stdout=subprocess.DEVNULL)

    def ints(fn):
        rows = [l.split() for l in open(os.path.join(out, fn)) if l.strip()]
        return rows
    res = {}
    res["cic"] = np.array([[int(v) for v in r] for r in ints("cic.txt")], dtype=np.int64)
    dc = np.array([[int(v) for v in r] for r in ints("dc.txt")], dtype=np.int64)
    assert (dc[:, 0] == np.tile(np.arange(M.NMIC), len(dc) // M.NMIC)).all(), "channel order"
    res["dc"] = dc[:, 1].reshape(-1, M.NMIC)
    bm = np.array([[int(v) for v in r] for r in ints("beam.txt")], dtype=np.int64)
    assert (bm[:, 0] == np.tile(np.arange(M.NBEAM), len(bm) // M.NBEAM)).all(), "beam order"
    res["beams"] = bm[:, 1].reshape(-1, M.NBEAM)
    au = np.array([[int(v) for v in r] for r in ints("audio.txt")], dtype=np.int64)
    res["audio_beam"], res["audio"] = au[:, 0], au[:, 1]
    blk = ints("block.txt")
    res["doa"] = [int(r[0]) for r in blk]
    res["doa_pow"] = [int(r[1]) for r in blk]
    res["quiet"] = [int(r[2]) for r in blk]
    res["led"] = [int(r[4], 16) for r in blk]
    res["powers"] = np.array([[int(v) for v in r[5:]] for r in blk], dtype=np.int64)
    res["disp"] = decode_7seg(open(os.path.join(out, "disp.txt")).read().split())
    res["eth"] = [l.strip() for l in open(os.path.join(out, "eth.txt")) if l.strip()]
    res["dispblk"] = [l.split() for l in open(os.path.join(out, "dispblk.txt")) if l.strip()]
    if swseq is not None:
        res["swseq"] = [l.split() for l in open(os.path.join(out, "swseq.txt")) if l.strip()]
    return res


def check_bitexact(bits, rtl, block_log2, sw=0, signal=None):
    """Every stage of the RTL equals the model, sample for sample.

    The testbench keeps clocking for a while after the last PDM frame so everything drains;
    the PDM receiver goes on sampling the idle lines meanwhile, so the RTL logs can run a few
    entries past the model's. Only the part the model knows about is compared."""
    ref = M.run_chain(bits, block_log2=block_log2)
    for k in ("cic", "dc", "beams"):
        n = len(ref[k])
        assert len(rtl[k]) >= n and len(rtl[k]) <= n + 50, (k, rtl[k].shape, ref[k].shape)
        rtl[k] = rtl[k][:n]
        bad = np.argwhere(rtl[k] != ref[k])
        assert len(bad) == 0, "%s differs first at %s: rtl %d model %d" % (
            k, bad[0], rtl[k][tuple(bad[0])], ref[k][tuple(bad[0])])
    nb = len(ref["doa"])
    assert len(rtl["doa"]) in (nb, nb + 1)
    for k in ("powers", "doa", "doa_pow", "quiet", "led"):
        rtl[k] = rtl[k][:nb]
    assert (rtl["powers"] == ref["powers"]).all()
    assert rtl["doa"] == ref["doa"]
    sel, audio, pkts = M.audio_and_packets(ref, sw=sw, block_log2=block_log2)
    n = len(audio)
    rtl["audio_beam"], rtl["audio"] = rtl["audio_beam"][:n], rtl["audio"][:n]
    assert (rtl["audio_beam"] == sel).all() and (rtl["audio"] == audio).all()
    assert len(rtl["eth"]) in (len(pkts), len(pkts) + 1), (len(rtl["eth"]), len(pkts))
    rtl["eth"] = rtl["eth"][:len(pkts)]
    for k, (got, p) in enumerate(zip(rtl["eth"], pkts)):
        want = M.eth_frame(p).hex()
        assert got == want, "Ethernet frame %d differs" % k
    sample(rtl, ref, sw)
    fcov.sample_cross(M.beam_angles(), rtl["doa"], rtl["doa_pow"], rtl["quiet"], sw,
                      [bytes.fromhex(f)[8 + 42 + 14] for f in rtl["eth"]], signal,
                      rtl["audio_beam"])
    return ref, pkts


def sample(rtl, ref, sw):
    """functional coverage (dv/fcov.py) from what this run's RTL did"""
    c = fcov.cov()
    for d in rtl["doa"]:
        c.hit(f"doa:{d}")
    manual, raw = bool(sw >> 15 & 1), bool(sw >> 14 & 1)
    if raw:
        c.hit(f"mode:raw:{sw >> 8 & 7}")
    elif manual:
        c.hit("mode:manual_clamp" if (sw >> 8 & 63) >= M.NBEAM else "mode:manual")
    else:
        c.hit("mode:auto")
    if any(rtl["quiet"]):
        c.hit("mode:quiet")
    # the FIR's output isn't logged on its own: the DC blocker's (logged, bit-exact) is
    # computed from it, so the model's FIR values are the RTL's
    if ref["fir"].max() == 32767:
        c.hit("sat:fir_pos")
    if ref["fir"].min() == -32768:
        c.hit("sat:fir_neg")
    if rtl["dc"].max() == 32767:
        c.hit("sat:dc_pos")
    if rtl["dc"].min() == -32768:
        c.hit("sat:dc_neg")
    if max(rtl["doa_pow"]) >= 1 << 29:
        c.hit("sat:pow_2_29")
    seqs = []
    for f in rtl["eth"]:
        pay = bytes.fromhex(f)[8 + 42:]
        flags = pay[14]
        for bit, name in ((1, "quiet"), (2, "manual"), (4, "raw")):
            if flags & bit:
                c.hit(f"pkt:flag:{name}")
        if flags == 0:
            c.hit("pkt:flag:none")
        seqs.append(int.from_bytes(pay[4:8], "little"))
    if len(seqs) > 1 and seqs == list(range(seqs[0], seqs[0] + len(seqs))):
        c.hit("pkt:seq_counts")
    for led in rtl["led"]:
        fcov.sample_led(led)
    # the display after every block, against what it should show for that block
    assert len(rtl["dispblk"]) >= len(rtl["doa"]) - 1
    for row in rtl["dispblk"]:
        beam, pow_, quiet, manual = (int(v) for v in row[:4])
        disp = decode_7seg(row[5:])
        if beam & 0x80:
            continue                             # raw mic: not a beam
        assert disp == disp_for(beam, pow_, bool(quiet), bool(manual)), (row, disp)
        fcov.sample_display(disp, M.beam_angles()[beam], quiet=bool(quiet), manual=bool(manual))


SEG = {0x3F: "0", 0x06: "1", 0x5B: "2", 0x4F: "3", 0x66: "4", 0x6D: "5", 0x7D: "6",
       0x07: "7", 0x7F: "8", 0x6F: "9", 0x40: "-", 0x00: " ", 0x73: "P", 0x63: "o"}


def decode_7seg(pats):
    """Eight active-low {DP,G..A} patterns, left digit first -> text ('o' is the degree sign)."""
    return "".join(SEG.get(~int(p, 16) & 0x7F, "?") for p in pats)


def disp_for(beam, pow_, quiet=False, manual=False):
    lg = pow_.bit_length() - 1 if pow_ else 0
    ang = M.ANG0 + M.ANG_STEP * beam
    right = "----" if quiet and not manual else "%3do" % ang
    return "P" + ("-" if manual else " ") + "%02d" % lg + right


def led_for(beam):
    return 0x8000 >> ((beam * 15 + 18) // 36)


def frames(n_samples):
    return FPB * n_samples


# ---- tests --------------------------------------------------------------------------------
def test_tone_bitexact():
    """A 2 kHz tone from +30 deg: everything bit-exact, the direction is +30 deg."""
    L = 8
    bits = A.scene([(A.tone(2000), 30)], n=frames(3 * (1 << L) + 40))
    rtl = simulate("tone", bits, L)
    ref, pkts = check_bitexact(bits, rtl, L)
    angs = [M.beam_angles()[d] for d in rtl["doa"]]
    assert angs[1:] == [30] * (len(angs) - 1), angs
    assert rtl["led"][-1] == led_for(rtl["doa"][-1])
    assert rtl["disp"] == disp_for(rtl["doa"][-1], rtl["doa_pow"][-1]), rtl["disp"]
    assert rtl["disp"].endswith(" 30o")
    assert len(pkts) >= 3


def test_direction_sweep():
    """One source jumping between directions every two blocks, noise-like (500-4000 Hz)
    and voice-like sounds, plus a loud+quiet pair. The second block of each segment must find
    the loud source within one beam step (5 deg), and the whole run is bit-exact."""
    L = 8
    seg = frames(2 << L)
    cases = [([(A.noise_band(500, 4000, seed=3), -90)], -90),
             ([(A.noise_band(500, 4000, seed=4), -55)], -55),
             ([(A.voice(seed=5), -20)], -20),
             ([(A.noise_band(500, 4000, seed=6), 0)], 0),
             ([(A.voice(f0=210, seed=7), 12)], 12),
             ([(A.noise_band(500, 4000, seed=8), 47)], 47),
             ([(A.noise_band(1000, 3000, seed=9), 72)], 72),
             ([(A.noise_band(500, 4000, seed=10), 90)], 90),
             ([(A.noise_band(500, 4000, seed=11), 60),
               (A.noise_band(500, 4000, amp=0.3, seed=12), -30)], 60)]
    bits = np.vstack([A.scene(src, n=seg, seed=20 + i) for i, (src, _) in enumerate(cases)]
                     + [A.scene([(A.tone(1000), 0)], n=frames(40))])
    rtl = simulate("sweep", bits, L)
    check_bitexact(bits, rtl, L)
    for i, (_, truth) in enumerate(cases):
        got = M.beam_angles()[rtl["doa"][2 * i + 1]]
        assert abs(got - truth) <= M.ANG_STEP, "case %d: truth %d found %d" % (i, truth, got)
        assert rtl["led"][2 * i + 1] == led_for(rtl["doa"][2 * i + 1])


def test_extremes_bitexact():
    """Full-scale and garbage input: every saturation and wrap-around path, still bit-exact."""
    L = 8
    rng = np.random.default_rng(1)
    n = frames(1 << L)
    parts = [np.ones((n // 4, M.NMIC), dtype=np.uint8),                     # +full scale
             np.zeros((n // 4, M.NMIC), dtype=np.uint8),                    # -full scale
             rng.integers(0, 2, size=(n // 4, M.NMIC), dtype=np.uint8),     # white noise
             np.tile(np.array([[1], [0]], dtype=np.uint8), (n // 8, M.NMIC)),   # Nyquist
             (np.arange(n // 2)[:, None] // 512 % 2).repeat(M.NMIC, 1).astype(np.uint8),
             rng.integers(0, 2, size=(n // 2, M.NMIC), dtype=np.uint8),
             # a whole block of a full-scale ~3 kHz square wave on every mic: the loudest
             # a beam gets, mean power above 2^29
             (np.arange(2 * n)[:, None] // 512 % 2).repeat(M.NMIC, 1).astype(np.uint8)]
    bits = np.vstack(parts)
    rtl = simulate("extremes", bits, L)
    ref, _ = check_bitexact(bits, rtl, L)
    assert max(rtl["doa_pow"]) >= 1 << 29, max(rtl["doa_pow"])
    assert ref["fir"].max() == 32767 and ref["fir"].min() == -32768, "FIR saturation not hit"
    assert ref["dc"].max() == 32767 and ref["dc"].min() == -32768, "DC blocker saturation not hit"


def test_manual_steer_and_quiet():
    """SW15 + SW13..8 = 5 steers the audio to beam 5 (-65 deg) whatever the direction; with
    the threshold at 2**31 everything counts as quiet."""
    L = 8
    sw = (1 << 15) | (5 << 8) | 31
    bits = A.scene([(A.noise_band(500, 4000), 40)], n=frames(2 * (1 << L) + 300))
    rtl = simulate("manual", bits, L, sw=sw)
    ref, pkts = check_bitexact(bits, rtl, L, sw=sw)
    assert (rtl["audio_beam"] == 5).all()
    assert all(q == 1 for q in rtl["quiet"])
    assert all(p[14] == 3 and p[15] == 5 for p in pkts)
    assert rtl["led"][-1] == led_for(5)                       # manual: LEDs show the steer
    assert rtl["disp"] == disp_for(5, rtl["doa_pow"][-1], True, True), rtl["disp"]
    assert M.beam_angles()[rtl["doa"][-1]] == 40


def test_quiet_room():
    """Only uncorrelated mic noise: with SW4..0 = 20 the display blanks (quiet), the LEDs go
    dark, and packets carry the quiet flag."""
    L = 8
    sw = 20
    bits = A.scene([(A.tone(1000, amp=0.0), 0)], n=frames(2 * (1 << L) + 40), noise=0.01)
    rtl = simulate("quiet", bits, L, sw=sw)
    ref, pkts = check_bitexact(bits, rtl, L, sw=sw)
    assert all(q == 1 for q in rtl["quiet"]) and rtl["led"][-1] == 0
    assert rtl["disp"].endswith("----"), rtl["disp"]
    assert all(p[14] & 1 for p in pkts)


def test_full_block_size():
    """The board's real block size (2048 samples, 42 ms): bit-exact and right direction."""
    L = M.BLOCK_LOG2
    n = frames(2 << L)
    # then a full-scale ~3 kHz square wave on every mic (as in test_extremes_bitexact) for a
    # whole block: a block's power sum at this size reaches 2^40 (bits 38..40 of the
    # beamformer's prd exist only here, see dv/coverage_waivers.txt)
    bits = np.vstack([A.scene([(A.voice(), -35)], n=frames((1 << L) + 300)),
                      (np.arange(n)[:, None] // 512 % 2).repeat(M.NMIC, 1).astype(np.uint8)])
    rtl = simulate("full", bits, L)
    check_bitexact(bits, rtl, L)
    assert M.beam_angles()[rtl["doa"][0]] == -35
    assert max(rtl["doa_pow"]) >= 1 << 29, max(rtl["doa_pow"])


def test_board_top():
    """The Nexys A7 top (MMCM, resets, PHY reset, pins) around the same core: still
    bit-exact, frames come out on the board's RMII pins, the LEDs point at the source.
    Afterwards every switch pin moves both ways and the LEDs and digits follow."""
    L = 8
    bits = A.scene([(A.noise_band(500, 4000), -60)], n=frames(2 * (1 << L) + 300))
    # every pin both ways, then a manual beam for each of the 16 LEDs
    led_beams = sorted({(b * 15 + 18) // 36: b for b in range(M.NBEAM)}.values())
    seq = [0xFFFF, 0x0000, 0x5555, 0xAAAA] + [0x8000 | (b << 8) for b in led_beams] + [0x0000]
    # the board's display scans all 8 digits every 2^18 clocks
    rtl = simulate("board", bits, L, board=True, swseq=seq, swhold=(1 << 18) + 1000)
    check_bitexact(bits, rtl, L)
    assert M.beam_angles()[rtl["doa"][-1]] == -60
    assert rtl["led"][-1] == led_for(rtl["doa"][-1])
    assert rtl["disp"] == disp_for(rtl["doa"][-1], rtl["doa_pow"][-1]), rtl["disp"]
    assert rtl["disp"].endswith("-60o")
    check_switches(rtl, seq)


@pytest.mark.parametrize("mic", range(M.NMIC))
def test_raw_mic_wiring_check(mic):
    """SW14 + SW10..8 = mic: the packets carry that mic's own filtered signal (flag bit 2,
    source 0x80 + mic). Only that mic gets a loud tone here, so its channel is the loud one."""
    L = 8
    sw = (1 << 14) | (mic << 8)
    n = frames(2 * (1 << L) + 40)
    bits = A.pdm(np.zeros((n, M.NMIC)) + 0.05 * np.random.default_rng(3).standard_normal((n, M.NMIC))
                 + np.outer(np.sin(2 * np.pi * 1500 * np.arange(n) / M.F_PDM), np.eye(M.NMIC)[mic]))
    rtl = simulate("raw%d" % mic, bits, L, sw=sw)
    ref, pkts = check_bitexact(bits, rtl, L, sw=sw)
    assert (rtl["audio_beam"] == 0x80 | mic).all()
    assert all(p[14] & 4 and p[15] == 0x80 | mic for p in pkts)
    rms = np.sqrt((ref["dc"][200:].astype(float) ** 2).mean(axis=0))
    assert rms.argmax() == mic and rms[mic] > 5 * np.delete(rms, mic).max()


def test_udp_tx_unit():
    """udp_tx alone (dv/tb/udp_tx_tb.sv): starts that come while a packet is going out are
    counted in `dropped` and leave the packet alone; a start the moment it is idle again is
    sent. Every frame matches the model's eth_frame byte for byte, from the right RAM half."""
    obj = os.path.join(BUILD, "obj_udp_tx" + ("_cov" if VCOV else ""))
    exe = os.path.join(obj, "Vudp_tx_tb")
    srcs = [os.path.join(ROOT, "rtl", "udp_tx.sv"), os.path.join(HERE, "tb", "udp_tx_tb.sv")]
    top = (["--cc", "--exe", "--build", os.path.join(HERE, "tb", "bf_cov_main.cpp"),
            "-CFLAGS", "-DVTOP=Vudp_tx_tb", "-CFLAGS", "-DVTOP_H=Vudp_tx_tb.h",
            "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
           if VCOV else ["--binary"])
    os.makedirs(obj, exist_ok=True)             # Verilator makes --Mdir, but not its parents
    subprocess.run(["verilator"] + top + ["--timing", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
                    "-Wno-style", "--top-module", "udp_tx_tb", "--Mdir", obj, "-o", "Vudp_tx_tb"] + srcs,
                   check=True, stdout=subprocess.DEVNULL)
    out = os.path.join(BUILD, "udp_tx")
    os.makedirs(out, exist_ok=True)
    args = [exe, "+out=" + out]
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args.append("+cov=" + os.path.join(BUILD, "cov", "udp_tx.dat"))
    subprocess.run(args, check=True, stdout=subprocess.DEVNULL)
    frames = [l.strip() for l in open(os.path.join(out, "eth.txt")) if l.strip()]
    drops = [int(l) for l in open(os.path.join(out, "drops.txt")) if l.strip()]
    pay = [bytes((k * 7 + h * 101 + 3) & 255 for k in range(40)) for h in (0, 1)]
    assert frames == [M.eth_frame(pay[h]).hex() for h in (0, 1, 0, 1)], frames
    assert drops == [2, 2, 2], drops
    fcov.cov().hit("tx:dropped")
    fcov.cov().hit("tx:start_at_idle")          # phase 3's second frame went out


def check_switches(rtl, swseq):
    """after the audio stops, every switch value in swseq is held and the LEDs and digits
    read back: they must show the manual beam (SW13..8, clamped to the last beam), or the
    direction found, or nothing when quiet (SW4..0 threshold)"""
    assert len(rtl["swseq"]) == len(swseq)
    for v, row in zip(swseq, rtl["swseq"]):
        # the mics are idle now, but blocks still end, so the direction and power are the
        # beamformer's of the time. A block may end while the display scans (the board's
        # scan is 2^18 clocks): the digits may show the power and direction from halfway
        # through the hold (pow0, doa0) or from its end.
        pow0, doa0 = int(row[0]), int(row[1])
        row = row[2:]
        assert int(row[0], 16) == v
        led, sel, pow_, doa = int(row[1], 16), int(row[2]), int(row[3]), int(row[4])
        manual = bool(v >> 15 & 1)
        beam = min(v >> 8 & 63, M.NBEAM - 1) if manual else doa
        quiet = pow_ < (1 << (v & 31))
        assert sel == beam, (hex(v), sel, beam)
        assert led == (0 if quiet and not manual else led_for(beam)), (hex(v), hex(led))
        disp = decode_7seg(row[5:])
        # each half of the display (P, mark, power | angle) is shown from one moment
        ok = [disp_for(beam if manual else d_, p_, p_ < (1 << (v & 31)), manual)
              for p_, d_ in ((pow_, doa), (pow0, doa0))]
        assert disp[:4] in [o[:4] for o in ok] and disp[4:] in [o[4:] for o in ok], (hex(v), disp, ok)
        fcov.sample_led(led)
        if manual and (v >> 8 & 63) >= M.NBEAM:
            fcov.cov().hit("mode:manual_clamp")
        if disp == ok[0]:
            fcov.sample_display(disp, M.beam_angles()[beam], quiet=quiet, manual=manual)


def test_switches_live():
    """the switches read live: every manual beam 0..63 (37..63 clamp to the last, +90 deg),
    the spare SW7..5, every quiet threshold, and back to following the source. Exercises
    every LED, every angle on the display and every power-digit value the run reaches."""
    L = 8
    bits = A.scene([(A.noise_band(500, 4000), -25)], n=frames(2 * (1 << L) + 40))
    seq = [(1 << 15) | (b << 8) | 0xE0 for b in range(64)]       # manual, spare bits set
    seq += [t for t in range(32)]                                # automatic, each threshold
    seq += [0x7F00, 0x0000]
    rtl = simulate("switches", bits, L, swseq=seq)
    check_bitexact(bits, rtl, L)
    assert M.beam_angles()[rtl["doa"][-1]] == -25
    check_switches(rtl, seq)


# Beams 1 and 35 (-85 and +85 deg) are never the loudest: so close to endfire the beams are
# wide and nearly the same, and the linear-interpolation fractional delays favour the
# endfire beams 0 and 36 by more than the ~0.1% a 5-degree mismatch costs there. The model
# shows the same for any source angle (-84 -> beam 0, -82 -> beam 2), so it's the design's
# resolution limit (docs: direction error up to 5 deg), not an RTL fault.
NEVER_DOA = {1: 0, M.NBEAM - 2: M.NBEAM - 1}


def test_every_direction():
    """a noise source at each of the 37 beam angles in turn, two blocks each: every second
    block finds it exactly (the beam the source sits on; at +-85 deg the endfire beam, see
    NEVER_DOA), and the whole run is bit-exact. (test_direction_sweep checks angles between
    beams.)"""
    L = 8
    seg = frames(2 << L)
    angs = M.beam_angles()
    bits = np.vstack([A.scene([(A.noise_band(500, 4000, seed=40 + b), angs[b])], n=seg, seed=60 + b)
                      for b in range(M.NBEAM)] + [A.scene([(A.tone(1000), 0)], n=frames(40))])
    rtl = simulate("every", bits, L)
    check_bitexact(bits, rtl, L)
    found = [rtl["doa"][2 * b + 1] for b in range(M.NBEAM)]
    assert found == [NEVER_DOA.get(b, b) for b in range(M.NBEAM)], found


def test_power_digits():
    """a source getting 3 dB quieter every block, over 16 blocks: the block power's log2 on
    the display steps 27, 26, ... 12, so every digit shows in the power's place"""
    L = 8
    seg = frames(1 << L)
    bits = np.vstack([A.scene([(A.noise_band(500, 4000, seed=80 + k), 20)], n=seg, seed=90 + k,
                              scale=0.6 * 2 ** (-k / 2), noise=0.001) for k in range(16)]
                     + [A.scene([(A.tone(1000), 0)], n=frames(40))])
    rtl = simulate("powsteps", bits, L)
    check_bitexact(bits, rtl, L)
    lg = [p.bit_length() - 1 for p in rtl["doa_pow"]]
    assert lg[:16] == list(range(27, 11, -1)), lg


# ---- crossed coverage -------------------------------------------------------------------------
# Sources at -70, -30, -5, 0, +5, +30, +70 deg (two blocks each: every region of the line, and
# the display's one-digit and zero angles), under each switch mode and level, and each kind of
# sound in the automatic mode. Manual runs steer at a different beam each, so the steered beam
# visits every region. Everything bit-exact against the model; in the automatic mode, the
# second block of each segment must find the source within one beam step.
CROSS_ANGLES = (-70, -30, -5, 0, 5, 30, 70)
CROSS = ([("auto", sig, "normal", 0) for sig in ("tone", "noise", "voice")]
         + [(mode, "noise", lvl, beam)
            for (mode, lvl, beam) in (("auto", "quiet", 0), ("auto", "loud", 0),
                                      ("manual", "quiet", 2), ("manual", "normal", 12),
                                      ("manual", "loud", 18), ("manual", "normal", 26),
                                      ("manual", "normal", 34), ("raw", "quiet", 3),
                                      ("raw", "normal", 6), ("raw", "loud", 1),
                                      ("manual_raw", "quiet", 17), ("manual_raw", "normal", 19),
                                      ("manual_raw", "loud", 30))])


@pytest.mark.parametrize("mode,signal,level,beam", CROSS,
                         ids=["%s-%s-%s-%d" % c for c in CROSS])
def test_cross(mode, signal, level, beam):
    L = 8
    seg = frames(2 << L)
    sw = {"auto": 0, "manual": 1 << 15, "raw": 1 << 14, "manual_raw": 3 << 14}[mode]
    sw |= (beam & 63) << 8
    if level == "quiet":
        sw |= 31                                         # every block below 2^31: quiet
    scale = {"quiet": 0.3, "normal": 0.3, "loud": 1.0}[level]
    src = {"tone": lambda k: A.tone(700 + 300 * k),
           "noise": lambda k: A.noise_band(500, 4000, seed=100 + k),
           "voice": lambda k: A.voice(f0=110 + 15 * k, seed=120 + k)}[signal]
    bits = np.vstack([A.scene([(src(k), a)], n=seg, seed=140 + k, scale=scale)
                      for k, a in enumerate(CROSS_ANGLES)] + [A.scene([(A.tone(1000), 0)], n=frames(40))])
    if level == "loud":
        # a full-scale square wave block too: power above 2^28 whatever the beam pattern
        n = frames(1 << L)
        bits = np.vstack([bits[:-frames(40)],
                          (np.arange(n)[:, None] // 512 % 2).repeat(M.NMIC, 1).astype(np.uint8),
                          bits[-frames(40):]])
    rtl = simulate("cross_%s_%s_%s_%d" % (mode, signal, level, beam), bits, L, sw=sw)
    check_bitexact(bits, rtl, L, sw=sw, signal=signal)
    angs = M.beam_angles()
    for k, a in enumerate(CROSS_ANGLES):
        got = angs[rtl["doa"][2 * k + 1]]
        assert abs(got - a) <= M.ANG_STEP, (mode, signal, k, a, got)
    if level == "quiet":
        assert all(rtl["quiet"]), rtl["quiet"]

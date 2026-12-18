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

BUILD = os.path.join(HERE, "build")
RTL = [os.path.join(ROOT, l.strip()) for l in open(os.path.join(ROOT, "rtl", "bf.f")) if l.strip()]
FPB = M.CIC_R * M.FIR_DEC       # PDM frames per audio sample (64)


def build(block_log2, board=False):
    obj = os.path.join(BUILD, "obj_L%d%s" % (block_log2, "_board" if board else ""))
    exe = os.path.join(obj, "Vbf_tb")
    srcs = RTL + [os.path.join(HERE, "tb", "bf_tb.sv")]
    extra = []
    if board:
        srcs += [os.path.join(HERE, "tb", "xilinx_stubs.sv"),
                 os.path.join(ROOT, "board", "nexys_a7_bf_top.sv")]
        extra = ["+define+BOARD"]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    cmd = ["verilator", "--binary", "--timing", "-j", "0", "-O3", "--assert",
           "-Wno-fatal", "-Wno-lint", "-Wno-style", "-I" + os.path.join(ROOT, "rtl"),
           "--top-module", "bf_tb", "--Mdir", obj, "-o", "Vbf_tb",
           "-GBLOCK_LOG2=%d" % block_log2,
           '-GCOEF_INIT="%s"' % os.path.join(ROOT, "mem", "fir_coef.hex"),
           '-GDELAY_INIT="%s"' % os.path.join(ROOT, "mem", "delay_tab.hex")] + extra + srcs
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def simulate(name, bits, block_log2=8, sw=0, board=False):
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    pdm = os.path.join(out, "pdm.hex")
    packed = (np.asarray(bits, dtype=np.int64) << np.arange(M.NMIC)).sum(axis=1)
    with open(pdm, "w") as f:
        f.write("\n".join("%02x" % v for v in packed) + "\n")
    exe = build(block_log2, board)
    subprocess.run([exe, "+pdm=" + pdm, "+out=" + out, "+sw=%x" % sw], check=True,
                   stdout=subprocess.DEVNULL)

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
    return res


def check_bitexact(bits, rtl, block_log2, sw=0):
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
    return ref, pkts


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
             rng.integers(0, 2, size=(n // 2, M.NMIC), dtype=np.uint8)]
    bits = np.vstack(parts)
    rtl = simulate("extremes", bits, L)
    ref, _ = check_bitexact(bits, rtl, L)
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
    bits = A.scene([(A.voice(), -35)], n=frames((1 << L) + 300))
    rtl = simulate("full", bits, L)
    check_bitexact(bits, rtl, L)
    assert M.beam_angles()[rtl["doa"][0]] == -35


def test_board_top():
    """The Nexys A7 top (MMCM, resets, PHY reset, pins) around the same core: still
    bit-exact, frames come out on the board's RMII pins, the LEDs point at the source."""
    L = 8
    bits = A.scene([(A.noise_band(500, 4000), -60)], n=frames(2 * (1 << L) + 300))
    rtl = simulate("board", bits, L, board=True)
    check_bitexact(bits, rtl, L)
    assert M.beam_angles()[rtl["doa"][-1]] == -60
    assert rtl["led"][-1] == led_for(rtl["doa"][-1])
    assert rtl["disp"] == disp_for(rtl["doa"][-1], rtl["doa_pow"][-1]), rtl["disp"]
    assert rtl["disp"].endswith("-60o")


def test_raw_mic_wiring_check():
    """SW14 + SW10..8 = 3: the packets carry mic 3's own filtered signal (flag bit 2, source
    0x83). Only mic 3 gets a loud tone here, so its channel is the loud one."""
    L = 8
    sw = (1 << 14) | (3 << 8)
    n = frames(2 * (1 << L) + 40)
    bits = A.pdm(np.zeros((n, M.NMIC)) + 0.05 * np.random.default_rng(3).standard_normal((n, M.NMIC))
                 + np.outer(np.sin(2 * np.pi * 1500 * np.arange(n) / M.F_PDM), np.eye(M.NMIC)[3]))
    rtl = simulate("raw", bits, L, sw=sw)
    ref, pkts = check_bitexact(bits, rtl, L, sw=sw)
    assert (rtl["audio_beam"] == 0x83).all()
    assert all(p[14] & 4 and p[15] == 0x83 for p in pkts)
    rms = np.sqrt((ref["dc"][200:].astype(float) ** 2).mean(axis=0))
    assert rms.argmax() == 3 and rms[3] > 5 * np.delete(rms, 3).max()

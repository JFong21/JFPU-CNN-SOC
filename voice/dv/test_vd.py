"""RTL tests of the voice detector (rtl/vd_core.sv), bit for bit against model/vdmodel.py:
the decimator's output, the filter chain's output, every frame's verdict per beam and the
event, and finally every register read back through the bus port.

  python3 -m pytest -q dv/test_vd.py         (make -C voice test)

Verilator (--binary --timing); stimulus and monitors are in dv/tb/vd_tb.sv.
"""
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "model"))
sys.path.insert(0, os.path.join(os.path.dirname(ROOT), "beamformer", "model"))
import vdmodel as V          # noqa: E402
import drone_scene as S      # noqa: E402

BUILD = os.path.join(HERE, "build")
RTL = [os.path.join(ROOT, l.strip()) for l in open(os.path.join(ROOT, "rtl", "vd.f")) if l.strip()]
VCOV = os.environ.get("VD_VCOV") == "1"
A_CTRL, A_CFG, A_EN, A_EVENT, A_FRAMES = 0x00, 0x01, 0x02, 0x03, 0x04


def build():
    obj = os.path.join(BUILD, "obj" + ("_cov" if VCOV else ""))
    exe = os.path.join(obj, "Vvd_tb")
    srcs = RTL + [os.path.join(HERE, "tb", "vd_tb.sv"), os.path.join(ROOT, "rtl", "vd_cfg.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    extra = ["--coverage-line", "--coverage-toggle", "--coverage-underscore"] if VCOV else []
    cmd = ["verilator", "--binary", "--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal",
           "-Wno-lint", "-Wno-style", "-I" + os.path.join(ROOT, "rtl"), "--top-module", "vd_tb",
           "--Mdir", obj, "-o", "Vvd_tb",
           '-GDELAY_INIT="%s"' % os.path.join(ROOT, "mem", "vd_delay.hex"),
           '-GDEC_INIT="%s"' % os.path.join(ROOT, "mem", "vd_dec.hex")] + extra + srcs[:-1]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def cfg_word(thr, rho, k, rise):
    return thr | (rho << 8) | (k << 16) | (rise << 24)


def writes_for(sched=None, cfg_at=None, on_at=None, extra=()):
    """[(12.2 kHz sample, word address, data)] for the testbench, in sample order."""
    w = []
    for j, (en, cs) in sorted((sched or {}).items()):
        for k in range(16):
            w.append((j, 0x10 + k, cs[k] & 0xFFFFFFFF))
        w.append((j, A_EN, en))
    for f, (thr, rho, k, rise, lm) in sorted((cfg_at or {}).items()):
        j = (f + 1) << V.FRAME_LOG2
        w.append((j, A_CFG, cfg_word(thr, rho, k, rise)))
        for i in range(4):
            w.append((j, 0x08 + i, (lm >> (32 * i)) & 0xFFFFFFFF))
    for j, on in on_at or []:
        w.append((j, A_CTRL, on))
    w += list(extra)
    return sorted(w, key=lambda t: t[0])


def simulate(name, mic, writes=(), gap=1024):
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    fm = os.path.join(out, "mic.hex")
    with open(fm, "w") as f:
        for row in np.asarray(mic, dtype=np.int64):
            f.write(" ".join("%04x" % (int(v) & 0xFFFF) for v in row) + "\n")
    fw = os.path.join(out, "wr.txt")
    with open(fw, "w") as f:
        for j, a, d in writes:
            f.write("%d %x %x\n" % (j, a, d & 0xFFFFFFFF))
    args = [build(), "+mic=" + fm, "+out=" + out, "+wr=" + fw, "+gap=%d" % gap]
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args.append("+verilator+coverage+file+" + os.path.join(BUILD, "cov", name + ".dat"))
    r = subprocess.run(args, capture_output=True, text=True)
    assert r.returncode == 0 and "Error" not in r.stdout + r.stderr, r.stdout[-2000:] + r.stderr[-2000:]

    def rows(fn):
        return [l.split() for l in open(os.path.join(out, fn)) if l.strip()]
    res = {}
    for key, fn in (("dec", "dec.txt"), ("filt", "filt.txt")):
        rr = rows(fn)
        n = max(int(r[0]) for r in rr) + 1 if rr else 0
        a = np.zeros((n, V.NBEAM), dtype=np.int64)
        seen = np.zeros((n, V.NBEAM), dtype=bool)
        for j, b, v in rr:
            a[int(j), int(b)] = int(v)
            seen[int(j), int(b)] = True
        assert seen.all(), key + ": a sample/beam missing"
        res[key] = a
    res["frames"] = [[int(v) for v in r[1:]] for r in rows("frames.txt")]
    res["regs"] = [int(r[0], 16) for r in rows("regs.txt")]
    return res


def frame_row(fr, seq):
    row = [seq & 0xFF, seq, fr["det"], fr["best"], fr["cnt"], fr["lag"]]
    for bd in fr["beams"]:
        row += [bd["E"], bd["N"], bd["snr"], bd["voiced"], bd["speech"], bd["lag"], bd["hist"]]
    return row


def check(name, r, m, hw):
    n = hw["dec"].shape[0]
    assert n >= m["dec"].shape[0] - 1
    n = min(n, m["dec"].shape[0])
    np.testing.assert_array_equal(hw["dec"][:n], m["dec"][:n], err_msg=name + ": decimator")
    np.testing.assert_array_equal(hw["filt"][:n], m["filt"][:n], err_msg=name + ": filters")
    exp = [frame_row(fr, i + 1) for i, fr in enumerate(m["frames"])]
    got = hw["frames"]
    assert len(got) == len(exp), "%s: %d frames judged, model %d" % (name, len(got), len(exp))
    for i, (g, e) in enumerate(zip(got, exp)):
        assert g == e, "%s: frame %d\n hw    %s\n model %s" % (name, i, g, e)


def check_regs(hw, m, cfg, en, cs, lm, on=1):
    regs = hw["regs"]
    thr, rho, k, rise = cfg
    assert regs[A_CTRL] == (V.NBEAM << 8) | on
    assert regs[A_CFG] == cfg_word(thr, rho, k, rise)
    assert regs[A_EN] == en
    assert regs[A_FRAMES] == len(m["frames"])
    fr = m["frames"][-1]
    assert regs[A_EVENT] == V.event_word(fr, len(m["frames"]))
    for i in range(4):
        assert regs[0x08 + i] == (lm >> (32 * i)) & 0xFFFFFFFF
    for kk in range(16):
        assert regs[0x10 + kk] == cs[kk] & 0xFFFFFFFF
    for b in range(V.NBEAM):
        bd = fr["beams"][b]
        assert regs[0x40 + 4 * b:0x44 + 4 * b] == [bd["E"], bd["N"], V.beam_word(bd), bd["hist"]]
    for a in list(range(5, 8)) + list(range(0x0C, 0x10)) + list(range(0x20, 0x40)) + \
            list(range(0x40 + 4 * V.NBEAM, 0x80)):
        assert regs[a] == 0, "register %#x reads %#x" % (a, regs[a])


def esc_plan(sc, n12):
    sched = V.schedule_from_esc(sc["esc"], n12)
    cfg = {}
    last = None
    for i, rpm in sc["esc"]:
        f = ((i // V.DEC + 1) >> V.FRAME_LOG2)
        lm = V.plan_lagmask(rpm)
        if lm != last:
            cfg[f] = (V.THR_DEF, V.RHO_DEF, V.K_DEF, V.RISE_DEF, lm)
            last = lm
    return sched, cfg


def run_case(name, sc, cfg_at=None, sched=None, on_at=None, gap=1024):
    mic = sc["mic"]
    m = V.run(mic, sched=sched, cfg_at=cfg_at, on_at=on_at)
    hw = simulate(name, mic, writes_for(sched, cfg_at, on_at), gap=gap)
    check(name, None, m, hw)
    return m, hw


# ---- tests -----------------------------------------------------------------------------------
def test_shout_under_rotors():
    """A loud shout from 45 degrees right of the nose under hovering rotors, notches and lag
    masks following the reported RPM: the event goes up while the person calls."""
    sc = S.scene(1.6, voice_db=96, az=45, off=40, seed=11, voice_start=0.3)
    sched, cfg = esc_plan(sc, sc["mic"].shape[0] // 4)
    m, hw = run_case("shout", sc, cfg, sched)
    assert any(fr["det"] for fr in m["frames"]), "the model never detected the shout"
    en, cs = sched[max(sched)]
    lm = cfg[max(cfg)][4]
    check_regs(hw, m, (V.THR_DEF, V.RHO_DEF, V.K_DEF, V.RISE_DEF), en, cs, lm)


def test_rotors_manoeuvring():
    """Rotors only, the drone manoeuvring (RPM steps): nothing detected."""
    sc = S.scene(1.4, None, seed=12, manoeuvre=True)
    sched, cfg = esc_plan(sc, sc["mic"].shape[0] // 4)
    m, _ = run_case("manoeuvre", sc, cfg, sched)
    assert not any(fr["det"] for fr in m["frames"])


def test_clean_voice_all_directions():
    """No rotors: a voice alone from straight down, then as a second source swept round,
    sensitive settings (K = 1, low thresholds), notches off: every flag and the best-beam
    tie-break get exercised."""
    rng = np.random.default_rng(5)
    n = int(1.4 * S.FS)
    w, _ = S.shout_wave(n, rng, 0.1, None, f0=(120, 400))
    x = S.plane_wave(w * S.lsb_rms(80), 0, 0)
    w2, _ = S.shout_wave(n, rng, 0.2, None, f0=(300, 450))
    x += S.plane_wave(w2 * S.lsb_rms(78), 225, 40)
    x += S.lsb_rms(50) * rng.standard_normal(x.shape)
    import bfmodel as B
    mic = B.dc_block(np.clip(np.round(x), -32768, 32767).astype(np.int64))
    cfg = {0: (8, 40, 1, 3, 0), 30: (0, 0, 0, 0, (1 << 128) - 1), 34: (16, 64, 2, 15, 0xF0F0)}
    run_case("clean", dict(mic=mic), cfg)


def test_saturation_and_notch_edges():
    """Rotors 40 dB too loud (every stage saturates), notches at 0 Hz, Nyquist and +-2.0,
    all sixteen on and off again, CTRL off then on (floors and histories forgotten)."""
    sc = S.scene(1.3, voice_db=110, az=180, off=40, seed=13, rotor_db=120, wash_db=110)
    edges = [32767, -32768, 32768, -32767, 0, 1, -1, 16384, -16384, 131071, -131071, 23170,
             -23170, 30000, -30000, 100]
    sched = {0: (0xFFFF, edges), 300: (0x5A5A, edges[::-1]), 2000: (0, edges)}
    on_at = [(1500, 0), (1800, 1), (3000, 0), (3290, 1)]
    run_case("sat", sc, sched=sched, on_at=on_at)


def test_board_rate():
    """Samples at the board's real rate (2048 clocks apart): the same answers."""
    sc = S.scene(0.8, voice_db=96, az=270, off=0, seed=14, voice_start=0.2)
    sched, cfg = esc_plan(sc, sc["mic"].shape[0] // 4)
    run_case("board_rate", sc, cfg, sched, gap=2048)

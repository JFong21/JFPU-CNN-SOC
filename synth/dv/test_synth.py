"""Tests for the synthesizer: the model on its own, then the RTL bit exact against it.

  python3 -m pytest -q dv/test_synth.py          (make -C synth test)

Simulator: Verilator (--binary --timing). Stimulus and logs are in dv/tb/*.sv; the checks are
here. Every RTL test compares integers with model/symodel.py: the engine's samples, the keyboard
bytes and events, the audio pin's bits.
"""
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(ROOT, "model"))
import symodel as M        # noqa: E402

BUILD = os.path.join(HERE, "build")
MEM = os.path.join(ROOT, "mem")
SPMEM = os.path.join(REPO, "spectro", "mem")
RTL = [os.path.join(ROOT, l.strip()) for l in open(os.path.join(ROOT, "rtl", "sy.f")) if l.strip()]
VFLAGS = ["--timing", "--timescale", "1ns/1ps", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint", "-Wno-style",
          "-I" + os.path.join(ROOT, "rtl"), "-I" + os.path.join(REPO, "spectro", "rtl")]


def _rtl(*names):
    return [os.path.join(ROOT, "rtl", n) for n in names]


def _build(name, top, srcs, params=(), jobs=True):
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    os.makedirs(obj, exist_ok=True)
    flags = VFLAGS if jobs else [f for f in VFLAGS if f not in ("-j", "0")]
    cmd = (["verilator", "--binary"] + flags + ["--top-module", top, "--Mdir", obj, "-o", "V" + top]
           + list(params) + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def _run(exe, name, args):
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    subprocess.run([exe] + [a.replace("@OUT", out) for a in args], check=True,
                   stdout=subprocess.DEVNULL, cwd=out)
    return out


# ---------------------------------------------------------------------------------------------
# engine scenarios: (events {sample: event}, switch changes {sample: sw}, samples)
# ---------------------------------------------------------------------------------------------
def SW(wave=0, env=0, cut=0, res=0, fenv=0, vol=0, zoom=0, alias=0):
    return wave | env << 3 | cut << 5 | res << 9 | fenv << 11 | vol << 12 | zoom << 14 | alias << 15


def on(k, n):
    return (M.EV_ON, k, n)


def off(k):
    return (M.EV_OFF, k, 0)


def chord(t0, keys, base=48, gap=7):
    return {t0 + i * gap: on(k, base + M.KEY_OFS[k]) for i, k in enumerate(keys)}


def scen_waves():
    """Every waveform and envelope, with and without the filter: a 3-note chord per setting."""
    ev, sws, t = {}, {}, 0
    for wave in range(8):
        for env in range(4):
            cut = (wave * 4 + env) % 16
            sws[t] = SW(wave, env, cut, res=(wave + env) % 4, fenv=env & 1, vol=env % 3)
            ev.update(chord(t + 3, [0, 4, 7 + wave]))
            ev.update({t + 900 + 3 * i: off(k) for i, k in enumerate([0, 4, 7 + wave])})
            t += 1500
    return ev, sws, t


def scen_steal():
    """20 notes on (more than 16 voices): the quietest are stolen; retrigger of a held key; a
    sustain pedal holding released notes; panic."""
    ev = {}
    t = 0
    for k in range(20):
        ev[t] = on(k, 40 + 2 * k)
        t += 40
    for k in range(0, 20, 3):
        ev[t] = off(k)
        t += 5
    ev[t] = on(2, 70); t += 30                                # retrigger a sounding key
    ev[t] = (M.EV_PDOWN, 0, 0); t += 20
    for k in range(1, 20, 3):
        ev[t] = off(k); t += 5
    ev[t] = on(30, 90); t += 400
    ev[t] = (M.EV_PUP, 0, 0); t += 300
    ev[t] = on(31, 91); t += 50
    ev[t] = (M.EV_PANIC, 0, 0); t += 2500
    return ev, {0: SW(wave=2, env=2, cut=3, res=2)}, t


def scen_alias():
    """High saw and square notes with PolyBLEP on and off, loud: clipping."""
    ev = {0: on(0, 96), 5: on(1, 103), 10: on(2, 108)}
    sws = {0: SW(wave=2, vol=1), 2000: SW(wave=2, vol=1, alias=1), 4000: SW(wave=3, vol=1),
           6000: SW(wave=4, vol=1, alias=1), 8000: SW(wave=4, vol=1)}
    for i in range(3, 16):
        ev[9000 + 3 * i] = on(i, 60 + i)
    return ev, sws, 11000


def scen_full16():
    """All 16 voices at once on the slowest paths (FM, square), filter with envelope and
    resonance: the engine's clock budget per sample."""
    ev = {i: on(i, 50 + i) for i in range(16)}
    ev[3000] = (M.EV_PANIC, 0, 0)
    sws = {0: SW(wave=7, env=0, cut=5, res=3, fenv=1, vol=2),
           1500: SW(wave=3, env=0, cut=5, res=3, fenv=1, vol=2)}
    return ev, sws, 3500


def model_engine(ev, sws, n):
    return M.run(n, ev, sw_changes=sws)


def write_stim(path, ev, sws, n):
    acts = [(t, "E %d %d %d" % e) for t, e in ev.items()] + [(t, "W %d" % s) for t, s in sws.items()]
    acts.sort(key=lambda a: (a[0], a[1][0] != "W"))
    with open(path, "w") as f:
        f.write("N %d\n" % n)
        for t, a in acts:
            f.write("%d %s\n" % (t, a))


def read_log(path):
    s, tk, z = [], [], None
    for line in open(path):
        p = line.split()
        if p[0] == "S":
            s.append(int(p[1]))
        elif p[0] == "T":
            tk.append(int(p[1]))
        elif p[0] == "Z":
            z = list(map(int, p[1:]))
    return np.array(s), tk, z


def build_engine():
    srcs = _rtl("sy_pkg.sv", "sy_engine.sv") + [os.path.join(HERE, "tb", "sy_engine_tb.sv")]
    return _build("engine", "sy_engine_tb", srcs, ['-GMEM="%s"' % MEM])


@pytest.mark.parametrize("scen", ["waves", "steal", "alias", "full16"])
def test_engine_bit_exact(scen):
    ev, sws, n = globals()["scen_" + scen]()
    exe = build_engine()
    out = os.path.join(BUILD, "engine_" + scen)
    os.makedirs(out, exist_ok=True)
    write_stim(os.path.join(out, "stim.txt"), ev, sws, n)
    _run(exe, "engine_" + scen, ["+STIM=@OUT/stim.txt", "+OUT=@OUT/log.txt"])
    s, tk, z = read_log(os.path.join(out, "log.txt"))
    ref = model_engine(ev, sws, n)
    assert len(s) == n
    assert tk == sorted(ev), "events taken at the wrong samples"
    bad = np.nonzero(s != ref)[0]
    assert len(bad) == 0, "first mismatch at sample %d: rtl %d model %d" % (bad[0], s[bad[0]], ref[bad[0]])
    assert z[0] == 0 and z[1] == 0, "events lost / overruns: %s" % z
    assert z[2] < 900, "a sample took %d clocks" % z[2]
    assert np.abs(ref).max() > 1000


# ---------------------------------------------------------------------------------------------
# keyboard: PS/2 waveforms -> bytes -> events
# ---------------------------------------------------------------------------------------------
def kbd_script(seed=1):
    """A playing session as scan-code bytes, with typematic repeats, both octave arrows, the
    pedal, Esc, keys the synth ignores, and (as separate actions) line faults."""
    rng = np.random.default_rng(seed)
    acts = []                               # ("F", byte, half_ns, flip) | ("T", bits, half) | ...

    def frame(b, flip=0):
        acts.append(("F", b, int(rng.integers(16_700, 50_000)), flip))
    frame(0xAA)                             # the keyboard's "self test passed"
    held = []
    for step in range(60):
        r = rng.random()
        if r < 0.45 or not held:
            k = int(rng.integers(0, M.NKEYS))
            for _ in range(int(rng.integers(1, 4))):      # typematic: repeats while held
                frame(M.SC_OF_KEY[k])
            held.append(k)
        elif r < 0.8:
            k = held.pop(int(rng.integers(0, len(held))))
            frame(0xF0); frame(M.SC_OF_KEY[k])
        elif r < 0.85:
            frame(0xE0); frame(M.SC_LEFT if rng.random() < 0.5 else M.SC_RIGHT)
            frame(0xE0); frame(0xF0); frame(M.SC_LEFT)
        elif r < 0.9:
            frame(M.SC_SPACE); frame(M.SC_SPACE); frame(0xF0); frame(M.SC_SPACE)
        elif r < 0.93:
            frame(M.SC_ESC); frame(0xF0); frame(M.SC_ESC)
        elif r < 0.96:
            frame(0x12); frame(0xF0); frame(0x12)          # left shift: no event
        else:
            frame(int(rng.integers(0, 256)), flip=1)        # bad parity: dropped
        if rng.random() < 0.1:
            acts.append(("G", int(rng.integers(50, 900))))  # glitch shorter than the filter
        if rng.random() < 0.05:
            acts.append(("T", int(rng.integers(2, 10)), 30_000))   # cut-short frame...
            acts.append(("D", 600))                                  # ...then quiet: resync
    # lost bytes (review 2026-12-27). A release whose F0 is lost leaves its note stuck; Esc
    # frees it and the key plays again on its next press:
    for k in (5, 6):
        frame(0xF0); frame(M.SC_OF_KEY[k])  # start from keys not held
    frame(M.SC_OF_KEY[5])
    frame(0xF0, flip=1); frame(M.SC_OF_KEY[5])          # F0 lost: the release reads as a repeat
    frame(M.SC_ESC); frame(0xF0); frame(M.SC_ESC)
    frame(M.SC_OF_KEY[5]); frame(0xF0); frame(M.SC_OF_KEY[5])
    # a lost byte after F0 drops the prefix, so the next press still counts as a press:
    frame(0xF0); frame(0x12, flip=1); frame(M.SC_OF_KEY[6])
    frame(0xF0); acts.append(("T", 5, 30_000)); acts.append(("D", 600)); frame(M.SC_OF_KEY[6])
    frame(0xF0); frame(M.SC_OF_KEY[6])
    for _ in range(3):
        frame(0xE0); frame(M.SC_RIGHT)      # octave up past the top: stays at OCT_MAX
    for _ in range(9):
        frame(0xE0); frame(M.SC_RIGHT)
    k = 36
    frame(0xF0); frame(M.SC_OF_KEY[k])      # let go first, in case it's still held
    frame(M.SC_OF_KEY[k]); frame(0xF0); frame(M.SC_OF_KEY[k])
    for _ in range(8):
        frame(0xE0); frame(M.SC_LEFT)
    frame(M.SC_OF_KEY[0])
    return acts


def kbd_model(acts):
    keys = M.Keys()
    good, errs, ev = [], 0, []
    for a in acts:
        if a[0] == "F":
            if a[3]:
                errs += 1
                keys.error()
            else:
                good.append(a[1])
                ev += keys.byte(a[1])
        elif a[0] == "T":                   # cut short: the timeout drops it and flags it
            errs += 1
            keys.error()
    return good, errs, ev, keys.octave


def test_keyboard_rtl():
    acts = kbd_script()
    srcs = _rtl("sy_pkg.sv", "sy_ps2.sv", "sy_keys.sv") + [os.path.join(HERE, "tb", "sy_kbd_tb.sv")]
    exe = _build("kbd", "sy_kbd_tb", srcs, ['-GMEM="%s"' % MEM])
    out = os.path.join(BUILD, "kbd")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "stim.txt"), "w") as f:
        for a in acts:
            f.write(" ".join(str(x) for x in a) + "\n")
    _run(exe, "kbd", ["+STIM=@OUT/stim.txt", "+OUT=@OUT/log.txt"])
    good, errs, ev, octave = kbd_model(acts)
    ys, xs, es, oc = [], 0, [], None
    for line in open(os.path.join(out, "log.txt")):
        p = line.split()
        if p[0] == "Y":
            ys.append(int(p[1]))
        elif p[0] == "X":
            xs += 1
        elif p[0] == "E":
            es.append(tuple(map(int, p[1:])))
        elif p[0] == "O":
            oc = int(p[1])
    assert ys == good
    assert xs == errs
    assert es == [tuple(e) for e in ev]
    assert oc == octave
    kinds = {e[0] for e in ev}
    assert kinds == {M.EV_ON, M.EV_OFF, M.EV_PDOWN, M.EV_PUP, M.EV_PANIC}
    assert any(e[0] == M.EV_ON and e[2] == 12 * (M.OCT_MAX + 1) + 31 for e in ev)   # top note


def test_keys_model_rules():
    k = M.Keys()
    z = M.SC_OF_KEY[0]
    assert k.byte(z) == [(M.EV_ON, 0, 48)]
    assert k.byte(z) == []                                   # typematic repeat
    assert k.byte(0xF0) == [] and k.byte(z) == [(M.EV_OFF, 0, 0)]
    assert k.byte(0xF0) == [] and k.byte(z) == []            # release of a key not held
    k.byte(0xE0); k.byte(M.SC_LEFT)
    assert k.byte(M.SC_OF_KEY[29]) == [(M.EV_ON, 29, 36 + 24)]       # I: C two octaves up
    k.byte(0xE0); k.byte(0xF0); k.byte(M.SC_LEFT)            # arrow release: nothing
    assert k.octave == 2
    assert k.byte(M.SC_SPACE) == [(M.EV_PDOWN, 0, 0)] and k.byte(M.SC_SPACE) == []
    assert k.byte(M.SC_ESC) == [(M.EV_PANIC, 0, 0)]
    # Esc forgets held keys: a note stuck by a lost F0 plays again on its next press
    assert k.byte(z) == [(M.EV_ON, 0, 36)] and k.byte(z) == []     # held (octave 2)
    assert k.byte(M.SC_ESC) == [(M.EV_PANIC, 0, 0)]
    assert k.byte(z) == [(M.EV_ON, 0, 36)]
    # a lost frame drops a pending F0: the next press is a press, not a release
    k.byte(0xF0); k.error()
    assert k.byte(M.SC_OF_KEY[1]) == [(M.EV_ON, 1, 37)]


# ---------------------------------------------------------------------------------------------
# audio out: interpolation + delta-sigma
# ---------------------------------------------------------------------------------------------
def test_out_bit_exact():
    rng = np.random.default_rng(3)
    n = 3000
    t = np.arange(n)
    y = (20000 * np.sin(2 * np.pi * 1000 * t / M.FS)).astype(np.int64)
    y[1000:1100] = M.OUT_LIM                                  # held at the limits
    y[1100:1200] = -M.OUT_LIM
    y[2000:] = rng.integers(-M.OUT_LIM, M.OUT_LIM + 1, n - 2000)   # full-scale noise
    srcs = _rtl("sy_pkg.sv", "sy_out.sv") + [os.path.join(HERE, "tb", "sy_out_tb.sv")]
    exe = _build("out", "sy_out_tb", srcs)
    out = os.path.join(BUILD, "out")
    os.makedirs(out, exist_ok=True)
    np.savetxt(os.path.join(out, "in.txt"), y, fmt="%d")
    _run(exe, "out", ["+IN=@OUT/in.txt", "+OUT=@OUT/log.txt"])
    bits = "".join(l.split()[1] for l in open(os.path.join(out, "log.txt")))
    rtl = np.array([int(c) for c in bits], dtype=np.uint8)
    ref = M.interp_ds(y)
    assert len(rtl) >= len(ref)
    bad = np.nonzero(rtl[:len(ref)] != ref)[0]
    assert len(bad) == 0, "first mismatch at step %d" % bad[0]


# ---------------------------------------------------------------------------------------------
# the board top: keyboard pins -> audio pin
# ---------------------------------------------------------------------------------------------
HALF = 30_000                                # PS/2 half clock period, ns (16.7 kHz)


def song_actions(notes, sws=(), tail_ms=300):
    """notes: (key char, start ms, length ms); sws: (ms, sw). -> board tb actions in time order.
    Each PS/2 byte takes 22 half periods (0.66 ms) plus a gap, so events land a little late."""
    evs = []
    for ch, t0, ln in notes:
        k = M.KEY_OF_CHAR[ch]
        evs.append((t0, [M.SC_OF_KEY[k]]))
        evs.append((t0 + ln, [0xF0, M.SC_OF_KEY[k]]))
    for t0, s in sws:
        evs.append((t0, ("W", s)))
    evs.sort(key=lambda e: e[0])
    acts, now = [], 0.0
    byte_ms = 24 * HALF / 1e6
    for t0, what in evs:
        if t0 > now:
            acts.append(("D", int(round((t0 - now) * 1000))))
            now = t0
        if isinstance(what, tuple):
            acts.append(what)
        else:
            for b in what:
                acts.append(("F", b, HALF, 0))
                now += byte_ms
    acts.append(("R", tail_ms * 1000))
    return acts


def build_board():
    srcs = RTL + [os.path.join(ROOT, "board", "nexys_a7_synth_top.sv"),
                  os.path.join(HERE, "tb", "sy_board_tb.sv")]
    return _build("board", "sy_board_tb", srcs, ['-GMEM="%s"' % MEM, '-GSPMEM="%s"' % SPMEM],
                  jobs=False)      # Verilator 5.020 "destroy locked Thread Pool" with -j 0 here


def board_run(name, acts):
    """Runs the board tb and checks it against the model end to end. Returns (samples, pins)."""
    exe = build_board()
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "stim.txt"), "w") as f:
        for a in acts:
            f.write(" ".join(str(x) for x in a) + "\n")
    _run(exe, name, ["+STIM=@OUT/stim.txt", "+OUT=@OUT"])
    S, T, W = [], {}, {}
    for line in open(os.path.join(out, "log.txt")):
        p = line.split()
        if p[0] == "S":
            S.append(int(p[1]))
        elif p[0] == "T":
            T[int(p[1])] = tuple(map(int, p[2:]))
        elif p[0] == "W":
            W[int(p[1])] = int(p[2])
    S = np.array(S)
    # 1. events: the keyboard model on the bytes sent, in order
    keys = M.Keys()
    exp = [e for a in acts if a[0] == "F" and not a[3] for e in keys.byte(a[1])]
    assert [T[t] for t in sorted(T)] == [tuple(e) for e in exp]
    # 2. every sample, with the events at the samples they were applied and the switches
    ref = M.run(len(S), T, sw_changes=W)
    bad = np.nonzero(S != ref)[0]
    assert len(bad) == 0, "first sample mismatch at %d" % bad[0]
    # 3. the audio pin
    lines = [l.strip() for l in open(os.path.join(out, "pins.txt"))]
    pins = np.array([int(c) for c in "".join(lines)], dtype=np.uint8)
    dsr = M.interp_ds(S)
    n = min(len(pins), len(dsr))
    assert n >= 32 * len(S)
    badp = np.nonzero(pins[:n] != dsr[:n])[0]
    assert len(badp) == 0, "first pin mismatch at step %d" % badp[0]
    end = {}
    for line in open(os.path.join(out, "end.txt")):
        p = line.split()
        end.setdefault(p[0], []).append(list(map(int, p[1:])))
    return S, pins, end, keys, exp


def write_wav(path, x, fs=48000):
    import wave
    x = np.asarray(x, dtype=np.float64)
    x = x / max(1e-9, np.abs(x).max()) * 0.9
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(fs)
        w.writeframes((x * 32767).astype("<i2").tobytes())


SEG_NAME = [0x39, 0x39, 0x5E, 0x5E, 0x79, 0x71, 0x71, 0x3D, 0x3D, 0x77, 0x77, 0x7C]
SEG_HEX = [0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F]


def test_board_keyboard_to_jack():
    """Type a short phrase on the keyboard pins with a switch change: events, samples and the
    audio pin bit exact with the model; LEDs, display and VGA alive."""
    notes = [("z", 5, 120), ("c", 60, 120), ("b", 110, 160), ("q", 170, 250), ("e", 175, 250),
             ("t", 180, 250), ("i", 330, 120)]
    sws = [(0, M.W_SAW | 1 << 3 | 4 << 5 | 1 << 9 | 1 << 11), (200, M.W_FM1 | 3 << 3)]
    acts = song_actions(notes, sws, tail_ms=120)
    S, pins, end, keys, ev = board_run("board_phrase", acts)
    write_wav(os.path.join(BUILD, "board_phrase", "phrase.wav"), M.analog(pins))
    # LEDs = voices still sounding in the model
    s = M.Synth()
    log = {}
    for line in open(os.path.join(BUILD, "board_phrase", "log.txt")):
        p = line.split()
        if p[0] in "TW":
            log.setdefault(int(p[1]), {})[p[0]] = tuple(map(int, p[2:]))
    sw = 0
    for t in range(len(S)):
        if "W" in log.get(t, {}):
            sw = log[t]["W"][0]
        s.step(sw, log.get(t, {}).get("T"))
    act = sum(1 << v for v in range(M.NV) if s.stage[v] != M.ST_IDLE)
    assert end["L"][0][0] == act and act != 0
    # display: last note (i = C5, MIDI 72), octave setting 3, voice count
    last = [e for e in ev if e[0] == M.EV_ON][-1][2]
    dig = {d: p for d, p in end["G"]}
    assert dig[7] == SEG_NAME[last % 12]
    assert dig[6] == SEG_HEX[last // 12 - 1]
    assert dig[4] == SEG_HEX[M.OCT_DEF]
    nv = bin(act).count("1")
    assert dig[0] == SEG_HEX[nv % 10]
    vs, hs = end["V"][0]
    assert vs >= 20 and hs >= 10000


# ---------------------------------------------------------------------------------------------
# model sanity, sound-quality floors, generated files, lint
# ---------------------------------------------------------------------------------------------
def test_quality_floors():
    """The numbers docs/quality.md reports, held to floors so a change can't quietly lose them."""
    import quality as Q
    p = Q.pitch()
    assert p["table_max_cents"] < 0.01
    assert all(abs(v["cents"]) < 0.05 for v in p["measured"].values())
    for n in (84, 96):
        plain = Q.alias_ratio(Q.tone(n, M.W_SAW, aa=False, secs=0.3)[2000:], M.note_freq(n))[0]
        blep = Q.alias_ratio(Q.tone(n, M.W_SAW, aa=True, secs=0.3)[2000:], M.note_freq(n))[0]
        assert blep < plain - 15 and blep < -30
    o = Q.output_chain()
    assert o["digital_thdn_db"] > 85 and o["pin_snr_db"] > 55 and o["image_db_pin"] < -30


def test_filter_stable_at_limits():
    """Highest cutoff with the envelope opening it fully and the most resonance, square wave at
    full level: the filter states stay inside their clamps (no runaway)."""
    s = M.Synth()
    sw = SW(wave=M.W_SQR, env=0, cut=1, res=3, fenv=1, vol=1)
    peak = 0
    for t in range(20000):
        s.step(sw, on(0, 100) if t == 0 else None)
        peak = max(peak, abs(s.low[0]), abs(s.band[0]))
    assert peak < (1 << (M.ST_W - 1)) - 1


def test_gen_current(tmp_path):
    """mem/*.hex and rtl/sy_cfg.svh are what model/gen.py writes now."""
    import filecmp
    import shutil
    work = tmp_path / "synth"
    shutil.copytree(os.path.join(ROOT, "model"), work / "model")
    (work / "rtl").mkdir()
    (work / "mem").mkdir()
    subprocess.run([sys.executable, "gen.py"], cwd=work / "model", check=True)
    for f in os.listdir(work / "mem"):
        assert filecmp.cmp(work / "mem" / f, os.path.join(MEM, f), shallow=False), f
    assert filecmp.cmp(work / "rtl" / "sy_cfg.svh", os.path.join(ROOT, "rtl", "sy_cfg.svh"),
                       shallow=False)


def test_lint():
    subprocess.run(["make", "-C", ROOT, "lint"], check=True, stdout=subprocess.DEVNULL)

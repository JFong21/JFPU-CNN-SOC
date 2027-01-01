"""The recognizer RTL against the bit-exact model (songid/model/si_model.py):
  * si_engine alone: every pair it hands the matcher, every result, the spectrogram memory with
    its peak marks, the vote bars, over clips in and out of the library, with noise, a
    configuration change, a clip cut without a result, clips too short for one frame, samples
    arriving slowly and as fast as the engine takes them
  * si_core with the VGA output: the result, the columns, and a whole VGA frame off the pins ==
    the model's picture
  * si_core from the microphone pin: PDM bits of a song -> the beamformer front end -> the /3
    decimator (== M.mic_chain sample for sample) -> clips of win frames (== the model's results)
    (make -C songid test)"""
import os
import sys

import numpy as np

import sidv as V

M, S = V.M, V.S
ENG_KEYS = ["match", "s1", "c1", "s2", "c2", "off", "secs", "frames", "peaks", "pairs", "hits", "votes"]


def core_exe():
    return V.build("si_core_tb", V.BF + V.core_srcs() + [os.path.join(V.TB, "si_core_tb.sv")], tag="core",
                   defines=["BF_NMIC_OVERRIDE=2"])


def test_engine():
    lib = V.make_lib([1, 2, 3, 4])
    fs = int(M.FS)
    cfg2 = dict(thr=140, minv=10, margin=6, dfloor=100, dshift=3, nsongs=4, win=320)
    # (items for the tb, report, samples or None for a configuration change)
    clips = [(1, V.clip_of(V.song(2), 25 * fs, 5 * fs, 0.5)),
             (3, V.clip_of(V.song(4), 500000, 7 * fs, 0.5, snr=5, seed=1)),
             (1, V.clip_of(V.song(9), 100000, 5 * fs, 0.5)),
             ("G", cfg2),
             (1, V.clip_of(V.song(1), 300000, 300, 1.0)),          # no whole frame
             (1, V.clip_of(V.song(3), 80 * fs, 4 * fs, 0.5)),       # the new configuration applies
             (0, V.clip_of(V.song(1), 700000, 3 * fs, 0.5)),       # cut without a result
             (1, np.zeros(0, np.int64)),                           # empty
             (1, V.clip_of(V.song(1), 600000, 12 * fs, 0.5))]      # wraps the 320 screen columns
    items = [("W",) + t for t in V.lib_writes(lib)]
    e = M.Engine(lib)
    want, pairs = [], []
    seq = 0
    for k, c in clips:
        if k == "G":
            items.append(("G", c))
            e.set_cfg(**dict(M.CFG_DEF, **c))
            continue
        seq += 1
        pace = 3 if seq == 2 else 1
        rep = 0 if k == 0 else 1
        items += [("A", pace, c), ("X", rep, 0, seq)]
        r = e.clip(c, report=bool(rep))
        pairs += list(zip([int(q) for q in r["keys"]], [int(q) for q in r["t1"]]))
        want.append((seq, rep, r))
    d = os.path.join(V.BUILD, "engine")
    os.makedirs(d, exist_ok=True)
    V.write_engine_stim(os.path.join(d, "stim.txt"), items)
    exe = V.build("si_engine_tb", V.BF + V.core_srcs() + [os.path.join(V.TB, "si_engine_tb.sv")],
                  defines=["BF_NMIC_OVERRIDE=2"])
    V.run(exe, "engine", ["+in=stim.txt", "+out=out.txt"])
    o = V.parse_engine(os.path.join(d, "out.txt"))
    assert o["P"] == pairs, (len(o["P"]), len(pairs))
    got = {r["seq"]: r for r in o["R"]}
    for seq, rep, r in want:
        g = got[seq]
        assert g["rep"] == rep
        assert all(g[k] == int(r[k]) for k in ENG_KEYS), (seq, {k: (g[k], int(r[k])) for k in ENG_KEYS})
    assert want[0][2]["match"] and want[0][2]["s1"] == 1 and want[1][2]["match"] and want[1][2]["s1"] == 3
    assert not want[2][2]["match"] and want[4][2]["match"] and want[4][2]["s1"] == 2
    assert o["D"] == e.dcol and (o["C"] == e.ram).all()
    assert o["B"] == [int(v) for v in e.last["best"]]


def test_core_vga():
    """a clip through si_core; the result, the columns and one VGA frame == the model's"""
    lib = V.make_lib([1, 2, 3, 4])
    items = [("W",) + t for t in V.lib_writes(lib)] + [("G", dict(nsongs=4))]
    items += [("A", 1, V.clip_of(V.song(4), 500000, int(7 * M.FS), snr=5)), ("X", 1, 3)]
    d = os.path.join(V.BUILD, "core_vga")
    os.makedirs(d, exist_ok=True)
    V.write_core_stim(os.path.join(d, "stim.txt"), items)
    V.run(core_exe(), "core_vga", ["+in=stim.txt", "+out=out.txt", "+vga", "+cols"])
    o = V.parse_core(os.path.join(d, "out.txt"))
    cm = V.CoreModel(lib)
    for it in items:
        cm.apply(it)
    r = o["R"][-1]
    assert all(r[k] == int(cm.res[k]) for k in ENG_KEYS) and r["match"] and r["s1"] == 3
    assert (o["C"] == cm.e.ram).all()
    scr = cm.screen()
    assert o["V"] is not None
    diff = scr != o["V"]
    assert diff.sum() == 0, np.argwhere(diff)[:10]
    try:
        from PIL import Image
        a = o["V"]
        Image.fromarray(np.stack([((a >> s) & 15) * 17 for s in (8, 4, 0)], -1).astype(np.uint8)).save(
            os.path.join(d, "vga.png"))
    except ImportError:
        pass


def test_core_mic():
    """3.5 s of a song as PDM bits on the microphone pin (the other half of the clock silent), the
    microphone as the source with clips of 40 frames: the 8.14 kHz samples and every clip's result
    == the model"""
    lib = V.make_lib([1, 2])
    fsm = 48828.125
    sig = S.song(2, 4.5, fs=fsm)[int(1.0 * fsm):]
    bits = V.mic_bits(sig, fsm)
    items = [("W",) + t for t in V.lib_writes(lib)] + [("G", dict(win=40, nsongs=2)), ("M", 1, 1), ("B", bits)]
    d = os.path.join(V.BUILD, "core_mic")
    os.makedirs(d, exist_ok=True)
    V.write_core_stim(os.path.join(d, "stim.txt"), items)
    V.run(core_exe(), "core_mic", ["+in=stim.txt", "+out=out.txt"])
    o = V.parse_core(os.path.join(d, "out.txt"))
    # PDM frames before the first bit of ours (the pin read 0): the testbench counts the frames
    # pdm_rx handed out when it starts driving the pin; whether the frame being sampled then is
    # counted depends on where in pdm_rx's 32-clock period the first bit lands, so the model is
    # lined up by trying that frame both ways: exactly one must give every sample
    m = np.array(o["m"], np.int64)
    fits = []
    for pre in (o["b"][0] - 1, o["b"][0]):
        ms = M.mic_chain(np.vstack([np.zeros((pre, 2), np.int64), bits]), 1)
        n = min(len(m), len(ms))
        if (m[:n] == ms[:n]).all():
            fits.append(ms)
    assert len(fits) == 1 and n > 3 * M.FS
    ms = fits[0]
    # the engine's clips start where the microphone became the source
    st = len(m) - o["Q"][0]
    assert o["Q"][1] == 0                # no overruns
    e = M.Engine(lib)
    e.set_cfg(win=40, nsongs=2)
    e.clip(np.zeros(0, np.int64))        # the switch to the microphone cuts once, with no result
    mic = [r for r in o["R"] if r["mic"]]
    assert len(mic) >= 2
    clip = 256 * 41
    for i, r in enumerate(mic):
        rm = e.clip(ms[st + i * clip:st + (i + 1) * clip])
        assert all(r[k] == int(rm[k]) for k in ENG_KEYS), (i, {k: (r[k], int(rm[k])) for k in ENG_KEYS})
    assert sum(r["peaks"] for r in mic) > 0

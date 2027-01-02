"""The whole board top from its pins (nexys_a7_tts_top): keys typed at the PS/2 pins (the USB keyboard
through the board's PS/2 emulation) and at the UART pin, the switches; checked at the audio pin and the
VGA pins against the models, end to end:

  keys -> ui.Kbd -> ui.Editor (bytes, screen ops) -> tts_model.Front (phrases) -> tts_model.render
  (frames, samples, with the frame engine's phrase starts, aborts and switch changes that the RTL logged)
  -> up48 -> symodel.interp_ds (the pin's bits); one VGA frame vs ui.render of ui.Console + the chart.

    python3 -m pytest -q tts/dv/test_board.py        (~10 minutes)
"""
import os

import numpy as np

import ttdv as V
from ttdv import M, G, T
import ui as U

HALF = 30_000                       # PS/2 half clock period, ns


def _build():
    srcs = [os.path.join(V.SY, "sy_pkg.sv")] + V.all_srcs() + \
        [os.path.join(V.SY, "sy_ps2.sv"), os.path.join(V.SY, "sy_out.sv"),
         os.path.join(V.ROOT, "board", "nexys_a7_tts_top.sv"), os.path.join(V.TB, "tt_board_tb.sv")]
    return V.build("tt_board_tb", srcs, tag="board", jobs="0")


def keys_ps2(text):
    return [("K", b, HALF) for b in U.ps2_bytes(text)]


def keys_uart(text):
    return [("U", ord(c)) for c in text]


def run_board(name, acts):
    exe = _build()
    d = os.path.join(V.BUILD, name)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "stim.txt"), "w") as f:
        for a in acts:
            f.write(" ".join(str(x) for x in a) + "\n")
    V.run(exe, name, ["+STIM=stim.txt", "+OUT=."])
    log = {"P": [], "A": [], "W": [], "F": [], "S": [], "O": [], "C": []}
    for line in open(os.path.join(d, "log.txt")):
        p = line.split()
        log[p[0]].append([int(v) for v in p[1:]])
    end = {}
    for line in open(os.path.join(d, "end.txt")):
        p = line.split()
        end[p[0]] = [int(v) for v in p[1:]]
    return d, log, end


def pin_bits(y, pre=16):
    """the audio pin for the 48.8 kHz stream y as tt_synth hands it to sy_out: `pre` steps of zero before
    the first tick (ticks come 1024 clocks into a sample period, steps 31 clocks into each 64); at tick t
    sy_out takes prev = y[t-1], cur = y[t] and makes 32 steps x_k = (prev*32 + k*(cur - prev)) >> 5.
    (symodel.interp_ds is the same with the synthesizer's one-tick-later sample.)"""
    sm = V.symodel()
    ys = np.concatenate([[0], np.asarray(y, dtype=np.int64)])
    k = np.arange(1, 33, dtype=np.int64)
    xs = [np.zeros(pre, dtype=np.int64)] + [(ys[t] * 32 + k * (ys[t + 1] - ys[t])) >> 5 for t in range(len(y))]
    return sm.delta_sigma(np.concatenate(xs))


def model_keys(acts):
    """the ASCII keys in the order the board takes them (UART bytes and PS/2 keys never overlap here),
    with the switches (word, spell) at each key"""
    kb = U.Kbd()
    sw, out = 0, []
    for a in acts:
        if a[0] == "W":
            sw = a[1]
        elif a[0] == "K":
            k = kb.byte(a[1])
            if k is not None:
                out.append((k, sw))
        elif a[0] == "U":
            out.append((a[1], sw))
    return out


def model_front(bytes_):
    """Front on the editor's bytes; 'abort' drops what it holds. -> phrases (in order, each with the
    number of aborts before it), the trace (words)"""
    f = M.Front()
    phr, na = [], 0
    for b in bytes_:
        if b == "abort":
            f.w, f.dg, f.cur, f.words, f.out = [], [], [], [], []
            na += 1
            continue
        f.feed(b)
        for p in f.out:
            phr.append((na, p))
        f.out = []
    return phr, f.trace


def check(d, log, end, acts, final_sw):
    # 1. the editor: bytes into the front end and the screen operations
    ed = U.Editor()
    for k, sw in model_keys(acts):
        ed.key(k, word=bool(sw & 1), spell=bool(sw & 2))
    assert [o[0] for o in log["O"]] == [b for b in ed.out if b != "abort"]
    cops = {"ch": 0, "bs": 1, "nl": 2}
    assert [(o[0], o[1]) if o[0] == 0 else (o[0],) for o in log["C"]] == \
        [(cops[c[0]], c[1]) if c[0] == "ch" else (cops[c[0]],) for c in ed.con]
    # 2. phrases: those the frame engine started are the model front end's, in order; a phrase may be
    #    missing only when an Esc dropped it
    mp, trace = model_front(ed.out)
    started, j = [], 0
    for p in log["P"]:
        toks = [(t & 255, (t >> 9) & 1, (t >> 8) & 1) for t in p[5:]]
        while j < len(mp) and [tuple(x) for x in mp[j][1]["ph"]] != toks:
            assert j + 1 < len(mp) and mp[j + 1][0] > mp[j][0], "phrase %d not in the model's" % len(started)
            j += 1
        assert j < len(mp), "phrase %d not in the model's" % len(started)
        assert mp[j][1]["bt"] == p[3]
        started.append((p[0], mp[j][1], p[5:]))
        j += 1
    # 3. frames and samples, with the RTL's phrase starts, aborts and switch changes
    nfr = len(log["F"])
    live = {w[0]: (w[1], w[2]) for w in log["W"]}
    trace_fr = []
    x, _ = M.render([s[1] for s in started], sched=[s[0] for s in started], frames=nfr,
                    aborts=set(a[0] for a in log["A"]), live=live, trace=trace_fr)
    for k, (fr, got) in enumerate(zip(trace_fr, log["F"])):
        assert [fr[t] for t in M.TRK] == got, "frame %d" % k
    S = np.array([s[0] for s in log["S"]])
    n = min(len(S), len(x))
    assert n >= len(x) - 2 * G.SPF
    bad = np.nonzero(S[:n] != x[:n])[0]
    assert len(bad) == 0, "first sample mismatch at %d" % bad[0]
    # 4. the audio pin: x3, interpolation, delta-sigma
    ref = pin_bits(M.up48(x[:n]))
    pins = np.array([int(c) for c in "".join(l.strip() for l in open(os.path.join(d, "pins.txt")))],
                    dtype=np.uint8)
    m = min(len(pins), len(ref))
    assert m >= len(ref) - 3 * 32 * G.SPF
    badp = np.nonzero(pins[:m] != ref[:m])[0]
    assert len(badp) == 0, "first pin mismatch at step %d" % badp[0]
    # 5. the screen: text (editor ops, the last phrase's phonemes, the status row) and the chart
    con = U.Console()
    for c in ed.con:
        con.op(c)
    if started:
        con.phrase([(t & 255, (t >> 9) & 1, (t >> 8) & 1, (t >> 10) & 1) for t in started[-1][2]])
    spd, f0 = live[max(live)]
    con.status(bool(final_sw & 1), bool(final_sw & 2), spd, f0, len(trace),
               sum(1 for t in trace if t[1] == "T"))
    cols = [U.pack_col(U.chart_col(fr)) for fr in trace_fr]
    vga = np.loadtxt(os.path.join(d, "vga.txt"), dtype=str)
    assert len(vga) == 640 * 480
    # the syncs at the pins put every pixel where the picture does (and 800 x 525 timing, no colour in
    # blanking, counted by the bench from power-up)
    assert end["X"][0] == 0, "%d VGA timing errors at the pins" % end["X"][0]
    assert (vga[:, 4].astype(int) == vga[:, 0].astype(int)).all() and \
        (vga[:, 5].astype(int) == vga[:, 1].astype(int)).all(), "pixel not where the syncs put it"
    assert end["V"][0] >= 2
    got = np.array([int(v, 16) for v in vga[:, 2]]).reshape(480, 640)
    wp = vga[:, 3].astype(int).reshape(480, 640)
    assert not trace_fr[-1]["busy"], "still speaking when the VGA frame was taken"
    img = U.render(con.t, 0, 0, [0] * 640, 639)
    for yy in range(288, 480):
        for xx in range(640):
            w = wp[yy, xx]
            nw = next(k for k in range(nfr, nfr - 640, -1) if (k - 1) % 640 == w)   # writes so far
            slot = (w + 1 + xx) % 640
            k = nw - 1 - ((nw - 1 - slot) % 640)                  # the last write to the slot
            img[yy, xx] = U.pixel_chart(xx, yy, {slot: cols[k] if k >= 0 else 0}, w)
    bad = np.argwhere(got != img)
    assert len(bad) == 0, "first pixel mismatch at (x %d, y %d): rtl %03x model %03x" % (
        bad[0][1], bad[0][0], got[bad[0][0], bad[0][1]], img[bad[0][0], bad[0][1]])
    np.save(os.path.join(d, "vga.npy"), got)
    return x, started, end


def test_board_uart_and_keys():
    """a sentence over the UART, then a question on the keyboard (with a backspace), a switch change
    (faster, higher) between them; audio pin and the VGA frame at the end"""
    acts = keys_uart("Hello world, 42 cats.\r")
    acts += [("D", 300_000), ("W", (3 << 2) | (2 << 4))]
    acts += keys_ps2("Is it blue\bx?")
    acts += [("I", 20_000)]
    d, log, end = run_board("board_mixed", acts)
    x, started, end = check(d, log, end, acts, (3 << 2) | (2 << 4))
    assert len(started) == 3
    assert end["L"][0] & 1 == 0                         # not speaking at the end

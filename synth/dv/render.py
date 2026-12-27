"""Renders a demo tune through the whole board top in simulation: PS/2 key presses on the
keyboard pins -> RTL -> the audio pin's bit stream -> the board's analog filter (model) -> WAV.
The run is also checked bit exact against the model on the way (events, samples, pin bits).

  python3 dv/render.py [out.wav]      (make -C synth render; ~10 min)

Also writes tour.wav next to it: every waveform x envelope, from the model alone (fast).
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import test_synth as T     # noqa: E402
M = T.M

BEAT = 500                                    # ms (120 bpm)
CHORDS = [("C", "zcb"), ("Am", "n,/"), ("F", "vn,"), ("G", "bm.")]
TUNE = ["etit", "piyi", "ryiy", "outw"]       # four notes a bar over each chord


def demo():
    notes, sws = [], []
    t = 0
    # part 1: FM e-piano, chords + tune
    sws.append((0, M.W_FM1 | 1 << 3 | 2 << 12))          # volume soft: 5 voices at once
    for (_, ch), tune in zip(CHORDS, TUNE):
        for c in ch:
            notes.append((c, t, 900))
        for i, c in enumerate(tune):
            notes.append((c, t + i * 250, 220))
        t += 2 * BEAT
    # part 2: saw through the resonant filter that the envelope opens, arpeggios
    sws.append((t, M.W_SAW | 1 << 3 | 7 << 5 | 2 << 9 | 1 << 11))
    for (_, ch), tune in zip(CHORDS, TUNE):
        arp = list(ch) + list(tune[:1]) + list(ch[::-1]) + list(tune[2:3])
        for i, c in enumerate(arp):
            notes.append((c, t + i * 125, 110))
        t += 2 * BEAT
    # part 3: bell
    sws.append((t, M.W_FM2 | 3 << 3 | 2 << 12))
    for i, c in enumerate("ipyi"):
        notes.append((c, t + i * 500, 150))
    for c in "zcbq":
        notes.append((c, t + 2000, 200))
    t += 2000
    return notes, sws, t


def tour():
    """Every waveform with every envelope (a C major chord each), model only."""
    s = M.Synth()
    out, sw = [], 0
    for wave in range(8):
        for env in range(4):
            sw = wave | env << 3 | (0 << 12)
            ev = {0: (M.EV_ON, 0, 48), 1: (M.EV_ON, 4, 52), 2: (M.EV_ON, 7, 55)}
            n = int(1.2 * M.FS)
            for t in range(n):
                e = ev.get(t)
                if t == int(0.6 * M.FS):
                    e = (M.EV_PANIC, 0, 0)
                out.append(s.step(sw, e))
    return np.array(out)


def picture(S, path):
    """Spectrogram of the demo's samples (what the VGA screen would scroll by, roughly)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(10, 4))
    ax.specgram(S.astype(float), NFFT=1024, Fs=M.FS, noverlap=768, cmap="magma", vmin=-40)
    ax.set_ylim(0, 8000)
    ax.set_xlabel("s  (0-4: FM e-piano, 4-8: saw through the resonant filter, 8-: FM bell)")
    ax.set_ylabel("Hz")
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(T.BUILD, "render", "demo.wav")
    notes, sws, t = demo()
    acts = T.song_actions(notes, sws, tail_ms=2500)
    S, pins, end, keys, ev = T.board_run("render", acts)
    T.write_wav(path, M.analog(pins))
    picture(S, os.path.join(T.ROOT, "docs", "img", "demo_spectrogram.png"))
    print("demo: %d samples (%.1f s), %d events, bit exact; %s" % (len(S), len(S) / M.FS, len(ev), path))
    y = tour()
    from scipy import signal
    tp = os.path.join(os.path.dirname(path), "tour.wav")
    T.write_wav(tp, signal.resample_poly(y.astype(float), 3072, 3125))   # 48828.125 -> 48000 Hz
    print("tour:", tp)


if __name__ == "__main__":
    main()

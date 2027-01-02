"""The synthesizer back end alone (tt_synth: coefficient engine, sample engine, x3 interpolator) against
tts_model, sample for sample, with the frames of the model's own frame engine.

    python3 -m pytest -q tts/dv/test_synth.py
"""
import os

import ttdv as V
from ttdv import M


def _run(text, tag, nfr=None, **kw):
    f = M.Front()
    trace = []
    x, dsp = M.render(f.text(text), trace=trace, frames=nfr, **kw)
    d = os.path.join(V.BUILD, tag)
    os.makedirs(d, exist_ok=True)
    open(os.path.join(d, "frames.txt"), "w").write("\n".join(V.frame_line(fr) for fr in trace) + "\n")
    exe = V.build("tt_synth_tb", [os.path.join(V.RTL, "tt_pkg.sv")] +
                  V.rtl("tt_coef.sv", "tt_dsp.sv", "tt_up.sv", "tt_synth.sv") +
                  [os.path.join(V.TB, "tt_synth_tb.sv")], tag="synth")
    V.run(exe, tag, ["+frames=frames.txt", "+n=%d" % len(x)])
    s = [int(v[0]) for v in V.log_lines(d, "S")]
    t = [int(v[0]) for v in V.log_lines(d, "T")]
    return x, dsp, s, t


def test_sentence():
    """a sentence with every kind of phoneme class, the ticks' 48.8 kHz stream too"""
    x, dsp, s, t = _run("The quick brown fox, jumping over lazy dogs. Is it azure?", "synth_sentence")
    assert len(s) == len(x)
    bad = [k for k in range(len(x)) if s[k] != x[k]]
    assert not bad, "first mismatch at sample %d: rtl %d model %d" % (bad[0], s[bad[0]], x[bad[0]])
    y = M.up48(x)
    assert t == y[:len(t)].tolist()

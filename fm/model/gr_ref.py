"""The established software receiver for the comparison: GNU Radio 3.10's stereo FM receiver
(analog.wfm_rcv_pll: quadrature demodulator, pilot PLL, 38 kHz product, 15 kHz audio filters,
de-emphasis) behind a frequency-translating channel filter, fed the same band bytes.

Runs under the Python GNU Radio was built for (Ubuntu 24.04: /usr/bin/python3.12, apt gnuradio):
    python3.12 gr_ref.py band.u8 <offset Hz> <out.npz> [tau_us]
-> out.npz: L, R (32 kHz floats) and mpx (256 kHz, Hz of deviation)

Channel filter: firdes.low_pass cutoff 112 kHz, transition 32 kHz (Hamming) at 2.048 MHz, decimate
by 8: about the board's channel filter (pass +-96 kHz, stop +-128 kHz).
"""
import sys

import numpy as np
from gnuradio import analog, blocks, filter, gr
from gnuradio.filter import firdes


def run(u8, offset, tau=50e-6):
    x = (u8[0::2].astype(np.float32) - 127.5) / 127.5 + 1j * (u8[1::2].astype(np.float32) - 127.5) / 127.5
    fs = 2_048_000
    tb = gr.top_block()
    src = blocks.vector_source_c(x.astype(np.complex64).tolist(), False)
    taps = firdes.low_pass(1.0, fs, 112e3, 32e3)
    xl = filter.freq_xlating_fir_filter_ccf(8, taps, offset, fs)
    rx = analog.wfm_rcv_pll(256000, 8, tau)
    qd = analog.quadrature_demod_cf(256000 / (2 * np.pi))
    sl, sr, sm = blocks.vector_sink_f(), blocks.vector_sink_f(), blocks.vector_sink_f()
    tb.connect(src, xl, rx)
    tb.connect((rx, 0), sl)
    tb.connect((rx, 1), sr)
    tb.connect(xl, qd, sm)
    tb.run()
    return np.array(sl.data()), np.array(sr.data()), np.array(sm.data())


if __name__ == "__main__":
    u = np.fromfile(sys.argv[1], np.uint8)
    tau = float(sys.argv[4]) * 1e-6 if len(sys.argv) > 4 else 50e-6
    L, R, m = run(u, float(sys.argv[2]), tau)
    np.savez(sys.argv[3], L=L, R=R, mpx=m)

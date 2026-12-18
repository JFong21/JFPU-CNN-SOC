"""Checks of the Python model itself, against textbook definitions rather than the RTL."""
import os
import sys
import zlib

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "model"))
import bfmodel as M     # noqa: E402
import acoustics as A   # noqa: E402


def test_cic_is_repeated_moving_sum():
    """An order-N CIC equals N moving sums of R, sampled every R-th output."""
    rng = np.random.default_rng(0)
    bits = rng.integers(0, 2, size=(16 * 50, 1))
    x = np.where(bits[:, 0] > 0, 1, -1)
    y = x.astype(np.int64)
    for _ in range(M.CIC_N):
        y = np.convolve(y, np.ones(M.CIC_R, dtype=np.int64))[:len(x)]
    assert (M.cic(bits)[:, 0] == y[M.CIC_R - 1::M.CIC_R]).all()


def test_cic_full_scale_fits():
    assert M.cic(np.ones((16 * 8, 1)))[-1, 0] == M.CIC_R ** M.CIC_N == 65536
    assert M.cic(np.zeros((16 * 8, 1)))[-1, 0] == -65536


def test_fir_coeffs():
    h = M.fir_coeffs()
    assert h.sum() == 32768 and (h == h[::-1]).all()         # unity DC gain, linear phase


def test_delay_table():
    t = M.delay_table()
    mid = M.NBEAM // 2
    assert (t[mid] == t[mid, 0]).all()                        # broadside: all mics equal
    assert (t[0] == t[-1][::-1]).all()                        # -90 mirrors +90
    # end-fire: adjacent mics differ by d/c seconds
    step = M.MIC_D / M.SOUND_C * M.FS * 256
    assert np.allclose(np.diff(t[-1]), step, atol=1)


def test_beam_peaks_at_source():
    bits = A.scene([(A.tone(2500), 35)], n=64 * 600)
    r = M.run_chain(bits, block_log2=9)
    assert M.beam_angles()[r["doa"][0]] == 35


def test_eth_frame():
    f = M.eth_frame(bytes(M.PAY_LEN))
    body = f[8:-4]
    assert f[:8] == b"\x55" * 7 + b"\xd5"
    assert zlib.crc32(body).to_bytes(4, "little") == f[-4:]
    assert M.ip_checksum(body[14:34]) == 0                    # a valid header sums to 0xFFFF
    assert len(body) == 14 + 20 + 8 + M.PAY_LEN

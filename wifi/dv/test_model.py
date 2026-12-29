"""The test transmitter (wifi/model/wf_tx.py) against figures published in the standard, and the
receiver model (wifi/model/wf_model.py, the spec the RTL is checked against) against the
transmitter: no RTL here.

    python3 -m pytest -q wifi/dv/test_model.py            (make -C wifi model)

The transmitter is the independent half: it is written from the standard and imports nothing from
the receiver model, so a misreading of the standard in one of them fails here instead of passing
in both. No third-party transmitter (GNU Radio, MATLAB) was used; what ties the transmitter to
the standard is the published example of Annex I.1 (IEEE 802.11-2020: a 100-octet message at 36
Mbit/s) and its printed figures:
  * the message's CRC-32 is the one printed in the annex (67 33 21 B6)
  * the SIGNAL field bits of that example (rate 36, length 100)
  * the first preamble samples (time-domain tables of the annex, before windowing)
  * the pilot polarity sequence's first values (17.3.5.10)
"""
import numpy as np
import pytest

from wfdv import M, T

# Annex I.1: the MAC header etc. (24 octets) and the start of Schiller's "Ode to Joy" (72 octets,
# typo "insired" included); the annex then lists the FCS, so the whole PSDU is 100 octets
ANNEX_BODY = bytes.fromhex("04 02 00 2E 00 60 08 CD 37 A6 00 20 D6 01 3C F1 00 60 08 AD 3B AF 00 00") + \
    b"Joy, bright spark of divinity,\nDaughter of Elysium,\nFire-insired we trea"
ANNEX_FCS = bytes.fromhex("673321b6")
K = np.sqrt(52) / 64                       # the annex's scaling of the time-domain samples


def test_annex_message_fcs():
    assert len(ANNEX_BODY) == 96
    psdu = T.make_psdu(ANNEX_BODY)
    assert len(psdu) == 100 and psdu[-4:] == ANNEX_FCS


def test_annex_signal_field():
    assert "".join(map(str, T.signal_bits(36, 100))) == "101100010011000000000000"


def test_annex_packet_length():
    x = T.transmit(T.make_psdu(ANNEX_BODY), 36)
    # 16 us preamble + 4 us SIGNAL + 6 DATA symbols (16 + 800 + 6 bits at 144 bits a symbol)
    assert len(x) == 320 + 80 + 6 * 80


def test_preamble_samples():
    s, l = T.short_training() * K, T.long_training() * K
    want_s = [0.046 + 0.046j, -0.132 + 0.002j, -0.013 - 0.079j]
    want_l = {0: -0.156, 1: 0.012 - 0.098j, 2: 0.092 - 0.106j, 32: 0.156, 33: -0.005 - 0.120j, 34: 0.040 - 0.111j}
    assert np.allclose(s[:3], want_s, atol=0.0015)
    for k, v in want_l.items():
        assert abs(l[k] - v) < 0.0015, (k, l[k], v)
    assert np.allclose(s[:16], s[16:32]) and np.allclose(l[32:96], l[96:160])


def test_pilot_polarity():
    p = T.pilot_polarity()
    assert list(p[:8]) == [1, 1, 1, 1, -1, -1, -1, 1] and len(p) == 127
    assert list(M.polarity()) == list(p)       # the model's own copy (it is used in the RTL tables)


def test_model_decodes_annex():
    rng = np.random.default_rng(1)
    psdu = T.make_psdu(ANNEX_BODY)
    y = T.Channel(snr_db=30, cfo_hz=50e3, rng=rng).apply(T.transmit(psdu, 36), lead=500, trail=800)
    reps = M.Receiver(T.to_int8(y)).run()
    assert len(reps) == 1 and reps[0].status == 0 and reps[0].rate == 36 and reps[0].psdu == psdu
    assert abs(M.cfo_hz(reps[0].cfo) - 50e3) < 2e3


def per(rate, snr, delay, n=20, length=200, seed=0):
    rng = np.random.default_rng(seed)
    bad = 0
    for _ in range(n):
        psdu = T.make_psdu(bytes(rng.integers(0, 256, length - 4, dtype=np.uint8)))
        ch = T.Channel(snr_db=snr, cfo_hz=float(rng.uniform(-200e3, 200e3)), taps=T.exp_taps(delay, rng), rng=rng)
        reps = M.Receiver(T.to_int8(ch.apply(T.transmit(psdu, rate), lead=400, trail=800))).run()
        bad += not any(r.status == 0 and r.psdu == psdu for r in reps)
    return bad / n


@pytest.mark.parametrize("rate,snr,delay", [(6, 8, 0.0), (6, 12, 50e-9), (24, 16, 0.0), (54, 24, 0.0),
                                            (54, 30, 50e-9)])
def test_model_per(rate, snr, delay):
    """no packet lost at SNRs a few dB above what each rate needs (measured margins in the guide)"""
    assert per(rate, snr, delay) == 0.0


def test_model_noise_only():
    """noise alone at several levels: no preamble found"""
    rng = np.random.default_rng(3)
    for rms in (24, 4, 1):
        v = rng.standard_normal((200_000, 2)) * rms
        iq = np.clip(np.round(v), -128, 127).astype(np.int8)
        R = M.Receiver(iq)
        assert R.run() == [] and R.stats["det"] == 0


def test_model_cfo_estimate():
    """the reported carrier offset is the one put in, up to +-230 kHz (about 40 ppm at 5.8 GHz, the
    standard's +-20 ppm at both ends)"""
    rng = np.random.default_rng(4)
    for f in (-230e3, -100e3, 0.0, 30e3, 230e3):
        psdu = T.make_psdu(b"x" * 40)
        y = T.Channel(snr_db=30, cfo_hz=f, rng=rng).apply(T.transmit(psdu, 12), lead=400, trail=800)
        r = M.Receiver(T.to_int8(y)).run()
        assert len(r) == 1 and r[0].status == 0 and abs(M.cfo_hz(r[0].cfo) - f) < 3e3, (f, r)


@pytest.mark.parametrize("rate,length,ppm", [(6, 4095, 40.0), (6, 4095, -40.0), (54, 4095, 40.0), (24, 1500, -40.0)])
def test_model_clock_offset(rate, length, ppm):
    """the standard allows +-20 ppm at each end, carrier and sample clock from one crystal: 40 ppm
    at 5.8 GHz is 232 kHz and 4.4 samples of drift over a 4095-octet frame at 6 Mbit/s. Without
    tracking, 1500 octets at 6 Mbit/s already failed at 20 ppm and every 4095-octet frame at 10"""
    rng = np.random.default_rng(abs(int(ppm)) * 2 + (ppm < 0) + rate)
    for _ in range(3):
        psdu = T.make_psdu(bytes(rng.integers(0, 256, length - 4, dtype=np.uint8)))
        ch = T.Channel(snr_db=25, cfo_hz=ppm * 5.8e3, sco_ppm=ppm, taps=T.exp_taps(50e-9, rng), rng=rng)
        r = M.Receiver(T.to_int8(ch.apply(T.transmit(psdu, rate), lead=400, trail=800))).run()
        assert len(r) == 1 and r[0].status == 0 and r[0].psdu == psdu, (rate, length, ppm)

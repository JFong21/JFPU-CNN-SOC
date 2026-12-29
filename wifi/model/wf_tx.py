"""An 802.11a/g OFDM transmitter and a radio channel, written from the standard (IEEE 802.11-2020
clause 17, "OFDM PHY") in floating point. This is the test source for the receiver.

It is deliberately written apart from the receiver's reference model (wf_model.py): it imports
nothing from it and shares no tables, so a misreading of the standard in one of them shows up as a
failed test instead of passing in both. It checks itself against the published example of the
standard (Annex I.1: a 100-octet message at 36 Mbit/s whose CRC-32 is known) and against
figures printed in the standard (preamble samples, pilot polarity), see test_model.py.

    psdu = make_psdu(b"hello")                  # payload + CRC-32 (FCS)
    x = transmit(psdu, rate=36)                 # complex baseband at 20 Msample/s, unit power
    y = Channel(snr_db=25, cfo_hz=80e3, taps=exp_taps(50e-9, rng), rng=rng).apply(x)
    iq = to_int8(y, rms=24)                     # what the PC sends to the board
"""
import zlib

import numpy as np

FS = 20e6

# rate (Mbit/s) -> (RATE bits R1..R4, bits per subcarrier, coding rate numerator, denominator)
RATES = {
    6:  ("1101", 1, 1, 2),
    9:  ("1111", 1, 3, 4),
    12: ("0101", 2, 1, 2),
    18: ("0111", 2, 3, 4),
    24: ("1001", 4, 1, 2),
    36: ("1011", 4, 3, 4),
    48: ("0001", 6, 2, 3),
    54: ("0011", 6, 3, 4),
}


def make_psdu(payload):
    """payload bytes + their CRC-32, least significant byte first (the 802.11 FCS)"""
    return bytes(payload) + zlib.crc32(bytes(payload)).to_bytes(4, "little")


# ---- the preamble (17.3.3) ------------------------------------------------------------------------
# Short training: 12 tones out of 52, on every fourth subcarrier, scaled by sqrt(13/6).
_S = {-24: 1 + 1j, -20: -1 - 1j, -16: 1 + 1j, -12: -1 - 1j, -8: -1 - 1j, -4: 1 + 1j,
      4: -1 - 1j, 8: -1 - 1j, 12: 1 + 1j, 16: 1 + 1j, 20: 1 + 1j, 24: 1 + 1j}
# Long training: subcarriers -26..26 (0 left empty)
_L = [1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0,
      1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1]


def _ofdm(tones):
    """one 64-sample period from {subcarrier: value}, with the standard's scaling (1/sqrt(52)
    of the tone power: x = sum X_k exp(j 2 pi k n / 64) / sqrt(52))"""
    spec = np.zeros(64, complex)
    for k, v in tones.items():
        spec[k % 64] = v
    return np.fft.ifft(spec) * 64 / np.sqrt(52)


def short_training():
    s = _ofdm({k: v * np.sqrt(13 / 6) for k, v in _S.items()})
    return np.tile(s[:16], 10)                       # 160 samples, 8 us


def long_training():
    s = _ofdm({k: v for k, v in zip(range(-26, 27), _L) if v})
    return np.concatenate([s[32:], s, s])            # 32-sample guard + two periods = 160


# ---- bits ------------------------------------------------------------------------------------------
def _bits_lsb_first(data):
    return [(byte >> i) & 1 for byte in data for i in range(8)]


def scramble(bits, seed):
    """x^7 + x^4 + 1 scrambler, a 7-bit shift register x1..x7 (seed: x7 first, as the
    standard prints it): each output bit is x7 xor x4, which is then shifted in at x1"""
    reg = [int(c) for c in seed]                     # reg[0] = x7 ... reg[6] = x1
    out = []
    for b in bits:
        fb = reg[0] ^ reg[3]                         # x7 xor x4
        out.append(b ^ fb)
        reg = reg[1:] + [fb]
    return out


def pilot_polarity():
    """p_0..p_126: the scrambler's sequence from the all-ones state, 0 -> +1, 1 -> -1"""
    return [1 - 2 * b for b in scramble([0] * 127, "1111111")]


def conv_encode(bits):
    """rate-1/2, constraint length 7, generators 133 and 171 (octal): output A then B for each
    input bit. Taps are counted as delays 0 (the bit itself) .. 6."""
    ga = [0, 2, 3, 5, 6]                             # 133 = 1 011 011
    gb = [0, 1, 2, 3, 6]                             # 171 = 1 111 001
    hist = [0] * 7                                   # hist[d] = bit d inputs ago
    out = []
    for b in bits:
        hist = [b] + hist[:6]
        out.append(sum(hist[d] for d in ga) % 2)
        out.append(sum(hist[d] for d in gb) % 2)
    return out


def puncture(coded, num, den):
    """17.3.5.6: rate 3/4 sends A0 B0 A1 B2 of every 3 input bits, rate 2/3 sends A0 B0 A1 of 2"""
    if (num, den) == (1, 2):
        return list(coded)
    keep = {(3, 4): [1, 1, 1, 0, 0, 1], (2, 3): [1, 1, 1, 0]}[(num, den)]
    return [c for i, c in enumerate(coded) if keep[i % len(keep)]]


def interleave(bits, nbpsc):
    """17.3.5.7, one OFDM symbol: bit k goes to position j"""
    ncbps = 48 * nbpsc
    s = max(nbpsc // 2, 1)
    out = [None] * ncbps
    for k in range(ncbps):
        i = (ncbps // 16) * (k % 16) + k // 16
        j = s * (i // s) + (i + ncbps - (16 * i) // ncbps) % s
        out[j] = bits[k]
    return out


def qam(bits, nbpsc):
    """17.3.5.8: Gray-coded constellations normalised to unit average power"""
    def axis(b):                                     # b: bits for one axis, first = sign
        n = len(b)
        if n == 1:
            return 2 * b[0] - 1
        # Gray: the first bit is the sign; the rest select the distance from the centre
        mag = {2: {(1,): 1, (0,): 3}, 3: {(1, 0): 1, (1, 1): 3, (0, 1): 5, (0, 0): 7}}[n][tuple(b[1:])]
        return mag if b[0] else -mag
    norm = {1: 1.0, 2: np.sqrt(2), 4: np.sqrt(10), 6: np.sqrt(42)}[nbpsc]
    out = []
    for d in range(0, len(bits), nbpsc):
        b = bits[d:d + nbpsc]
        if nbpsc == 1:
            out.append(complex(axis(b), 0))
        else:
            h = nbpsc // 2
            out.append(complex(axis(b[:h]), axis(b[h:])) / norm)
    return out


DATA_K = [k for k in range(-26, 27) if k not in (0, -21, -7, 7, 21)]
PILOT_K = (-21, -7, 7, 21)


def ofdm_symbol(points, n):
    """48 data points + pilots of polarity p_n -> 80 samples (16 cyclic prefix + 64)"""
    p = pilot_polarity()[n % 127]
    tones = dict(zip(DATA_K, points))
    tones.update({k: v * p for k, v in zip(PILOT_K, (1, 1, 1, -1))})
    s = _ofdm(tones)
    return np.concatenate([s[48:], s])


def signal_bits(rate, length):
    r = RATES[rate][0]
    bits = [int(c) for c in r] + [0] + [(length >> i) & 1 for i in range(12)]
    bits.append(sum(bits) % 2)                       # even parity over bits 0..16
    return bits + [0] * 6


def transmit(psdu, rate, seed="1011101", parts=False):
    """one PPDU (preamble, SIGNAL, DATA) as complex samples at 20 MHz"""
    _, nbpsc, num, den = RATES[rate]
    ncbps = 48 * nbpsc
    ndbps = ncbps * num // den
    nbits = 16 + 8 * len(psdu) + 6
    nsym = -(-nbits // ndbps)
    data = [0] * 16 + _bits_lsb_first(psdu) + [0] * (nsym * ndbps - 16 - 8 * len(psdu))
    scr = scramble(data, seed)
    t0 = 16 + 8 * len(psdu)
    scr[t0:t0 + 6] = [0] * 6                         # tail bits: zero after scrambling
    coded = puncture(conv_encode(scr), num, den)
    sig = qam(interleave(conv_encode(signal_bits(rate, len(psdu))), 1), 1)
    syms = [ofdm_symbol(sig, 0)]
    for n in range(nsym):
        blk = coded[n * ncbps:(n + 1) * ncbps]
        syms.append(ofdm_symbol(qam(interleave(blk, nbpsc), nbpsc), n + 1))
    x = np.concatenate([short_training(), long_training()] + syms)
    if parts:
        return x, dict(nsym=nsym, scrambled=scr, coded=coded, signal=signal_bits(rate, len(psdu)))
    return x


# ---- the channel -------------------------------------------------------------------------------
def exp_taps(rms_delay, rng, n_max=16):
    """a random multipath channel: Rayleigh taps one sample (50 ns) apart with an exponential
    power-delay profile of the given rms delay spread, total power 1"""
    if rms_delay <= 0:
        return np.array([1.0 + 0j])
    ts = 1 / FS
    beta = ts / rms_delay
    n = min(n_max, int(np.ceil(10 * rms_delay / ts)) + 1)
    p = np.exp(-beta * np.arange(n))
    h = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) * np.sqrt(p / 2)
    return h / np.sqrt(np.sum(np.abs(h) ** 2))


class Channel:
    """multipath, carrier frequency offset, sample clock offset and white noise. SNR is per
    sample over the whole band (signal power after the multipath / noise power)."""

    def __init__(self, snr_db=40.0, cfo_hz=0.0, taps=None, sco_ppm=0.0, phase=None, rng=None):
        self.rng = rng or np.random.default_rng(0)
        self.snr_db, self.cfo, self.sco = snr_db, cfo_hz, sco_ppm
        self.taps = np.array([1.0 + 0j]) if taps is None else taps
        self.phase = self.rng.uniform(0, 2 * np.pi) if phase is None else phase

    def apply(self, x, lead=200, trail=200):
        x = np.concatenate([np.zeros(lead, complex), x, np.zeros(trail, complex)])
        y = np.convolve(x, self.taps)[:len(x)]
        if self.sco:
            # the receiver's clock runs (1 + ppm) faster: it samples the signal at t = n / (1 + e)
            t = np.arange(int(len(y) * (1 + self.sco * 1e-6)) - 8) / (1 + self.sco * 1e-6)
            y = _sinc_interp(y, t)
        n = np.arange(len(y))
        y = y * np.exp(1j * (2 * np.pi * self.cfo * n / FS + self.phase))
        sp = np.mean(np.abs(x[lead:len(x) - trail]) ** 2) * np.sum(np.abs(self.taps) ** 2)
        sigma = np.sqrt(sp / 10 ** (self.snr_db / 10) / 2)
        return y + sigma * (self.rng.standard_normal(len(y)) + 1j * self.rng.standard_normal(len(y)))


def _sinc_interp(y, t, half=16):
    """y sampled at integers, evaluated at times t (windowed sinc, 33 taps)"""
    out = np.zeros(len(t), complex)
    i0 = np.floor(t).astype(int)
    for d in range(-half, half + 1):
        idx = i0 + d
        ok = (idx >= 0) & (idx < len(y))
        u = t - idx
        w = np.sinc(u) * (0.5 + 0.5 * np.cos(np.pi * u / (half + 1)))
        out[ok] += y[idx[ok]] * w[ok]
    return out


def to_int8(y, rms=24.0, gain=None):
    """the radio's converter: scale to the given rms (an automatic gain control set during the
    preamble would do the same), round, clip to int8. Returns an (n, 2) int8 array of I, Q."""
    if gain is None:
        gain = rms / np.sqrt(np.mean(np.abs(y) ** 2))
    v = np.round(y * gain)
    iq = np.stack([v.real, v.imag], axis=1)
    return np.clip(iq, -128, 127).astype(np.int8)

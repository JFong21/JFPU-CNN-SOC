"""Bit-exact Python model of the beamformer datapath (rtl/bf_core.sv and friends).

Every stage here does exactly what the RTL does, integer for integer, so the cocotb tests can
compare the hardware against it sample by sample. The float reference lives in evaluate.py.

Signal chain, one PDM frame = one bit per microphone at F_PDM:

  PDM bits (8 mics, 3.125 MHz)
    -> CIC decimator, order 4, R=16           (195.3125 kHz, 18-bit)
    -> FIR low-pass 48 taps, decimate by 4    (48.828125 kHz, 16-bit)
    -> DC blocker (1st-order high-pass, ~500 Hz)
    -> delay-and-sum, 37 beams, -90..+90 deg in 5 deg steps, linear-interpolated delays
    -> beam power over a block of 2**BLOCK_LOG2 samples, argmax = direction of arrival
"""
import math
import numpy as np

# ---- configuration (rtl/bf_pkg.sv must match; gen.py writes both from here) ------------------
F_CLK      = 100_000_000
PDM_DIV    = 32                       # PDM clock = F_CLK / PDM_DIV = 3.125 MHz
F_PDM      = F_CLK / PDM_DIV
NMIC       = 8
MIC_D      = 0.0254                   # mic spacing, metres (1 inch = 10 perfboard holes)
SOUND_C    = 343.0                    # speed of sound, m/s at 20 C
CIC_N      = 4                        # CIC order
CIC_R      = 16                       # CIC decimation
CIC_W      = 18                       # 1 + N*log2(R) + 1 sign bit: holds +-R**N = +-65536
F_CIC      = F_PDM / CIC_R            # 195.3125 kHz
FIR_TAPS   = 48
FIR_DEC    = 4
FIR_SHIFT  = 16                       # out = sat16((acc + 2**15) >> 16)
FS         = F_CIC / FIR_DEC          # 48.828125 kHz, the audio rate
DC_SHIFT   = 4                        # DC blocker pole at 1 - 2**-4
DC_FRAC    = 4                        # fractional bits kept in its state
NBEAM      = 37
ANG0       = -90
ANG_STEP   = 5
DLY_FRAC   = 8                        # delays in samples, Q5.8
HIST       = 32                       # per-mic delay line depth (power of 2)
BLOCK_LOG2 = 11                       # 2048 samples = 42 ms per direction estimate
AUDIO_N    = 256                      # audio samples per UDP packet
UDP_PORT   = 5006


# ---- array geometry -------------------------------------------------------------------------
# "line": the 8 mics in a row (the original array): 37 beams, -90..+90, front half only.
# "ring": the 8 mics on a circle of radius RING_R, mic 0 straight ahead and the rest clockwise
# every 45 deg (seen from above): 72 beams all the way round, -180..+175. Angles are measured
# from straight ahead, positive clockwise (to the right), in both.
GEOM       = "line"
RING_R     = 0.06                     # metres: 12 cm across
RING_NBEAM = 72
RING_ANG0  = -180


class geometry:
    """with geometry("ring"): ... switches every function here (and acoustics) to the ring."""
    def __init__(self, g):
        self.g = g

    def __enter__(self):
        global GEOM, NBEAM, ANG0
        self.saved = (GEOM, NBEAM, ANG0)
        GEOM = self.g
        NBEAM, ANG0 = (RING_NBEAM, RING_ANG0) if self.g == "ring" else (37, -90)
        return self

    def __exit__(self, *a):
        global GEOM, NBEAM, ANG0
        GEOM, NBEAM, ANG0 = self.saved


def beam_angles():
    return [ANG0 + ANG_STEP * b for b in range(NBEAM)]


def mic_pos(m):
    """(x, y) of mic m in metres: x to the right, y straight ahead."""
    if GEOM == "ring":
        a = math.radians(360 * m / NMIC)
        return RING_R * math.sin(a), RING_R * math.cos(a)
    return mic_x(m), 0.0


def lead_seconds(ang):
    """How much earlier than the array centre a plane wave from ang reaches each mic."""
    u = (math.sin(math.radians(ang)), math.cos(math.radians(ang)))
    return [(mic_pos(m)[0] * u[0] + mic_pos(m)[1] * u[1]) / SOUND_C for m in range(NMIC)]


def mic_x(m):
    """Position of mic m along the array, metres, centred on 0. Positive x is mic 7's end."""
    return (m - (NMIC - 1) / 2) * MIC_D


def delay_table():
    """Delay of mic m for beam b, in samples at FS, as a Q5.8 integer.

    A plane wave from angle theta (0 = broadside, +90 = from mic 7's end) reaches mic m
    x_m*sin(theta)/c seconds EARLY. Delaying mic m by exactly that much (plus a constant so
    nothing is negative) lines all eight copies up, so they add coherently."""
    if GEOM == "ring":                   # same idea: delay each mic by its lead, plus R/c
        tab = np.zeros((NBEAM, NMIC), dtype=np.int64)
        for b, ang in enumerate(beam_angles()):
            for m, lead in enumerate(lead_seconds(ang)):
                d = RING_R / SOUND_C * FS + lead * FS
                tab[b, m] = int(round(d * (1 << DLY_FRAC)))
        assert tab.min() >= 0 and (tab.max() >> DLY_FRAC) + 1 < HIST
        return tab
    centre = (NMIC - 1) / 2 * MIC_D / SOUND_C * FS
    tab = np.zeros((NBEAM, NMIC), dtype=np.int64)
    for b, ang in enumerate(beam_angles()):
        s = math.sin(math.radians(ang))
        for m in range(NMIC):
            d = centre + mic_x(m) * s / SOUND_C * FS
            tab[b, m] = int(round(d * (1 << DLY_FRAC)))
    assert tab.min() >= 0 and (tab.max() >> DLY_FRAC) + 1 < HIST
    return tab


def fir_coeffs():
    """48-tap low-pass at F_CIC: pass to 5 kHz, stop from 20 kHz, Q15 (sum ~ 32768).

    Anything above 20 kHz would fold into the audio band when we keep only every 4th
    sample, and above ~20 kHz is exactly where the PDM modulator dumps its noise."""
    from scipy.signal import remez
    h = remez(FIR_TAPS, [0, 5000, 20000, F_CIC / 2], [1, 0], weight=[1, 10], fs=F_CIC)
    h = (h + h[::-1]) / 2                       # exactly symmetric: linear phase
    q = np.round(h / h.sum() * 32768).astype(np.int64)
    r = 32768 - q.sum()                         # even, since q is symmetric
    q[FIR_TAPS // 2 - 1] += r // 2              # make the DC gain exactly 1
    q[FIR_TAPS // 2] += r // 2
    assert q.sum() == 32768 and (q == q[::-1]).all() and np.abs(q).max() < 32768
    return q


# ---- helpers that mimic hardware arithmetic ----------------------------------------------
def wrap(x, bits):
    """Two's complement wrap-around, like a bits-wide register."""
    m = 1 << bits
    return ((np.asarray(x, dtype=np.int64) + (m >> 1)) % m) - (m >> 1)


def sat(x, bits):
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return np.clip(np.asarray(x, dtype=np.int64), lo, hi)


# ---- stages -------------------------------------------------------------------------------
def cic(bits):
    """bits: (n, NMIC) array of 0/1 PDM bits. Returns (n // R, NMIC) 18-bit CIC outputs.

    Integrators run at F_PDM, the combs at F_PDM/R on every R-th integrator output (the one
    after inputs R-1, 2R-1, ...). Registers wrap at CIC_W bits; the final result is exact
    anyway because the true output fits in CIC_W bits (Hogenauer)."""
    x = np.where(np.asarray(bits) != 0, 1, -1).astype(np.int64)
    for _ in range(CIC_N):
        x = wrap(np.cumsum(x, axis=0), CIC_W)          # wrap(cumsum) == running wrapped sum
    y = x[CIC_R - 1::CIC_R]
    for _ in range(CIC_N):
        prev = np.vstack([np.zeros((1, y.shape[1]), dtype=np.int64), y[:-1]])
        y = wrap(y - prev, CIC_W)
    return y


def fir_decim(x, h=None):
    """x: (n, NMIC) CIC outputs. Output k uses inputs up to index 4k+3 (history starts at 0)."""
    h = fir_coeffs() if h is None else h
    n = x.shape[0] // FIR_DEC
    xp = np.vstack([np.zeros((FIR_TAPS - 1, x.shape[1]), dtype=np.int64), x])
    out = np.zeros((n, x.shape[1]), dtype=np.int64)
    for k in range(n):
        i = FIR_DEC * k + FIR_DEC - 1 + FIR_TAPS - 1     # index of newest input in xp
        win = xp[i - FIR_TAPS + 1:i + 1][::-1]           # win[t] = x[newest - t]
        acc = (win * h[:, None]).sum(axis=0)
        out[k] = sat((acc + (1 << (FIR_SHIFT - 1))) >> FIR_SHIFT, 16)
    return out


def dc_block(x):
    """y = x - x[-1] + a*y[-1], a = 1 - 2**-DC_SHIFT, state kept with DC_FRAC extra bits."""
    xp = np.zeros(x.shape[1], dtype=np.int64)
    yq = np.zeros(x.shape[1], dtype=np.int64)
    out = np.zeros_like(x)
    for k in range(x.shape[0]):
        yq = wrap(((x[k] - xp) << DC_FRAC) + yq - (yq >> DC_SHIFT), 24)
        xp = x[k]
        out[k] = sat(yq >> DC_FRAC, 16)
    return out


def beamform(x, tab=None):
    """x: (n, NMIC) 16-bit samples. Returns (n, NBEAM) 16-bit beam samples.

    term = x0 + (((x1 - x0) * frac) >> 8), x0 = x[n - k], x1 = x[n - k - 1]
    beam = (sum of 8 terms) >> 3. History before sample 0 is zero."""
    tab = delay_table() if tab is None else tab
    n = x.shape[0]
    xp = np.vstack([np.zeros((HIST, NMIC), dtype=np.int64), x])
    k = tab >> DLY_FRAC
    f = tab & ((1 << DLY_FRAC) - 1)
    out = np.zeros((n, tab.shape[0]), dtype=np.int64)
    mi = np.arange(NMIC)
    for t in range(n):
        i = t + HIST
        x0 = xp[i - k, mi]                                # (NBEAM, NMIC)
        x1 = xp[i - k - 1, mi]
        term = x0 + (((x1 - x0) * f) >> DLY_FRAC)
        out[t] = term.sum(axis=1) >> 3
    return out


def block_powers(beams):
    """Mean power per beam over each complete block, as the RTL reports it (u32)."""
    nb = beams.shape[0] >> BLOCK_LOG2
    p = []
    for j in range(nb):
        blk = beams[j << BLOCK_LOG2:(j + 1) << BLOCK_LOG2]
        p.append(np.minimum((blk * blk).sum(axis=0) >> BLOCK_LOG2, 0xFFFFFFFF))
    return np.array(p, dtype=np.int64).reshape(nb, beams.shape[1])


def argmax_first(p):
    """Index of the largest value, lowest index on ties (the RTL's strict '>' scan)."""
    best = 0
    for i in range(1, len(p)):
        if p[i] > p[best]:
            best = i
    return best


def run_chain(bits, block_log2=None):
    """Whole datapath from PDM bits. Returns a dict of every intermediate stage."""
    global BLOCK_LOG2
    saved = BLOCK_LOG2
    if block_log2 is not None:
        BLOCK_LOG2 = block_log2
    try:
        c = cic(bits)
        f = fir_decim(c)
        d = dc_block(f)
        b = beamform(d)
        p = block_powers(b)
        doa = [argmax_first(row) for row in p]
    finally:
        BLOCK_LOG2 = saved
    return dict(cic=c, fir=f, dc=d, beams=b, powers=p, doa=doa)


# ---- what goes out on the wire (rtl/bf_pkt.sv, rtl/udp_tx.sv) ---------------------------
PAY_LEN = 16 + 4 * NBEAM + 2 * AUDIO_N
SRC_MAC = bytes([0x02, 0x4A, 0x46, 0x00, 0x00, 0xBF])
SRC_IP  = bytes([192, 168, 1, 50])


def audio_and_packets(r, sw=0, block_log2=None):
    """Audio samples and UDP payloads the RTL produces for run_chain() result r.

    The audio follows the direction found in the last completed block (beam 18, 0 deg, before
    the first), or the beam on SW13..8 when SW15 is up, or with SW14 up raw mic SW10..8
    (after the FIR and DC blocker). Packet k closes after audio sample 256k+255 and carries
    the newest block's powers."""
    L = BLOCK_LOG2 if block_log2 is None else block_log2
    manual = (sw >> 15) & 1
    man = min((sw >> 8) & 0x3F, NBEAM - 1)
    thr = sw & 0x1F
    raw = (sw >> 14) & 1
    raw_ch = (sw >> 8) & 7
    beams, powers, doas = r["beams"], r["powers"], r["doa"]
    n = beams.shape[0]
    sel = np.empty(n, dtype=np.int64)
    for t in range(n):
        done = (t >> L)                      # blocks completed before frame t
        sel[t] = man if manual else (doas[done - 1] if done else NBEAM // 2)
    audio = beams[np.arange(n), sel]
    src = sel.copy()
    if raw:
        audio = r["dc"][:n, raw_ch]
        src[:] = 0x80 | raw_ch
    pkts = []
    for k in range(n // AUDIO_N):
        last = AUDIO_N * (k + 1) - 1
        nb = (last + 1) >> L
        pw = powers[nb - 1] if nb else np.zeros(NBEAM, dtype=np.int64)
        doa = doas[nb - 1] if nb else NBEAM // 2
        quiet = int(pw[doa] < (1 << thr)) if nb else int(0 < (1 << thr))
        hdr = bytes([0x42, 0x46, 1, NBEAM]) + int(k).to_bytes(4, "little") + \
            int(nb).to_bytes(4, "little") + bytes([doa, (ANG0 + ANG_STEP * doa) & 0xFF,
                                                    quiet | (manual << 1) | (raw << 2),
                                                    src[last]])
        body = b"".join(int(v).to_bytes(4, "little") for v in pw)
        aud = b"".join(int(v & 0xFFFF).to_bytes(2, "little")
                       for v in audio[AUDIO_N * k:AUDIO_N * (k + 1)])
        pkts.append(hdr + body + aud)
    return src, audio, pkts


def ip_checksum(h):
    s = sum((h[i] << 8) | h[i + 1] for i in range(0, len(h), 2))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return (~s) & 0xFFFF


def eth_frame(payload, src_ip=SRC_IP):
    """Everything udp_tx puts on the wire for one payload, preamble to FCS."""
    import zlib
    udp = UDP_PORT.to_bytes(2, "big") * 2 + (8 + len(payload)).to_bytes(2, "big") + b"\0\0"
    ip = bytearray([0x45, 0, *(20 + len(udp) + len(payload)).to_bytes(2, "big"), 0, 0, 0x40, 0,
                    64, 17, 0, 0]) + src_ip + b"\xff\xff\xff\xff"
    ip[10:12] = ip_checksum(ip).to_bytes(2, "big")
    frame = b"\xff" * 6 + SRC_MAC + b"\x08\x00" + bytes(ip) + udp + payload
    return b"\x55" * 7 + b"\xd5" + frame + zlib.crc32(frame).to_bytes(4, "little")

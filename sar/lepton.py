"""FLIR Lepton 3.x VoSPI model and the thermal statistics reference.

The stream side builds exactly the bytes a Lepton 3.5 puts on MISO (164-byte packets, CRC,
segment numbers in packet 20, discard packets, repeat segments), so the RTL receiver
(rtl/lepton_vospi.sv) can be tested against it. The statistics side is the spec of
rtl/thermal_stats.sv: what each of the 64 tiles must hold for a frame.

Temperatures are TLinear units, hundredths of a kelvin: c_to_tl(32.0) == 30515.
"""
import numpy as np

W, H = 160, 120
PKT = 164
PKTS = 60                    # packets per segment
TW, TH = 20, 15              # tile size
TCOLS, TROWS = W // TW, H // TH


def c_to_tl(c):
    return int(round((c + 273.15) * 100))


def tl_to_c(v):
    return v / 100.0 - 273.15


def crc16(data):
    """CRC-16-CCITT, x^16 + x^12 + x^5 + 1, initial 0, no reflection (the Lepton's)."""
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else crc << 1
            crc &= 0xFFFF
    return crc


def packet(num, payload, seg=0):
    """One VoSPI packet: num 0..59, payload 160 bytes, seg the TTT field (packet 20 only)."""
    pid = (seg & 7) << 12 | num if num == 20 else num
    b = bytearray([pid >> 8, pid & 0xFF, 0, 0]) + bytes(payload)
    c = bytearray(b)
    c[0] &= 0x0F
    crc = crc16(c)
    b[2], b[3] = crc >> 8, crc & 0xFF
    return bytes(b)


def discard():
    """A discard packet: ID xFxx. Its contents don't matter (the camera sends junk)."""
    return bytes([0x0F, 0xFF, 0x12, 0x34]) + bytes(160)


def segment_packets(frame, seg, ttt=None):
    """The 60 packets of segment seg (1..4) of a 120x160 uint16 frame. ttt overrides the
    number in packet 20 (0 = a repeat segment the host must ignore)."""
    rows = frame[(seg - 1) * 30:seg * 30]
    out = []
    for p in range(PKTS):
        half = rows[p >> 1, (p & 1) * 80:(p & 1) * 80 + 80].astype('>u2').tobytes()
        out.append(packet(p, half, seg if ttt is None else ttt))
    return out


def frame_packets(frame, n_discard=3, repeats=2, rng=None):
    """What the camera sends for one new frame at 27 Hz: its four segments, then `repeats`
    copies of a frame of four segments numbered 0 (the 8.7 Hz camera repeats itself), each
    segment preceded by a few discard packets. Returns (packets, sync) where sync marks the
    packets a resynced host lands on (the first discard packet before each segment)."""
    pk, sync = [], []
    sets = [None] + [0] * repeats
    for ttt in sets:
        for s in range(1, 5):
            nd = n_discard if rng is None else rng.randrange(0, n_discard + 1)
            sync.append(len(pk))
            pk += [discard()] * nd
            pk += segment_packets(frame, s, ttt)
    return pk, sync


def tile_stats(frame, band_lo, band_hi, fire):
    """The tile table rtl/thermal_stats.sv must hold for frame: 128 words."""
    words = []
    for t in range(TCOLS * TROWS):
        ty, tx = divmod(t, TCOLS)
        tile = frame[ty * TH:(ty + 1) * TH, tx * TW:(tx + 1) * TW].astype(np.int64)
        flat = tile.reshape(-1)
        i = int(np.argmax(flat))               # the first maximum, row by row
        my, mx = divmod(i, TW)
        band = int(((flat >= band_lo) & (flat <= band_hi)).sum())
        nf = int((flat >= fire).sum())
        words.append(int(flat[i]) | mx << 16 | my << 21)
        words.append(band | nf << 16)
    return words


def scene(rng, people=(), fires=(), bg_c=15.0, noise_c=0.6):
    """A synthetic thermal frame: ground at bg_c with noise, warm blobs for people
    ((x, y, r) circles at ~31-34 C) and hot spots for fires ((x, y, r) at 150-400 C)."""
    f = rng.normal(c_to_tl(bg_c), noise_c * 100, size=(H, W))
    yy, xx = np.mgrid[0:H, 0:W]
    for x, y, r in people:
        m = (xx - x) ** 2 + (yy - y) ** 2 <= r * r
        f[m] = rng.normal(c_to_tl(32.5), 80, size=int(m.sum()))
    for x, y, r in fires:
        d = np.sqrt((xx - x) ** 2 + (yy - y) ** 2)
        m = d <= r
        f[m] = c_to_tl(400.0) - d[m] / max(r, 1) * (c_to_tl(400.0) - c_to_tl(150.0))
    return np.clip(np.round(f), 0, 65535).astype(np.uint16)


def stream_hex(packets, path):
    """Packets as one hex byte per line (dv/tb/lepton_model.sv reads it)."""
    with open(path, 'w') as fh:
        for p in packets:
            fh.write(''.join(f'{b:02x}\n' for b in p))

"""Bit-exact model of the RTL baseline JPEG encoder (jpeg/rtl) and of its RTP/JPEG packets.

Every integer step here is the RTL's step, so the RTL's scan bytes must equal encode()'s, byte
for byte. The steps, in the order the hardware does them:

  RGB565 pixel -> RGB888        R8 = R5<<3 | R5>>2, G8 = G6<<2 | G6>>4, B8 like R8
  RGB888 -> YCbCr (JFIF)        Y  = (77 R + 150 G + 29 B + 128) >> 8
                                Cb = clamp(((-43 R -  85 G + 128 B + 128) >> 8) + 128)
                                Cr = clamp((( 128 R - 107 G -  21 B + 128) >> 8) + 128)
  4:2:0 chroma                  each 2x2 square of Cb (Cr): (a + b + c + d + 2) >> 2
  level shift                   sample - 128
  8x8 DCT, rows then columns    R = (X C^T + 2^10) >> 11, F8 = (C R + 2^11) >> 12 (8 F), with
                                C[k][n] = round(2^13 * c(k)/2 * cos((2n+1) k pi / 16))
  quantize                      |q| = (|F8| * round(2^16 / Q) + 2^18) >> 19, sign of F8, <= 1023
  zigzag, Huffman               the standard tables of JPEG Annex K (what RTP/JPEG receivers use)
  bytes                         0xFF is followed by 0x00; the scan ends padded with 1 bits

Blocks go in MCU order (16x16 pixels: Y top-left, top-right, bottom-left, bottom-right, Cb, Cr),
MCUs left to right, top to bottom; no restart markers. The quantization tables come from one
quality number Q (1..99) by the IJG formula, which is also how an RTP/JPEG receiver (RFC 2435,
Q < 128) rebuilds them, so the packets carry no tables.

  python3 jpeg_model.py        self-test: decodes the output with libjpeg (Pillow) and ffmpeg
"""
import math
import struct

import numpy as np

# ---- the standard tables (ITU T.81 Annex K), natural (row-major) order ---------------------------
STD_LUMA_Q = [
    16, 11, 10, 16, 24, 40, 51, 61,
    12, 12, 14, 19, 26, 58, 60, 55,
    14, 13, 16, 24, 40, 57, 69, 56,
    14, 17, 22, 29, 51, 87, 80, 62,
    18, 22, 37, 56, 68, 109, 103, 77,
    24, 35, 55, 64, 81, 104, 113, 92,
    49, 64, 78, 87, 103, 121, 120, 101,
    72, 92, 95, 98, 112, 100, 103, 99]
STD_CHROMA_Q = [
    17, 18, 24, 47, 99, 99, 99, 99,
    18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99]

# ZIGZAG[i] = natural index of the i-th coefficient in zigzag order
ZIGZAG = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63]

DC_LUMA_BITS = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0]
DC_LUMA_VALS = list(range(12))
DC_CHROMA_BITS = [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0]
DC_CHROMA_VALS = list(range(12))
AC_LUMA_BITS = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d]
AC_LUMA_VALS = [
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa]
AC_CHROMA_BITS = [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77]
AC_CHROMA_VALS = [
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
    0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
    0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa]


def huff_codes(bits, vals):
    """Canonical Huffman codes (T.81 Annex C): {symbol: (code, length)}."""
    out, code, k = {}, 0, 0
    for length in range(1, 17):
        for _ in range(bits[length - 1]):
            out[vals[k]] = (code, length)
            code += 1
            k += 1
        code <<= 1
    return out


DC_CODES = [huff_codes(DC_LUMA_BITS, DC_LUMA_VALS), huff_codes(DC_CHROMA_BITS, DC_CHROMA_VALS)]
AC_CODES = [huff_codes(AC_LUMA_BITS, AC_LUMA_VALS), huff_codes(AC_CHROMA_BITS, AC_CHROMA_VALS)]


# ---- quantization tables from Q (IJG / RFC 2435 / ffmpeg rtpdec_jpeg.c) --------------------------
def q_scale(q):
    f = min(max(q, 1), 99)
    return 5000 // f if q < 50 else 200 - 2 * f


def q_tables(q):
    """[luma, chroma], natural order, each value 1..255."""
    s = q_scale(q)
    return [[min(max((b * s + 50) // 100, 1), 255) for b in t] for t in (STD_LUMA_Q, STD_CHROMA_Q)]


def recip(qv):
    """round(2^16 / qv): what the RTL multiplies by instead of dividing."""
    return (131072 + qv) // (2 * qv)


# ---- the DCT ------------------------------------------------------------------------------------
def _c(k):
    return math.sqrt(0.5) if k == 0 else 1.0


DCT_C = np.array([[int(round(8192 * 0.5 * _c(k) * math.cos((2 * n + 1) * k * math.pi / 16)))
                   for n in range(8)] for k in range(8)], dtype=np.int64)
ROW_SHIFT, COL_SHIFT = 11, 12      # the coefficients keep 3 fraction bits into the quantizer


def dct_blocks(x):
    """x: (N, 8, 8) level-shifted int samples [y][x] -> (rows (N,8,8) R[y][u], coefs F[v][u] x 8)."""
    x = x.astype(np.int64)
    r = (x @ DCT_C.T + (1 << (ROW_SHIFT - 1))) >> ROW_SHIFT
    f = (DCT_C @ r + (1 << (COL_SHIFT - 1))) >> COL_SHIFT
    return r, f


def quantize(f, table):
    """f: (N, 64) natural order, x 8; table: 64 quantizer values -> (N, 64) ints in -1023..1023."""
    rc = np.array([recip(v) for v in table], dtype=np.int64)
    a = (np.abs(f) * rc + (1 << 18)) >> 19
    a = np.minimum(a, 1023)
    return np.where(f < 0, -a, a)


# ---- colour -------------------------------------------------------------------------------------
def rgb565_to_888(p):
    p = p.astype(np.int64)
    r5, g6, b5 = (p >> 11) & 31, (p >> 5) & 63, p & 31
    return (r5 << 3) | (r5 >> 2), (g6 << 2) | (g6 >> 4), (b5 << 3) | (b5 >> 2)


def rgb888_to_565(rgb):
    rgb = rgb.astype(np.int64)
    return (((rgb[..., 0] >> 3) << 11) | ((rgb[..., 1] >> 2) << 5) | (rgb[..., 2] >> 3)).astype(np.uint16)


def ycbcr(p565):
    r, g, b = rgb565_to_888(p565)
    y = (77 * r + 150 * g + 29 * b + 128) >> 8
    cb = np.clip(((-43 * r - 85 * g + 128 * b + 128) >> 8) + 128, 0, 255)
    cr = np.clip(((128 * r - 107 * g - 21 * b + 128) >> 8) + 128, 0, 255)
    return y, cb, cr


def subsample(c):
    """(H, W) -> (H/2, W/2): the RTL's sum of each horizontal pair, then of two lines, rounded."""
    h = c[:, 0::2] + c[:, 1::2]
    return (h[0::2] + h[1::2] + 2) >> 2


# ---- blocks in MCU order --------------------------------------------------------------------------
def mcu_blocks(p565):
    """(H, W) RGB565 -> (samples (N,8,8) level shifted, component of each block (N,))."""
    hgt, wid = p565.shape
    assert hgt % 16 == 0 and wid % 16 == 0
    y, cb, cr = ycbcr(p565)
    cb, cr = subsample(cb), subsample(cr)
    blocks, comps = [], []
    for my in range(hgt // 16):
        for mx in range(wid // 16):
            for by, bx in ((0, 0), (0, 1), (1, 0), (1, 1)):
                blocks.append(y[my * 16 + by * 8:my * 16 + by * 8 + 8, mx * 16 + bx * 8:mx * 16 + bx * 8 + 8])
                comps.append(0)
            for ci, c in ((1, cb), (2, cr)):
                blocks.append(c[my * 8:my * 8 + 8, mx * 8:mx * 8 + 8])
                comps.append(ci)
    return np.array(blocks, dtype=np.int64) - 128, np.array(comps)


def quant_blocks(p565, q):
    """Every step up to the Huffman coder: dict of samples, rows, coefs, quant (zigzag order), comps."""
    x, comps = mcu_blocks(p565)
    r, f = dct_blocks(x)
    tabs = q_tables(q)
    fz = f.reshape(-1, 64)
    qn = np.empty_like(fz)
    for t in (0, 1):
        m = (comps > 0) == bool(t)
        qn[m] = quantize(fz[m], tabs[t])
    return {"samples": x, "rows": r, "coefs": f, "quant": qn[:, ZIGZAG], "comps": comps}


# ---- entropy coding -----------------------------------------------------------------------------
def _size(v):
    return abs(int(v)).bit_length()


def _bits(v, s):
    return v if v >= 0 else (v - 1) & ((1 << s) - 1)


def huff_items(quant, comps):
    """(code_with_bits, length) items in the order the RTL's coder sends them to the packer."""
    pred = [0, 0, 0]
    items = []
    for blk, c in zip(quant, comps):
        t = 0 if c == 0 else 1
        dc = int(blk[0])
        d = dc - pred[c]
        pred[c] = dc
        s = _size(d)
        code, ln = DC_CODES[t][s]
        items.append(((code << s) | _bits(d, s), ln + s))
        run = 0
        for k in range(1, 64):
            v = int(blk[k])
            if v == 0:
                run += 1
                if k == 63:
                    code, ln = AC_CODES[t][0x00]           # EOB
                    items.append((code, ln))
                continue
            while run > 15:
                code, ln = AC_CODES[t][0xF0]               # ZRL
                items.append((code, ln))
                run -= 16
            s = _size(v)
            code, ln = AC_CODES[t][(run << 4) | s]
            items.append(((code << s) | _bits(v, s), ln + s))
            run = 0
    return items


def pack(items):
    """Bits to bytes: MSB first, 0x00 after each 0xFF, last byte padded with 1s."""
    out = bytearray()
    acc, n = 0, 0
    for v, ln in items:
        acc = (acc << ln) | v
        n += ln
        while n >= 8:
            b = (acc >> (n - 8)) & 0xFF
            out.append(b)
            if b == 0xFF:
                out.append(0)
            n -= 8
        acc &= (1 << n) - 1
    if n:
        b = ((acc << (8 - n)) | ((1 << (8 - n)) - 1)) & 0xFF
        out.append(b)
        if b == 0xFF:
            out.append(0)
    return bytes(out)


def encode(p565, q):
    """(H, W) uint16 RGB565 -> the scan's bytes (what the RTL streams out for one frame)."""
    d = quant_blocks(np.asarray(p565), q)
    return pack(huff_items(d["quant"], d["comps"]))


# ---- containers ---------------------------------------------------------------------------------
def _dht(cls, ident, bits, vals):
    body = bytes([cls << 4 | ident]) + bytes(bits) + bytes(vals)
    return b"\xff\xc4" + struct.pack(">H", len(body) + 2) + body


def jfif(scan, w, h, q):
    """A complete baseline JPEG file around one scan."""
    tabs = q_tables(q)
    out = bytearray(b"\xff\xd8")
    out += b"\xff\xe0" + struct.pack(">H", 16) + b"JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00"
    for i, t in enumerate(tabs):
        out += b"\xff\xdb" + struct.pack(">H", 67) + bytes([i]) + bytes(t[z] for z in ZIGZAG)
    out += b"\xff\xc0" + struct.pack(">HBHHB", 17, 8, h, w, 3)
    out += bytes([1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1])
    out += _dht(0, 0, DC_LUMA_BITS, DC_LUMA_VALS) + _dht(1, 0, AC_LUMA_BITS, AC_LUMA_VALS)
    out += _dht(0, 1, DC_CHROMA_BITS, DC_CHROMA_VALS) + _dht(1, 1, AC_CHROMA_BITS, AC_CHROMA_VALS)
    out += b"\xff\xda" + struct.pack(">HB", 12, 3) + bytes([1, 0x00, 2, 0x11, 3, 0x11, 0, 63, 0])
    out += scan + b"\xff\xd9"
    return bytes(out)


RTP_PT = 26          # JPEG (RFC 3551)
JPEG_TYPE = 1        # RFC 2435 type 1: 4:2:0 (Y sampled 2x2)


def rtp_packets(scan, w, h, q, seq, ts, ssrc, payload=1400):
    """RFC 2435 packets for one frame: 12-byte RTP header, 8-byte JPEG header, scan bytes."""
    pkts, off = [], 0
    while True:
        n = min(payload, len(scan) - off)
        last = off + n == len(scan)
        hdr = struct.pack(">BBHII", 0x80, (0x80 if last else 0) | RTP_PT, seq & 0xFFFF, ts & 0xFFFFFFFF, ssrc)
        hdr += struct.pack(">I", off & 0xFFFFFF)           # type-specific 0, then the 24-bit offset
        hdr += bytes([JPEG_TYPE, q, w // 8, h // 8])
        pkts.append(hdr + scan[off:off + n])
        off += n
        seq += 1
        if last:
            return pkts


def parse_rtp(pkt):
    """-> dict of the RTP and JPEG header fields, and the scan bytes."""
    b0, b1, seq, ts, ssrc = struct.unpack(">BBHII", pkt[:12])
    j = pkt[12:20]
    return {"v": b0 >> 6, "m": b1 >> 7, "pt": b1 & 0x7F, "seq": seq, "ts": ts, "ssrc": ssrc,
            "tspec": j[0], "off": int.from_bytes(j[1:4], "big"), "type": j[4], "q": j[5],
            "w": j[6] * 8, "h": j[7] * 8, "data": pkt[20:]}


def depacketize(pkts):
    """Packets of one or more frames -> list of (header dict of first packet, scan bytes)."""
    frames, cur, first = [], bytearray(), None
    for p in pkts:
        d = parse_rtp(p)
        if d["off"] == 0:
            cur, first = bytearray(), d
        if first is None or d["off"] != len(cur) or d["ts"] != first["ts"]:
            first = None                                   # lost the start: drop until the next one
            continue
        cur += d["data"]
        if d["m"]:
            frames.append((first, bytes(cur)))
            first = None
    return frames


# ---- test images --------------------------------------------------------------------------------
def test_image(w, h, kind="mix", seed=1):
    """RGB565 test pictures: 'bars' (colour bars), 'mix' (gradients, bars, edges, noise patch),
    'noise' (uniform random: the largest output), 'flat' (one colour)."""
    rng = np.random.default_rng(seed)
    yy, xx = np.mgrid[0:h, 0:w]
    if kind == "flat":
        rgb = np.zeros((h, w, 3), np.int64) + rng.integers(0, 256, 3)
    elif kind == "noise":
        rgb = rng.integers(0, 256, (h, w, 3))
    else:
        bars = np.array([[255, 255, 255], [255, 255, 0], [0, 255, 255], [0, 255, 0],
                         [255, 0, 255], [255, 0, 0], [0, 0, 255], [0, 0, 0]])
        rgb = bars[(xx * 8) // w]
        if kind == "mix":
            low = yy >= h // 2
            rgb = np.where(low[..., None], np.stack([xx * 255 // max(w - 1, 1), yy * 255 // max(h - 1, 1),
                                                     (xx + yy) * 255 // max(w + h - 2, 1)], -1), rgb)
            circ = (xx - w // 3) ** 2 + (yy - 2 * h // 3) ** 2 < (h // 6) ** 2
            rgb = np.where(circ[..., None], np.array([200, 40, 90]), rgb)
            patch = (xx > 3 * w // 4) & (yy > 3 * h // 4)
            rgb = np.where(patch[..., None], rng.integers(0, 256, (h, w, 3)), rgb)
    return rgb888_to_565(rgb)


def to_rgb888(p565):
    r, g, b = rgb565_to_888(p565)
    return np.stack([r, g, b], -1).astype(np.uint8)


def luma(rgb):
    rgb = rgb.astype(np.float64)
    return 0.299 * rgb[..., 0] + 0.587 * rgb[..., 1] + 0.114 * rgb[..., 2]


def psnr(a, b):
    mse = np.mean((a.astype(np.float64) - b.astype(np.float64)) ** 2)
    return 99.0 if mse == 0 else 10 * math.log10(255 ** 2 / mse)


def _selftest():
    import io
    import subprocess
    import tempfile
    from PIL import Image
    assert DCT_C.min() >= -8192 and DCT_C.max() < 8192
    # the DCT against a float DCT, on random blocks
    rng = np.random.default_rng(5)
    x = rng.integers(-128, 128, (2000, 8, 8))
    _, f = dct_blocks(x)
    cf = np.array([[_c(k) / 2 * math.cos((2 * n + 1) * k * math.pi / 16) for n in range(8)] for k in range(8)])
    ref = cf @ x @ cf.T
    err = np.abs(f / 8 - ref).max()
    print("DCT: max |int - float| = %.2f over 2000 random blocks" % err)
    assert err <= 0.5
    for w, h, kind, q in ((64, 48, "mix", 50), (320, 240, "mix", 75), (320, 240, "noise", 90),
                          (640, 480, "bars", 50), (32, 16, "flat", 1), (320, 240, "mix", 99),
                          (160, 128, "noise", 99)):
        img = test_image(w, h, kind)
        scan = encode(img, q)
        dec = np.asarray(Image.open(io.BytesIO(jfif(scan, w, h, q))).convert("RGB"))
        ref = to_rgb888(img)
        p = psnr(luma(dec), luma(ref))
        buf = io.BytesIO()
        Image.fromarray(ref).save(buf, "JPEG", quality=q, subsampling=2)
        pil = psnr(luma(np.asarray(Image.open(buf).convert("RGB"))), luma(ref))
        print("%4dx%-4d %-5s Q%-3d %6d bytes  luma PSNR %.2f dB (libjpeg at the same Q: %.2f dB, %d bytes)"
              % (w, h, kind, q, len(scan), p, pil, buf.tell()))
        assert p > min(pil - 1.0, 45.0)     # past ~45 dB the colour rounding dominates
    # ffmpeg reads the same file
    img = test_image(320, 240, "mix")
    with tempfile.TemporaryDirectory() as d:
        open(d + "/a.jpg", "wb").write(jfif(encode(img, 60), 320, 240, 60))
        raw = subprocess.run(["ffmpeg", "-v", "error", "-i", d + "/a.jpg", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"],
                             capture_output=True, check=True).stdout
        dec = np.frombuffer(raw, np.uint8).reshape(240, 320, 3)
        print("ffmpeg decode: luma PSNR %.2f dB" % psnr(luma(dec), luma(to_rgb888(img))))
    print("self-test passed")


if __name__ == "__main__":
    _selftest()

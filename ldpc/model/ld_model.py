"""Bit-exact model of the LDPC decoder (ldpc/rtl/). It is the specification: the RTL does exactly
this, integer for integer, and ldpc/dv compares the two.

The code is 802.11n's n = 1944 (ld_codes.py): rates 1/2, 2/3, 3/4, 5/6, Z = 81.

Soft input. The PC sends each codeword bit as a signed LB-bit "LLR" q in -LMAX..+LMAX
(positive = probably 0): q = clip(round(LLR / STEP)), LLR = 2 y / sigma^2 for BPSK on an
AWGN channel (channel_llr()). Inside, the decoder works in units of STEP / 2^SH: the
a-posteriori value of bit v starts as APP_v = q_v << SH.

Layered offset min-sum. One iteration walks the layers (base rows) in order 0, 1, .. mb-1; a
layer's 81 checks are independent and run side by side (81 lanes). For check c of the layer and
each of its d bits v (in ascending block-column order k = 0..d-1):
    Q_cv  = sat_QB(APP_v - R_cv)                     R_cv: this check's last message to v
    m1    = smallest of min(|Q_cv|, RM) over v, idx = the first k where it occurs, m2 = the
            smallest of the others (the second smallest, = m1 when it occurs twice)
    m1', m2' = max(m1 - OFF, 0), max(m2 - OFF, 0)   (the offset: min-sum overestimates)
    sign  s_v = Q_cv < 0, prod = xor of all s_v
    R_cv' = (k == idx ? m2' : m1'), negative when s_v xor prod
    APP_v = sat_AB(Q_cv + R_cv')
R starts at 0 for a new codeword. The decoder keeps R compressed per check: m1', m2', idx, the
d signs s_v and prod (from them it rebuilds every R_cv next iteration).

Stopping. A bit's hard decision is APP < 0 (= 1). The decoder stops after the first iteration in
which (a) no APP write changed a hard decision and (b) every check, as its layer wrote its bits,
had even parity. (a) means the decisions did not change during the iteration, so the parity
checks of (b) all saw the final decisions: H x = 0 exactly. Or it stops after maxit iterations
("not converged"). Then the information bits are the hard decisions of the first k bits.

Everything else the board does that the tests compare (the PRBS test payload, where decoded bits
land in the pictures, the error counters, the screen) is here too.
"""
import numpy as np

import ld_codes as C

Z, N, NB = C.Z, C.N, C.NB
LB = 4                  # bits of a channel value as sent (-7..7)
LMAX = (1 << (LB - 1)) - 1
STEP = 1.0              # LLR per channel unit (the PC's quantizer; tuned in ber.py --tune)
SH = 1                  # channel value << SH = the APP's units
AB = 9                  # APP bits (-255..255)
QB = 8                  # Q bits (-127..127)
RM = 31                 # largest check message magnitude (5 bits; 15 left an error floor, results.md)
OFF = 1                 # the offset
MAXIT_DEF = 12
RATE_CODE = {"1/2": 0, "2/3": 1, "3/4": 2, "5/6": 3}
RATE_OF = {v: r for r, v in RATE_CODE.items()}

# the picture: 320 x 240 pixels of 12 bits (RGB 4:4:4), sent as one bit stream, 12 bits a pixel
# MSB first (red 3..0, green 3..0, blue 3..0), pixels in raster order. Codeword i of a frame
# carries information bits i*k .. i*k + k - 1 (the last one padded with zeros).
PW, PH = 320, 240
PIC_BITS = PW * PH * 12


def sat(x, b):
    m = (1 << (b - 1)) - 1
    return np.clip(x, -m, m)


def channel_llr(rng, cw, ebn0_db, rate):
    """BPSK (bit 0 -> +1, 1 -> -1) over AWGN at Eb/N0 (dB): -> (y, LLR) float, same shape as cw"""
    R = C.k(rate) / N
    sig = np.sqrt(1.0 / (2 * R * 10 ** (ebn0_db / 10)))
    y = (1.0 - 2.0 * np.asarray(cw, np.float64)) + rng.normal(0.0, sig, np.shape(cw))
    return y, 2.0 * y / sig ** 2


def quantize(llr, step=STEP):
    """float LLRs -> the LB-bit values the PC sends"""
    return np.clip(np.round(np.asarray(llr) / step), -LMAX, LMAX).astype(np.int64)


_GI = {}


def _gidx(rate):
    """per layer: (d, Z) indices into the codeword: lane z of block k = bit col_k*Z + (z+s_k)%Z"""
    if rate not in _GI:
        _GI[rate] = [np.array([[j * Z + (z + s) % Z for z in range(Z)] for j, s in zip(cols, sh)], np.int64)
                     for cols, sh in C.rows(rate)]
    return _GI[rate]


def decode(q, rate, maxit=MAXIT_DEF):
    """q (B, N) channel values -> dict(bits (B, N) hard decisions at the stop, info (B, k),
    iters (B,) iterations run, conv (B,) stopped by the rule (else maxit ran out))"""
    q = np.atleast_2d(np.asarray(q, np.int64))
    assert (np.abs(q) <= LMAX).all()
    B = q.shape[0]
    app = q << SH
    L = _gidx(rate)
    st = [None] * len(L)
    done = np.zeros(B, bool)
    iters = np.zeros(B, np.int64)
    for _ in range(maxit):
        act = ~done
        changed = np.zeros(B, bool)
        odd = np.zeros(B, bool)
        for li, g in enumerate(L):
            d = g.shape[0]
            kk = np.arange(d)[None, :, None]
            a = app[:, g]                                    # (B, d, Z)
            if st[li] is None:
                rold = np.zeros_like(a)
            else:
                m1, m2, ix, sg = st[li]
                mag = np.where(kk == ix[:, None, :], m2[:, None, :], m1[:, None, :])
                rold = np.where(sg, -mag, mag)
            qv = sat(a - rold, QB)
            mag = np.minimum(np.abs(qv), RM)
            ix = np.argmin(mag, axis=1)                      # first occurrence
            m1 = np.take_along_axis(mag, ix[:, None, :], 1)[:, 0]
            mm = mag.copy()
            np.put_along_axis(mm, ix[:, None, :], RM + 1, 1)
            m2 = mm.min(1)
            m1 = np.maximum(m1 - OFF, 0)
            m2 = np.maximum(m2 - OFF, 0)
            s = qv < 0
            prod = np.bitwise_xor.reduce(s, axis=1)
            sg = s ^ prod[:, None, :]
            magn = np.where(kk == ix[:, None, :], m2[:, None, :], m1[:, None, :])
            an = sat(qv + np.where(sg, -magn, magn), AB)
            changed |= ((an < 0) != (a < 0)).any((1, 2))
            odd |= np.bitwise_xor.reduce(an < 0, axis=1).any(1)
            app[:, g] = np.where(act[:, None, None], an, a)
            old = st[li]
            if old is not None:
                m1 = np.where(act[:, None], m1, old[0])
                m2 = np.where(act[:, None], m2, old[1])
                ix = np.where(act[:, None], ix, old[2])
                sg = np.where(act[:, None, None], sg, old[3])
            st[li] = (m1, m2, ix, sg)
        iters[act] += 1
        done |= act & ~changed & ~odd
        if done.all():
            break
    bits = (app < 0).astype(np.uint8)
    return dict(bits=bits, info=bits[:, :C.k(rate)], iters=iters, conv=done)


# ---- the test payload: PRBS-31 ----------------------------------------------------------------
def prbs_seed(seq, cw):
    """the PRBS-31 start state for codeword cw of sequence number seq (both 16 bits)"""
    s = (((seq & 0x7FFF) << 16) | (cw & 0xFFFF)) ^ 0x5A5A5A5A
    s &= 0x7FFFFFFF
    return s if s else 1


def prbs_bits(seed, n):
    """n bits of x^31 + x^28 + 1: each bit = s[30] ^ s[27], shifted in at the bottom"""
    s = seed
    out = np.zeros(n, np.uint8)
    for i in range(n):
        b = ((s >> 30) ^ (s >> 27)) & 1
        out[i] = b
        s = ((s << 1) | b) & 0x7FFFFFFF
    return out


# ---- the datagram ------------------------------------------------------------------------------
PORT, CPORT = 28600, 28601
HDR = 8
DLEN = HDR + N // 2             # 980 bytes: 8 header + 1944 values, two to a byte
F_TEST = 2                      # flags bit 1: the payload is the PRBS, count errors, no pictures


def datagram(q, rate, cw, seq=0, maxit=MAXIT_DEF, test=False):
    """'L' 'D' flags (rate | maxit << 2) cw(16, big-endian) seq(16) then the N values, two to a
    byte, the even bit in the high nibble (4-bit two's complement)"""
    q = np.asarray(q, np.int64).reshape(N)
    nib = (q & 15).astype(np.uint8)
    body = (nib[0::2] << 4) | nib[1::2]
    hdr = bytes([ord("L"), ord("D"), F_TEST if test else 0, RATE_CODE[rate] | ((maxit & 63) << 2),
                 (cw >> 8) & 255, cw & 255, (seq >> 8) & 255, seq & 255])
    return hdr + body.tobytes()


def maxit_of(b):
    """header byte 3 -> iterations (0 means 64)"""
    m = (b >> 2) & 63
    return m if m else 64


# ---- the pictures ------------------------------------------------------------------------------
def n_cw(rate):
    return -(-PIC_BITS // C.k(rate))


def picture_bits(rgb12):
    """(PH, PW) 12-bit pixels -> the bit stream (PIC_BITS,)"""
    p = np.asarray(rgb12, np.int64).reshape(-1)
    return ((p[:, None] >> np.arange(11, -1, -1)[None, :]) & 1).astype(np.uint8).reshape(-1)


def picture_info(rgb12, rate):
    """-> (n_cw, k) information words of a picture"""
    kk = C.k(rate)
    b = picture_bits(rgb12)
    n = n_cw(rate)
    pad = np.zeros(n * kk, np.uint8)
    pad[:len(b)] = b
    return pad.reshape(n, kk)


def bits_to_picture(bits):
    b = np.asarray(bits[:PIC_BITS], np.int64).reshape(-1, 12)
    return (b << np.arange(11, -1, -1)[None, :]).sum(1).reshape(PH, PW)


def rgb_to_12(img):
    """(h, w, 3) uint8 -> 12-bit pixels (truncated to 4 bits a colour)"""
    a = np.asarray(img, np.int64) >> 4
    return (a[..., 0] << 8) | (a[..., 1] << 4) | a[..., 2]


class Board:
    """what the board keeps: the two pictures (channel hard decisions, decoded) and the counters,
    after each decoded codeword (apply()). The counters are the status reply's."""

    def __init__(self):
        self.raw = np.zeros(PIC_BITS, np.uint8)
        self.dec = np.zeros(PIC_BITS, np.uint8)
        self.cnt = dict(cw=0, unconv=0, iters=0, fixed=0, tbits=0, raw_err=0, dec_err=0, cw_err=0, tcw=0)

    def apply(self, q, rate, cw, seq=0, maxit=MAXIT_DEF, test=False):
        r = decode(q[None, :], rate, maxit)
        kk = C.k(rate)
        info = r["info"][0]
        raw = (np.asarray(q)[:kk] < 0).astype(np.uint8)
        c = self.cnt
        c["cw"] += 1
        c["unconv"] += int(not r["conv"][0])
        c["iters"] += int(r["iters"][0])
        c["fixed"] += int((info != raw).sum())
        if test:
            e = prbs_bits(prbs_seed(seq, cw), kk)
            c["tcw"] += 1
            c["tbits"] += kk
            c["raw_err"] += int((raw != e).sum())
            de = int((info != e).sum())
            c["dec_err"] += de
            c["cw_err"] += int(de > 0)
        else:
            lo = cw * kk
            if lo < PIC_BITS:
                hi = min(lo + kk, PIC_BITS)
                self.raw[lo:hi] = raw[:hi - lo]
                self.dec[lo:hi] = info[:hi - lo]
        return r

    def pictures(self):
        return bits_to_picture(self.raw), bits_to_picture(self.dec)


# ---- the screen (ldpc/rtl/ld_vga.sv) -------------------------------------------------------------
ROWS = {  # text row: (label, value name or None, tenths)
    0: ("RECEIVED            DECODED", None, False),
    3: ("CODEWORDS", "cw", False),
    4: ("CODEWORDS PER SECOND", "cws", False),
    5: ("AVERAGE ITERATIONS", "avg", True),
    6: ("MAXIMUM ITERATIONS", "maxit", False),
    7: ("NOT CONVERGED", "unconv", False),
    8: ("BITS CORRECTED", "fixed", False),
    10: ("TEST BITS CHECKED", "tbits", False),
    11: ("BIT ERRORS BEFORE", "raw_err", False),
    12: ("BIT ERRORS AFTER", "dec_err", False),
    13: ("CODEWORDS WITH ERRORS", "cw_err", False),
    14: ("BAD DATAGRAMS", "bad", False),
}


def _font():
    import os
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "chesshw", "gfx"))
    import ch_art
    return ch_art


def text_row(r, rate, vals):
    """the 40 characters of text row r"""
    line = [" "] * 40
    if r == 2:
        lab, name, dp = "LDPC 1944 RATE " + rate, None, False
    elif r in ROWS:
        lab, name, dp = ROWS[r]
    else:
        return "".join(line)
    for i, c in enumerate(lab):
        line[1 + i] = c
    if name is not None:
        v = int(vals.get(name, 0))
        s = ("%d.%d" % (v // 10, v % 10)) if dp else ("%d" % v)
        s = s[-12:]
        for i, c in enumerate(reversed(s)):
            line[38 - i] = c
    return "".join(line)


def screen(raw_pic, dec_pic, rate, vals):
    """(480, 640) 12-bit pixels as the VGA pins show them. vals: cw cws avg (tenths) maxit unconv
    fixed tbits raw_err dec_err cw_err bad"""
    A = _font()
    out = np.zeros((480, 640), np.int64)
    out[:240, :320] = raw_pic
    out[:240, 320:] = dec_pic
    for r in range(15):
        line = text_row(r, rate, vals)
        col = 0xEE2 if r in (0, 2) else 0xCCC
        for ci, c in enumerate(line):
            if c == " ":
                continue
            rows = A.font_rows(c)
            for gy in range(8):
                for gx in range(8):
                    if rows[gy][gx] == "#":
                        y0, x0 = 240 + 16 * r + 2 * gy, 16 * ci + 2 * gx
                        out[y0:y0 + 2, x0:x0 + 2] = col
    return out

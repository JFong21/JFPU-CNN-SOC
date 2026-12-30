"""Bit-exact model of the hardware MPEG-1 video decoder (mpeg/rtl): the specification the RTL is
tested against, and itself tested against ffmpeg and libmpeg2 (dv/test_model.py).

What it decodes: MPEG-1 video elementary streams (ISO/IEC 11172-2), I, P and B pictures, up to
320x240 (20 x 15 macroblocks), any quantizer matrices, full- and half-pel vectors, f_code 1..7.
Not supported (the pictures are skipped and counted): D pictures, larger pictures, MPEG-2.

Where it follows ffmpeg rather than nothing in particular: the inverse DCT is ffmpeg's "simple"
integer IDCT (libavcodec/simple_idct_template.c, 8-bit), so for legal streams the output is meant
to equal `ffmpeg -idct simple -cpuflags 0` bit for bit. MPEG-1 only asks an IDCT to be within
IEEE 1180 of the exact one, which this one is (test_model.py checks it).

Where it follows the standard and ffmpeg doesn't (only matters for streams no real encoder
writes): dequantized coefficients are clamped to -2048..2047 and a coefficient that dequantizes
to 0 stays 0; a skipped macroblock in a B picture with full-pel vectors doubles the vector like
any other full-pel vector.

What the hardware does about damaged data (the parts a standard leaves open):
  * the input is bytes plus "gap" marks (a lost or dropped datagram). Reading any bit past a gap
    while parsing a header or slice is an error; the start-code search steps over gaps. One
    exception: after a macroblock, nothing but zero bits before a gap ends the slice cleanly
    (a stream cut just after its last slice, then the player's end-of-stream mark: EOS below).
  * an error (gap, impossible code, coefficient index past 63, macroblock outside the picture,
    quantizer 0, skip in an I picture, B skip after intra, slice out of order) abandons the
    slice: the decoder looks for the next start code.
  * macroblocks a picture didn't decode are filled in when the picture ends (the next picture,
    sequence, GOP or sequence end start code): copied from the reference picture decoded last
    (an I or P picture), or the forward reference for a B picture, or mid-grey if there is none.
  * P pictures before the first I, and B pictures without two references, are skipped.
  * display order: a B picture goes to the display queue when it starts, an I or P picture when
    the next I or P picture starts, or at a sequence end code (which also forgets the
    references, as does a sequence header with a new picture size).
"""
import numpy as np

try:
    from . import mp_tables as T
except ImportError:
    import mp_tables as T

MAXW, MAXH = 320, 240
GAP = None                      # a gap mark in the input list


class Gap(Exception):
    """A read crossed a gap mark, or a code was impossible: abandon the slice."""


class SyntaxErr(Gap):
    pass


class EndOfData(Exception):
    """The input ran out: the hardware would wait for more bytes."""


# ---- variable-length code lookup --------------------------------------------------------------
def _lut(codes, maxlen):
    """codes: list of (code string, value). Returns (lut value array, lut len array) indexed by
    the next maxlen bits; len 0 = no code."""
    val = [None] * (1 << maxlen)
    ln = [0] * (1 << maxlen)
    for c, v in codes:
        n = len(c)
        base = int(c, 2) << (maxlen - n)
        for k in range(1 << (maxlen - n)):
            assert ln[base + k] == 0, c
            val[base + k] = v
            ln[base + k] = n
    return val, ln


MBA_END, MBA_ESC, MBA_STUFF = 'end', 'esc', 'stuff'
LUT_MBA = _lut([(c, i + 1) for i, c in enumerate(T.MB_ADDR_INC)] +
               [(T.MB_ESCAPE, MBA_ESC), (T.MB_STUFFING, MBA_STUFF), ('00000000', MBA_END)], 11)
LUT_TYPE = {1: _lut(list(T.MB_TYPE_I.items()), 6), 2: _lut(list(T.MB_TYPE_P.items()), 6),
            3: _lut(list(T.MB_TYPE_B.items()), 6)}
LUT_CBP = _lut([(c, v) for v, c in T.CBP.items()], 9)
LUT_MV = _lut([(c, m) for m, c in enumerate(T.MOTION)], 11)
LUT_DCL = _lut([(c, s) for s, c in enumerate(T.DC_LUM)], 8)
LUT_DCC = _lut([(c, s) for s, c in enumerate(T.DC_CHR)], 8)
DCT_EOB_V, DCT_ESC_V = 'eob', 'esc'
LUT_DCT = _lut([(c, (r, l)) for r, l, c in T.DCT_NEXT] +
               [(T.DCT_EOB, DCT_EOB_V), (T.DCT_ESCAPE, DCT_ESC_V)], 16)
ZZ = np.array(T.ZIGZAG)
DEF_INTRA_ZZ = [T.DEFAULT_INTRA[T.ZIGZAG[i]] for i in range(64)]   # by zigzag index
DEF_INTER_ZZ = [T.DEFAULT_NON_INTRA[T.ZIGZAG[i]] for i in range(64)]


# ---- the bit reader ------------------------------------------------------------------------
class Bits:
    """Bytes with gap marks. pos counts bits. A gap g is a mark before byte g."""

    def __init__(self, items):
        data = bytearray()
        gaps = []
        for it in items:
            if it is GAP:
                if not gaps or gaps[-1] != len(data):
                    gaps.append(len(data))
            else:
                data += it
        self.data = bytes(data)
        self.nbits = 8 * len(self.data)
        self.gaps = gaps            # sorted byte positions, consumed from the front
        self.gi = 0                 # first gap not yet stepped over
        self.pos = 0

    def _limit(self):
        """Bits that may be read before a gap: (limit bit position, is it a gap)."""
        while self.gi < len(self.gaps) and 8 * self.gaps[self.gi] < self.pos:
            self.gi += 1            # (can't happen: reads never cross a gap)
        if self.gi < len(self.gaps):
            return 8 * self.gaps[self.gi], True
        return self.nbits, False

    def _peek_raw(self, n, lim):
        """n bits from pos, zero past lim."""
        v = 0
        p = self.pos
        for _ in range(n):
            b = 0
            if p < lim:
                b = (self.data[p >> 3] >> (7 - (p & 7))) & 1
            v = (v << 1) | b
            p += 1
        return v

    def read(self, n):
        lim, gap = self._limit()
        if self.pos + n > lim:
            if gap:
                raise Gap('read past a gap')
            raise EndOfData()
        v = self._peek_raw(n, lim)
        self.pos += n
        return v

    def vlc(self, lut, maxlen):
        """Decode one code. The hardware decodes the next maxlen bits with zeros past a gap or
        the end of what it holds, and accepts the code only if all its bits are real."""
        lim, gap = self._limit()
        idx = self._peek_raw(maxlen, lim)
        val, ln = lut
        n = ln[idx]
        avail = lim - self.pos
        if n == 0:
            if avail >= maxlen:
                raise SyntaxErr('no such code')
            if gap:
                raise Gap('code runs into a gap')
            raise EndOfData()
        if n > avail:
            if gap:
                raise Gap('code runs into a gap')
            raise EndOfData()
        self.pos += n
        return val[idx]

    def only_zeros_to_gap(self):
        """Is a gap mark less than 11 bits on (too few for a macroblock address code), with nothing
        but zero bits before it? (With more, the code decoder sees a slice end or an error.)"""
        lim, gap = self._limit()
        return gap and lim - self.pos < 11 and self._peek_raw(lim - self.pos, lim) == 0

    def peek_vlc(self, lut, maxlen):
        """Like vlc() but don't consume: (value, length)."""
        p = self.pos
        v = self.vlc(lut, maxlen)
        n = self.pos - p
        self.pos = p
        return v, n

    def next_start_code(self):
        """Byte-align, then find 00 00 01 xx; returns xx. Steps over gap marks (a mark restarts
        the pattern)."""
        self.pos = (self.pos + 7) & ~7
        state = 0                   # zeros seen (0, 1, 2+), 3 = 00 00 01 seen
        while True:
            k = self.pos >> 3
            if self.gi < len(self.gaps) and self.gaps[self.gi] == k:
                self.gi += 1
                state = 0
                continue
            if k >= len(self.data):
                raise EndOfData()
            b = self.data[k]
            self.pos += 8
            if state == 3:
                return b
            if b == 0:
                state = min(state + 1, 2)
            elif b == 1 and state == 2:
                state = 3
            else:
                state = 0


# ---- inverse DCT: ffmpeg's simple IDCT, 8-bit, vectorized over blocks -------------------------
W1, W2, W3, W4, W5, W6, W7 = 22725, 21407, 19266, 16383, 12873, 8867, 4520


def _wrap(x, bits):
    m = (1 << bits) - 1
    x = x & m
    return np.where(x >> (bits - 1), x - (1 << bits), x)


def _idct_1d(r, rnd_add, col):
    """r: list of 8 arrays (positions 0..7). Returns the 8 outputs as 32-bit-wrapped sums."""
    if col:
        a0 = W4 * (r[0] + rnd_add)
    else:
        a0 = W4 * r[0] + rnd_add
    a1, a2, a3 = a0, a0, a0
    a0 = a0 + W2 * r[2]
    a1 = a1 + W6 * r[2]
    a2 = a2 - W6 * r[2]
    a3 = a3 - W2 * r[2]
    b0 = W1 * r[1] + W3 * r[3]
    b1 = W3 * r[1] - W7 * r[3]
    b2 = W5 * r[1] - W1 * r[3]
    b3 = W7 * r[1] - W5 * r[3]
    a0 = a0 + W4 * r[4] + W6 * r[6]
    a1 = a1 - W4 * r[4] - W2 * r[6]
    a2 = a2 - W4 * r[4] + W2 * r[6]
    a3 = a3 + W4 * r[4] - W6 * r[6]
    b0 = b0 + W5 * r[5] + W7 * r[7]
    b1 = b1 - W1 * r[5] - W5 * r[7]
    b2 = b2 + W7 * r[5] + W3 * r[7]
    b3 = b3 + W3 * r[5] - W1 * r[7]
    return [_wrap(v, 32) for v in (a0 + b0, a1 + b1, a2 + b2, a3 + b3,
                                   a3 - b3, a2 - b2, a1 - b1, a0 - b0)]


def idct(blocks):
    """blocks: (N, 64) ints in natural order (rows of 8), already clamped to 12 bits.
    Returns (N, 64) residuals (the column pass's output before any clipping)."""
    c = np.asarray(blocks, dtype=np.int64).reshape(-1, 8, 8)
    # rows
    r = [c[:, :, k] for k in range(8)]
    out = _idct_1d(r, 1 << 10, False)
    rows = np.stack([_wrap(o >> 11, 16) for o in out], axis=2)
    dc_only = np.all(c[:, :, 1:] == 0, axis=2)
    rows = np.where(dc_only[:, :, None], _wrap(c[:, :, 0:1] * 8, 16), rows)
    # columns
    k = [rows[:, j, :] for j in range(8)]
    out = _idct_1d(k, 32, True)
    res = np.stack([o >> 20 for o in out], axis=1)
    return res.reshape(-1, 64)


# ---- pictures -------------------------------------------------------------------------------
class Picture:
    def __init__(self, pid, ptype, mbw, mbh, w, h):
        self.id = pid
        self.type = ptype           # 'I', 'P', 'B'
        self.mbw, self.mbh, self.w, self.h = mbw, mbh, w, h
        self.Y = np.zeros((MAXH, MAXW), np.uint8)
        self.Cb = np.zeros((MAXH // 2, MAXW // 2), np.uint8)
        self.Cr = np.zeros((MAXH // 2, MAXW // 2), np.uint8)
        self.concealed = 0

    def planes(self):
        return (self.Y, self.Cb, self.Cr)

    def crop(self):
        """The picture's displayed part as ffmpeg writes it (yuv420p)."""
        w, h = self.w, self.h
        cw, ch = (w + 1) // 2, (h + 1) // 2
        return self.Y[:h, :w], self.Cb[:ch, :cw], self.Cr[:ch, :cw]


def _wrap_int(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def _tz_half(v):
    """C's v / 2 (truncation toward zero)."""
    return v // 2 if v >= 0 else -((-v) // 2)


def predict(ref, x0, y0, mx, my, wlim, hlim):
    """8x8 prediction from plane ref at (x0, y0) moved by (mx, my) half pels, with the
    coordinates clamped to the coded picture (wlim x hlim)."""
    ix, hx = mx >> 1, mx & 1
    iy, hy = my >> 1, my & 1
    cols = np.clip(np.arange(x0 + ix, x0 + ix + 9), 0, wlim - 1)
    rows = np.clip(np.arange(y0 + iy, y0 + iy + 9), 0, hlim - 1)
    a = ref[np.ix_(rows, cols)].astype(np.int32)
    if hx and hy:
        return (a[:8, :8] + a[:8, 1:9] + a[1:9, :8] + a[1:9, 1:9] + 2) >> 2
    if hx:
        return (a[:8, :8] + a[:8, 1:9] + 1) >> 1
    if hy:
        return (a[:8, :8] + a[1:9, :8] + 1) >> 1
    return a[:8, :8]


class Decoder:
    def __init__(self):
        self.seq_ok = False
        self.w = self.h = 0
        self.mbw = self.mbh = 0
        self.rate = 30
        self.qi = list(DEF_INTRA_ZZ)
        self.qn = list(DEF_INTER_ZZ)
        self.prev_ref = None        # the older reference (a B picture's forward one)
        self.last_ref = None        # the newer one (a P picture's, a B picture's backward one)
        self.cur = None             # picture being decoded
        self.npic = 0
        # what the hardware reports
        self.done = []              # completed pictures, in decode order
        self.shown = []             # display order: picture ids as they enter the queue
        self.errors = 0
        self.skipped = 0
        self.concealed = 0
        self.just_seq = False

    # -- top level ---------------------------------------------------------------------------
    def run(self, items):
        self.bs = Bits(items)
        try:
            while True:
                code = self.bs.next_start_code()
                just_seq, self.just_seq = self.just_seq, False
                try:
                    if code == 0xB3:
                        self.end_picture()
                        self.sequence_header()
                    elif code == 0xB8:
                        self.end_picture()
                    elif code == 0x00:
                        self.end_picture()
                        self.picture_header()
                    elif 0x01 <= code <= 0xAF:
                        if self.cur is not None:
                            self.slice(code)
                    elif code == 0xB7:
                        self.end_picture()
                        self.forget_refs()
                    elif code == 0xB5 and just_seq:
                        self.seq_ok = False         # an MPEG-2 sequence extension
                except Gap:
                    self.errors += 1
        except EndOfData:
            pass
        return self

    def forget_refs(self):
        if self.last_ref is not None:
            self.shown.append(self.last_ref.id)
        self.prev_ref = self.last_ref = None

    def sequence_header(self):
        try:
            self._sequence_header()
        except Gap:
            # a damaged sequence header: nothing decodes until the next good one
            self.seq_ok = False
            self.forget_refs()
            raise

    def _sequence_header(self):
        rd = self.bs.read
        w, h = rd(12), rd(12)
        rd(4)                       # pel aspect ratio
        rate = rd(4)
        rd(18), rd(1), rd(10), rd(1)  # bit rate, marker, VBV buffer size, constrained flag
        qi = list(DEF_INTRA_ZZ)
        qn = list(DEF_INTER_ZZ)
        if rd(1):
            qi = [rd(8) for _ in range(64)]
        if rd(1):
            qn = [rd(8) for _ in range(64)]
        ok = 0 < w <= MAXW and 0 < h <= MAXH
        if not ok or (w, h) != (self.w, self.h):
            self.forget_refs()      # a new size: the references can't be used
        self.w, self.h = w, h
        self.mbw, self.mbh = (w + 15) >> 4, (h + 15) >> 4
        self.rate = T.PICTURE_RATE.get(rate, 30)
        self.qi, self.qn = qi, qn
        self.seq_ok = ok
        self.just_seq = True

    def picture_header(self):
        rd = self.bs.read
        rd(10)                      # temporal reference
        ptype = rd(3)
        rd(16)                      # VBV delay
        fpf = ffc = fpb = fbc = 0
        if ptype in (2, 3):
            fpf, ffc = rd(1), rd(3)
        if ptype == 3:
            fpb, fbc = rd(1), rd(3)
        while rd(1):
            rd(8)
        ok = self.seq_ok and ptype in (1, 2, 3)
        if ptype == 2 and (ffc == 0 or self.last_ref is None):
            ok = False
        if ptype == 3 and (ffc == 0 or fbc == 0 or self.prev_ref is None):
            ok = False
        if not ok:
            self.skipped += 1
            return
        t = 'IPB'[ptype - 1]
        pic = Picture(self.npic, t, self.mbw, self.mbh, self.w, self.h)
        self.npic += 1
        self.fpel = (fpf, fpb)
        self.fcode = (ffc, fbc)
        if t == 'B':
            self.shown.append(pic.id)
        else:
            if self.last_ref is not None:
                self.shown.append(self.last_ref.id)
            self.prev_ref = self.last_ref
            self.last_ref = pic
        self.cur = pic
        self.expect = 0             # next macroblock address not yet decoded

    def end_picture(self):
        pic = self.cur
        if pic is None:
            return
        self.conceal_to(pic.mbw * pic.mbh)
        self.done.append(pic)
        self.cur = None

    def conceal_to(self, addr):
        pic = self.cur
        src = self.prev_ref if pic.type == 'B' else (self.prev_ref if pic.type != 'B' else None)
        # an I or P picture is already last_ref: its source is the reference before it
        while self.expect < addr:
            a = self.expect
            mx, my = a % pic.mbw, a // pic.mbw
            for b in range(6):
                pl, x0, y0, _, _ = self.block_geom(b, mx, my)
                if src is None:
                    pic.planes()[pl][y0:y0 + 8, x0:x0 + 8] = 128
                else:
                    pic.planes()[pl][y0:y0 + 8, x0:x0 + 8] = src.planes()[pl][y0:y0 + 8, x0:x0 + 8]
            pic.concealed += 1
            self.concealed += 1
            self.expect += 1

    def block_geom(self, b, mx, my):
        """(plane, x, y, coded width, coded height) of block b of macroblock (mx, my)."""
        if b < 4:
            return 0, mx * 16 + 8 * (b & 1), my * 16 + 8 * (b >> 1), self.cur.mbw * 16, self.cur.mbh * 16
        return b - 3, mx * 8, my * 8, self.cur.mbw * 8, self.cur.mbh * 8

    # -- slices and macroblocks ----------------------------------------------------------------
    def slice(self, vpos):
        bs = self.bs
        pic = self.cur
        if vpos > pic.mbh:
            raise SyntaxErr('slice below the picture')
        q = bs.read(5)
        if q == 0:
            raise SyntaxErr('quantizer 0')
        while bs.read(1):
            bs.read(8)
        self.q = q
        self.dc = [128, 128, 128]
        self.pmv = [[0, 0], [0, 0]]  # forward, backward vector predictors (in f units)
        self.prev = None            # previous macroblock: (flags, mv forward, mv backward)
        total = pic.mbw * pic.mbh
        addr = (vpos - 1) * pic.mbw - 1
        first = True
        while True:
            inc = 0
            while True:
                if not first and inc == 0 and bs.only_zeros_to_gap():
                    return              # stuffing, then the stream's end or a hole: the slice is over
                v = bs.vlc(LUT_MBA, 11)
                if v == MBA_ESC:
                    inc += 33
                elif v == MBA_STUFF:
                    pass
                elif v == MBA_END:
                    bs.pos -= 8         # (the zeros belong to the next start code)
                    if first or inc:
                        raise SyntaxErr('slice ends without a macroblock')
                    return
                else:
                    inc += v
                    break
            if first:
                if inc > pic.mbw:
                    raise SyntaxErr('slice starts past its row')
                addr += inc
                if addr >= total:
                    raise SyntaxErr('slice starts past the picture')
                if addr < self.expect:
                    raise SyntaxErr('slice out of order')
                self.conceal_to(addr)
                first = False
            else:
                if inc > 1:
                    if pic.type == 'I':
                        raise SyntaxErr('skipped macroblock in an I picture')
                    if pic.type == 'B' and self.prev[0] & T.INTRA:
                        raise SyntaxErr('B skip after intra')
                    for k in range(1, inc):
                        if addr + k >= total:
                            raise SyntaxErr('skip past the picture')
                        self.skipped_mb(addr + k)
                addr += inc
                if addr >= total:
                    raise SyntaxErr('macroblock past the picture')
            self.macroblock(addr)

    def skipped_mb(self, addr):
        pic = self.cur
        self.dc = [128, 128, 128]
        if pic.type == 'P':
            self.pmv[0] = [0, 0]
            self.reconstruct(addr, T.FWD, (0, 0), None, 0, None)
        else:
            flags, mvf, mvb = self.prev
            self.reconstruct(addr, flags & (T.FWD | T.BWD), mvf, mvb, 0, None)
        self.expect = addr + 1

    def motion(self, d):
        """One vector (direction d: 0 forward, 1 backward) -> vector in half pels."""
        bs = self.bs
        fc = self.fcode[d]
        shift = fc - 1
        out = []
        for k in range(2):
            m = bs.vlc(LUT_MV, 11)
            v = self.pmv[d][k]
            if m:
                s = bs.read(1)
                delta = m
                if shift:
                    delta = (((m - 1) << shift) | bs.read(shift)) + 1
                v += -delta if s else delta
                bits = 5 + shift
                v &= (1 << bits) - 1
                if v >> (bits - 1):
                    v -= 1 << bits
            self.pmv[d][k] = v
            out.append(v)
        if self.fpel[d]:
            return (2 * out[0], 2 * out[1])
        return (out[0], out[1])

    def macroblock(self, addr):
        bs = self.bs
        pic = self.cur
        t = 'IPB'.index(pic.type) + 1
        flags = bs.vlc(LUT_TYPE[t], 6)
        if flags & T.QUANT:
            q = bs.read(5)
            if q == 0:
                raise SyntaxErr('quantizer 0')
            self.q = q
        mvf = mvb = None
        if flags & T.FWD:
            mvf = self.motion(0)
        if flags & T.BWD:
            mvb = self.motion(1)
        if flags & T.INTRA:
            self.pmv = [[0, 0], [0, 0]]
            cbp = 63
        elif flags & T.PAT:
            cbp = bs.vlc(LUT_CBP, 9)
        else:
            cbp = 0
        if pic.type == 'P' and not flags & (T.FWD | T.INTRA):
            self.pmv[0] = [0, 0]
            mvf = (0, 0)
            flags |= T.FWD
        coefs = []
        for b in range(6):
            if cbp & (32 >> b):
                coefs.append(self.block(b, flags & T.INTRA))
            else:
                coefs.append(None)
        if not flags & T.INTRA:
            self.dc = [128, 128, 128]
        self.prev = (flags, mvf, mvb)
        self.reconstruct(addr, flags, mvf, mvb, flags & T.INTRA, coefs)
        self.expect = addr + 1

    def block(self, b, intra):
        bs = self.bs
        c = [0] * 64
        q = self.q
        i = 0
        if intra:
            size = bs.vlc(LUT_DCL if b < 4 else LUT_DCC, 8)
            diff = 0
            if size:
                v = bs.read(size)
                diff = v if v >> (size - 1) else v - (1 << size) + 1
            comp = 0 if b < 4 else b - 3
            self.dc[comp] = _wrap_int(self.dc[comp] + diff, 11)
            c[0] = max(-2048, min(2047, self.dc[comp] * 8))
            qm = self.qi
            first = False
        else:
            qm = self.qn
            first = True
            i = -1
        while True:
            if first and self._next_bit_is_one():
                s = bs.read(2) & 1
                run, level = 0, -1 if s else 1
            else:
                v = bs.vlc(LUT_DCT, 16)
                if v == DCT_EOB_V:
                    if first:
                        raise SyntaxErr('end of block first')   # (can't decode: '10' is +1)
                    break
                if v == DCT_ESC_V:
                    run = bs.read(6)
                    level = bs.read(8)
                    if level == 0:
                        level = bs.read(8)
                    elif level == 128:
                        level = bs.read(8) - 256
                    elif level > 128:
                        level -= 256
                else:
                    run, level = v
                    if bs.read(1):
                        level = -level
            first = False
            i += run + 1
            if i > 63:
                raise SyntaxErr('coefficient index past 63')
            a = abs(level)
            if intra:
                r = (2 * a * q * qm[i]) >> 4
            else:
                r = ((2 * a + 1) * q * qm[i]) >> 4
            if r and not r & 1:
                r -= 1
            if level < 0:
                r = -r
            c[T.ZIGZAG[i]] = max(-2048, min(2047, r))
        return c

    def _next_bit_is_one(self):
        lim, gap = self.bs._limit()
        if self.bs.pos >= lim:
            if gap:
                raise Gap('code runs into a gap')
            raise EndOfData()
        return self.bs._peek_raw(1, lim) == 1

    # -- reconstruction ------------------------------------------------------------------------
    def reconstruct(self, addr, flags, mvf, mvb, intra, coefs):
        pic = self.cur
        mx, my = addr % pic.mbw, addr // pic.mbw
        res = [None] * 6
        if coefs is not None:
            idx = [b for b in range(6) if coefs[b] is not None]
            if idx:
                out = idct(np.array([coefs[b] for b in idx]))
                for n, b in enumerate(idx):
                    res[b] = out[n].reshape(8, 8)
        fref = self.prev_ref if pic.type == 'B' else self.prev_ref
        # a P picture's reference is the one before it (it is last_ref itself now)
        bref = self.last_ref if pic.type == 'B' else None
        for b in range(6):
            pl, x0, y0, wl, hl = self.block_geom(b, mx, my)
            if intra:
                p = np.zeros((8, 8), np.int32)
            else:
                preds = []
                for d, (mv, ref) in enumerate(((mvf, fref), (mvb, bref))):
                    if not flags & (T.FWD if d == 0 else T.BWD):
                        continue
                    vx, vy = mv
                    if b >= 4:
                        vx, vy = _tz_half(vx), _tz_half(vy)
                    preds.append(predict(ref.planes()[pl], x0, y0, vx, vy, wl, hl))
                p = preds[0] if len(preds) == 1 else (preds[0] + preds[1] + 1) >> 1
            if res[b] is not None:
                p = p + res[b]
            pic.planes()[pl][y0:y0 + 8, x0:x0 + 8] = np.clip(p, 0, 255)


SEQ_END = b'\x00\x00\x01\xb7'
# What the player puts in at the end of a stream (an 'E' from the PC, the timeout, or a new
# stream starting): a gap mark, then a sequence end code. The mark makes sure the end code is
# seen whatever the stream was cut in the middle of: the parser gives up on any code or header
# that runs into the mark (a bare end code could be read as the rest of a cut header or code),
# then finds the end code; the last picture is finished and shown, the references forgotten.
EOS = (GAP, SEQ_END)


def decode(items, eos=True):
    """Decode a list of bytes objects / GAP marks. Returns the Decoder (done, shown, counters).
    eos: append EOS (gap mark + sequence end code), as the player does at the end of a stream."""
    items = list(items)
    if eos:
        items.extend(EOS)
    return Decoder().run(items)


def display_frames(dec):
    """Pictures in display order (as the queue receives them), cropped like ffmpeg's output."""
    by_id = {p.id: p for p in dec.done}
    return [by_id[i] for i in dec.shown if i in by_id]

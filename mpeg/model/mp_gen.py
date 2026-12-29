"""Random-syntax MPEG-1 video streams: legal streams that use the parts of the syntax real
encoders rarely do (escapes of both lengths, long skip runs with macroblock escapes, stuffing,
slices that start mid-row and run across rows, every macroblock type, f_code 1..7, full-pel
vectors, custom quantizer matrices, extra picture/slice information, user data).

The pictures are noise (random coefficients), not video: the point is the syntax. Whether a
stream is decoded right is judged by ffmpeg and libmpeg2 (dv/test_model.py), not by the model,
so a table or rule misread the same way here and in the model still shows up.

Kept inside what ffmpeg and the standard agree on (mp_model.py's header lists where they part):
dequantized coefficients stay within -2048..2047, matrix entries are >= 8 (so no coefficient
dequantizes to 0), B pictures don't use full-pel vectors, vectors stay inside the picture.

    python3 mp_gen.py <seed> <out.m1v>
"""
import sys
import random

try:
    from . import mp_tables as T
except ImportError:
    import mp_tables as T


class Bits:
    def __init__(self):
        self.b = []

    def put(self, v, n):
        for k in range(n - 1, -1, -1):
            self.b.append((v >> k) & 1)

    def code(self, s):
        self.b.extend(int(c) for c in s)

    def align(self):
        while len(self.b) % 8:
            self.b.append(0)

    def start(self, code):
        self.align()
        self.put(0x000001, 24)
        self.put(code, 8)

    def bytes(self):
        self.align()
        out = bytearray()
        for k in range(0, len(self.b), 8):
            v = 0
            for x in self.b[k:k + 8]:
                v = (v << 1) | x
            out.append(v)
        return bytes(out)


DCT = {(r, l): c for r, l, c in T.DCT_NEXT}
ZZ_INTRA = [T.DEFAULT_INTRA[T.ZIGZAG[i]] for i in range(64)]


class Gen:
    def __init__(self, seed, w=None, h=None, npics=None, tame=False):
        """tame: keep each block's dequantized coefficients small (sum of magnitudes <= 1500),
        so the inverse DCT never nears overflow and any IEEE 1180 IDCT gives nearly the same
        pixels (for comparing with decoders whose IDCT differs, such as libmpeg2)."""
        self.r = random.Random(seed)
        self.tame = tame
        r = self.r
        self.w = w or r.choice([r.randrange(16, 321), 320, 176, r.randrange(1, 21) * 16])
        self.h = h or r.choice([r.randrange(16, 241), 240, 144, r.randrange(1, 16) * 16])
        self.mbw, self.mbh = (self.w + 15) // 16, (self.h + 15) // 16
        self.npics = npics or r.randrange(4, 9)
        self.bs = Bits()

    # -- headers --------------------------------------------------------------------------------
    def sequence_header(self):
        r, bs = self.r, self.bs
        bs.start(0xB3)
        bs.put(self.w, 12)
        bs.put(self.h, 12)
        bs.put(1, 4)                      # square pels
        bs.put(r.choice([2, 3, 5]), 4)    # 24, 25, 30 fps
        bs.put(0x3FFFF, 18)               # variable bit rate
        bs.put(1, 1)
        bs.put(r.randrange(1, 1024), 10)  # VBV buffer size
        bs.put(0, 1)                      # not constrained parameters
        self.qi = list(ZZ_INTRA)
        self.qn = [16] * 64
        if r.random() < 0.5:
            self.qi = [8] + [r.randrange(8, 256) for _ in range(63)]
            bs.put(1, 1)
            for v in self.qi:
                bs.put(v, 8)
        else:
            bs.put(0, 1)
        if r.random() < 0.5:
            self.qn = [r.randrange(8, 256) for _ in range(64)]
            bs.put(1, 1)
            for v in self.qn:
                bs.put(v, 8)
        else:
            bs.put(0, 1)
        if r.random() < 0.3:
            self.user_data()

    def user_data(self):
        self.bs.start(0xB2)
        for _ in range(self.r.randrange(1, 12)):
            self.bs.put(self.r.choice([0x20, 0x41, 0x7E, 0xFF, 0x02]), 8)   # no 00 00 01 inside

    def gop(self):
        bs = self.bs
        bs.start(0xB8)
        bs.put(0, 25)                     # time code (drop flag, h, m, marker, s, pictures)
        bs.put(1, 1)                      # closed GOP
        bs.put(0, 1)
        if self.r.random() < 0.3:
            self.user_data()

    def picture_header(self, ptype, tref):
        r, bs = self.r, self.bs
        bs.start(0x00)
        bs.put(tref & 1023, 10)
        bs.put(ptype, 3)
        bs.put(0xFFFF, 16)
        self.fpel = [0, 0]
        self.fc = [1, 1]
        if ptype in (2, 3):
            self.fpel[0] = 1 if (ptype == 2 and r.random() < 0.25) else 0
            self.fc[0] = r.randrange(1, 8)
            bs.put(self.fpel[0], 1)
            bs.put(self.fc[0], 3)
        if ptype == 3:
            self.fc[1] = r.randrange(1, 8)
            bs.put(0, 1)
            bs.put(self.fc[1], 3)
        while r.random() < 0.2:           # extra information picture
            bs.put(1, 1)
            bs.put(r.randrange(256), 8)
        bs.put(0, 1)
        if r.random() < 0.2:
            self.user_data()

    # -- macroblock level -----------------------------------------------------------------------
    def mba(self, inc):
        r, bs = self.r, self.bs
        while r.random() < 0.05:
            bs.code(T.MB_STUFFING)
        while inc > 33:
            bs.code(T.MB_ESCAPE)
            inc -= 33
        bs.code(T.MB_ADDR_INC[inc - 1])

    def vector(self, d, mbx, mby):
        """A random vector for direction d that keeps the 16x16 luma block inside the coded picture;
        writes it (as the difference from the predictor). Returns it in half pels."""
        r = self.r
        f = 1 << (self.fc[d] - 1)
        lo, hi = -16 * f, 16 * f - 1
        W, H = self.mbw * 16, self.mbh * 16
        unit = 2 if self.fpel[d] else 1
        for _ in range(50):
            if r.random() < 0.15:
                v = [self.pmv[d][0], self.pmv[d][1]]      # same as the predictor: code 0
            else:
                v = [r.randrange(lo, hi + 1), r.randrange(lo, hi + 1)]
                if r.random() < 0.5:                      # mostly small ones
                    v = [max(lo, min(hi, x // 8)) for x in v]
            hv = [x * unit for x in v]
            if self.inside(hv, mbx, mby):
                break
        else:
            v = [0, 0]
            hv = [0, 0]
        for k in range(2):
            delta = v[k] - self.pmv[d][k]
            span = 32 * f
            if delta > hi:
                delta -= span
            elif delta < lo:
                delta += span
            self.motion_code(delta, self.fc[d])
            self.pmv[d][k] = v[k]
        return (hv[0], hv[1])

    def inside(self, hv, mbx, mby):
        W, H = self.mbw * 16, self.mbh * 16
        sx, sy = mbx * 16 + (hv[0] >> 1), mby * 16 + (hv[1] >> 1)
        return 0 <= sx and sx + 15 + (hv[0] & 1) <= W - 1 and 0 <= sy and sy + 15 + (hv[1] & 1) <= H - 1

    def skip_ok(self, a):
        """Can macroblock a be skipped? (A skipped B macroblock repeats the last one's vectors,
        which must still point inside the picture from there.)"""
        mbx, mby = a % self.mbw, a // self.mbw
        return all(self.inside(hv, mbx, mby) for hv in self.last_hv)

    def motion_code(self, delta, fc):
        bs = self.bs
        shift = fc - 1
        if delta == 0:
            bs.code(T.MOTION[0])
            return
        a = abs(delta) - 1
        code = (a >> shift) + 1
        rr = a & ((1 << shift) - 1)
        bs.code(T.MOTION[code])
        bs.put(1 if delta < 0 else 0, 1)
        if shift:
            bs.put(rr, shift)

    def block(self, b, intra):
        r, bs = self.r, self.bs
        q = self.q
        if intra:
            comp = 0 if b < 4 else b - 3
            target = r.randrange(256) if r.random() < 0.7 else self.dc[comp] + r.randrange(-3, 4)
            target = max(0, min(255, target))
            diff = target - self.dc[comp]
            self.dc[comp] = target
            size = abs(diff).bit_length()
            bs.code((T.DC_LUM if b < 4 else T.DC_CHR)[size])
            if size:
                bs.put(diff if diff > 0 else diff + (1 << size) - 1, size)
            i = 0
            qm = self.qi
        else:
            i = -1
            qm = self.qn
        first = not intra
        budget = 1500
        n = r.choice([0, 1, 2, 3, 5, 10, 20, 40, 64]) if intra else r.choice([1, 1, 2, 3, 5, 10, 20, 40, 64])
        for _ in range(n):
            if i >= 63:
                break
            run = min(63 - i - 1, r.choice([0, 0, 0, 1, 2, 5, r.randrange(64)]))
            if run < 0:
                break
            j = i + run + 1
            m = qm[j]
            # largest level that dequantizes inside -2048..2047
            if intra:
                lmax = (2047 * 16) // (2 * q * m)
            else:
                lmax = ((2047 * 16) // (q * m) - 1) // 2
            lmax = max(1, min(255, lmax))
            if self.tame:
                lmax = min(lmax, (budget * 16 // (q * m) - 1) // 2)
                if lmax < 1:
                    break
            mag = r.choice([1, 1, 2, 3, r.randrange(1, lmax + 1), lmax])
            mag = min(mag, lmax)
            budget -= ((2 * mag + 1) * q * m) // 16
            level = -mag if r.random() < 0.5 else mag
            if first and run == 0 and mag == 1:
                bs.code('1')
                bs.put(1 if level < 0 else 0, 1)
            elif (run, mag) in DCT and r.random() < 0.85:
                bs.code(DCT[(run, mag)])
                bs.put(1 if level < 0 else 0, 1)
            else:
                bs.code(T.DCT_ESCAPE)
                bs.put(run, 6)
                if 1 <= level <= 127:
                    bs.put(level, 8)
                elif -127 <= level <= -1:
                    bs.put(level + 256, 8)
                elif level >= 128:
                    bs.put(0, 8)
                    bs.put(level, 8)
                else:
                    bs.put(0x80, 8)
                    bs.put(level + 256, 8)
            first = False
            i = j
        if first:                          # a non-intra coded block needs one coefficient
            bs.code('1')
            bs.put(0, 1)
        bs.code(T.DCT_EOB)

    def macroblock(self, ptype, mbx, mby, last_in_slice):
        r, bs = self.r, self.bs
        if ptype == 1:
            choices = [(k, f) for k, f in T.MB_TYPE_I.items()]
        elif ptype == 2:
            choices = list(T.MB_TYPE_P.items())
        else:
            choices = list(T.MB_TYPE_B.items())
        code, flags = r.choice(choices)
        bs.code(code)
        if flags & T.QUANT:
            self.q = r.randrange(1, 32)
            bs.put(self.q, 5)
        self.last_hv = []
        if flags & T.FWD:
            self.last_hv.append(self.vector(0, mbx, mby))
        if flags & T.BWD:
            self.last_hv.append(self.vector(1, mbx, mby))
        if flags & T.INTRA:
            self.pmv = [[0, 0], [0, 0]]
            cbp = 63
        elif flags & T.PAT:
            cbp = r.randrange(1, 64)
            bs.code(T.CBP[cbp])
        else:
            cbp = 0
        if ptype == 2 and not flags & (T.FWD | T.INTRA):
            self.pmv[0] = [0, 0]
        for b in range(6):
            if cbp & (32 >> b):
                self.block(b, flags & T.INTRA)
        if not flags & T.INTRA:
            self.dc = [128, 128, 128]
        self.prev_intra = bool(flags & T.INTRA)

    def slice_data(self, ptype, start, end):
        """Macroblocks start..end-1 (linear addresses) as one slice."""
        r, bs = self.r, self.bs
        mby, mbx = divmod(start, self.mbw)
        bs.start(mby + 1)
        self.q = r.randrange(1, 32)
        bs.put(self.q, 5)
        while r.random() < 0.15:          # extra information slice
            bs.put(1, 1)
            bs.put(r.randrange(256), 8)
        bs.put(0, 1)
        self.dc = [128, 128, 128]
        self.pmv = [[0, 0], [0, 0]]
        self.prev_intra = False
        addr = start - 1
        a = start
        first = True
        while a < end:
            inc = a - addr
            self.mba(mbx + 1 if first else inc)
            if not first and inc > 1:     # the skipped ones
                self.dc = [128, 128, 128]
                if ptype == 2:
                    self.pmv[0] = [0, 0]
            first = False
            self.macroblock(ptype, a % self.mbw, a // self.mbw, a == end - 1)
            addr = a
            # skip some (not in I pictures, not after intra in B, never the slice's last)
            a += 1
            if ptype != 1 and a < end - 1 and r.random() < 0.25 and not (ptype == 3 and self.prev_intra):
                n = r.choice([1, 2, 5, 33, 40, 70, 300])
                b = a
                while b < min(end - 1, a + n) and (ptype == 2 or self.skip_ok(b)):
                    b += 1
                a = b
        # (the slice ends with stuffing bits up to the next start code)

    def picture(self, ptype, tref):
        r = self.r
        self.picture_header(ptype, tref)
        total = self.mbw * self.mbh
        a = 0
        while a < total:
            n = r.choice([1, 2, self.mbw, self.mbw * 2, total, r.randrange(1, total + 1)])
            self.slice_data(ptype, a, min(total, a + n))
            a = min(total, a + n)

    def stream(self):
        r = self.r
        self.sequence_header()
        self.gop()
        # decode order with B pictures between references: I, then (B* P|I)...
        order = [1]                       # a B picture needs two references decoded before it
        refs = 1
        while len(order) < self.npics:
            if refs < 2:
                order.append(r.choice([2, 2, 1]))
                refs += 1
                continue
            nb = r.choice([0, 0, 1, 2, 3])
            order += [3] * nb + [r.choice([2, 2, 2, 1])]
        order = order[:self.npics]
        while order[-1] == 3:
            order.pop()
        tref = 0
        for k, t in enumerate(order):
            if t == 1 and k and r.random() < 0.3:
                if r.random() < 0.5:
                    self.sequence_header_repeat()
                self.gop()
            self.picture(t, tref)
            tref += 1
        self.bs.start(0xB7)
        return self.bs.bytes()

    def sequence_header_repeat(self):
        """The same sequence header again (encoders repeat it before GOPs); same matrices."""
        bs = self.bs
        bs.start(0xB3)
        bs.put(self.w, 12)
        bs.put(self.h, 12)
        bs.put(1, 4)
        bs.put(5, 4)
        bs.put(0x3FFFF, 18)
        bs.put(1, 1)
        bs.put(100, 10)
        bs.put(0, 1)
        for qm, default in ((self.qi, ZZ_INTRA), (self.qn, [16] * 64)):
            if qm == default:
                bs.put(0, 1)
            else:
                bs.put(1, 1)
                for v in qm:
                    bs.put(v, 8)


def make(seed, **kw):
    return Gen(seed, **kw).stream()


if __name__ == '__main__':
    open(sys.argv[2], 'wb').write(make(int(sys.argv[1]), tame=len(sys.argv) > 3))

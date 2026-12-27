#!/usr/bin/env python3
"""The whole receiver in Python: gpshw.py's bit-exact hardware model plus a Python copy of
the firmware (fw/gps.c): acquisition decisions, channel starts, navigation-message decoding
and the position fix. Used to design the firmware, to generate what the RTL run must
match, and for the weak-signal studies (it runs in seconds where the RTL takes minutes).

    python3 receiver.py /tmp/sim.bin             # prints what the board's UART would
"""
import argparse
import json
import math
import sys

import numpy as np

import gpslib as g
import gpshw as hw
import gpssim

# ---- firmware settings (fw/gps_params.h is generated from these by gen.py)
ACQ_K = 4                 # coarse search: ms added non-coherently
ACQ_FMAX = 7000.0         # Hz either side of the IF
ACQ_FSTEP = 500.0
ACQ_THR = 6.0             # peak / mean cell to call a satellite found (x 16 in the C code)
FINE_K = 8
FINE_FSTEP = 50.0
FINE_BINS = 21            # +-500 Hz around the coarse bin
LOCK_BITS = 25            # lock test over this many bits (0.5 s)
LOCK_MIN = 0.25           # mean cos(2 phase error) below this: lost
CN0_BITS = 50
START_AHEAD = 4096        # a channel starts this many samples after the firmware decides
THR16 = int(round(ACQ_THR * 16))
# Second pass while channel slots are still free: all 16 ms of the snapshot. More looks average
# the noise down, so the same false-alarm chance (~0.6% that any of the 29 x 2048 noise cells
# crosses, chi-square with 2K degrees of freedom) needs only ratio 2.88. Finds ~35 dB-Hz where
# the 4 ms pass needs ~41 (docs/weak.md).
ACQ_K2 = 16
THR2_16 = 46


def cdiv(a, b):
    """C's integer division (rounds toward zero)."""
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b >= 0) else -q


class Channel:
    def __init__(self, k):
        self.k = k
        self.reset()

    def reset(self):
        self.prn = 0
        self.bits = []          # (bit 0/1, E at its end)
        self.sf_pos = None      # index in bits of the next expected subframe start
        self.inv = 0
        self.ref_e = None
        self.ref_t = None
        self.eph = {}
        self.sub = {}
        self.lockacc = []
        self.si = []
        self.lost = False


def preamble_at(bits, i):
    """Bits i..i+59 (TLM, HOW) with bits i-2, i-1 before them: (polarity, sfid) or None."""
    if i < 2 or i + 60 > len(bits):
        return None
    pre = bits[i:i + 8]
    if pre == [1, 0, 0, 0, 1, 0, 1, 1]:
        inv = 0
    elif pre == [0, 1, 1, 1, 0, 1, 0, 0]:
        inv = 1
    else:
        return None
    w = [b ^ inv for b in bits[i - 2:i + 60]]
    d1, ok1 = g.decode_word(w[2:32], w[0], w[1])
    d2, ok2 = g.decode_word(w[32:62], w[30], w[31])
    if not (ok1 and ok2):
        return None
    sfid = (d2[19] << 2) | (d2[20] << 1) | d2[21]
    if not 1 <= sfid <= 5:
        return None
    return inv, sfid


def eph_ok(ch):
    s = ch.sub
    return (1 in s and 2 in s and 3 in s and (int(s[1]['iodc']) & 0xFF) == int(s[2]['iode2'])
            == int(s[3]['iode3']))


def handle_bit(ch, bit, e, log):
    ch.bits.append((bit, e))
    bits = [b for b, _ in ch.bits]
    n = len(bits)
    if ch.sf_pos is None:
        # look for TLM + HOW ending at the newest bit
        i = n - 60
        r = preamble_at(bits, i)
        if r is not None:
            ch.sf_pos, ch.inv = i, r[0]
    if ch.sf_pos is not None and n >= ch.sf_pos + 300:
        i = ch.sf_pos
        w = [b ^ ch.inv for b in bits[i - 2:i + 300]]
        fields, sfid, tow_next = g.decode_subframe(w[2:], w[0], w[1])
        if fields is None:
            log(f'CH {ch.k} PRN {ch.prn} parity fail, resync')
            ch.sf_pos = None
            ch.ref_e = None
        else:
            # time (SV clock) at the start of this subframe = at the start of its first bit
            ch.ref_t = tow_next * 6.0 - 6.0
            ch.ref_e = (ch.bits[i][1] - 20) & 0xFFFF
            if sfid in (1, 2, 3):
                ch.sub[sfid] = fields
                if eph_ok(ch) and not ch.eph:
                    e = {}
                    for s in (1, 2, 3):
                        e.update({k: v for k, v in ch.sub[s].items()})
                    e['iode'] = e.pop('iode2')
                    e.pop('iode3', None)
                    ch.eph = e
                    log(f'CH {ch.k} PRN {ch.prn} ephemeris toe {int(e["toe"])} iode {int(e["iode"])}')
            log(f'CH {ch.k} PRN {ch.prn} SF {sfid} TOW {int(ch.ref_t)}')
            ch.sf_pos = i + 300
        # keep the buffer short
        if len(ch.bits) > 700:
            drop = len(ch.bits) - 400
            ch.bits = ch.bits[drop:]
            if ch.sf_pos is not None:
                ch.sf_pos -= drop


def solve(obs, t_rx, x0):
    """obs: list of (eph, t_sv). Least squares for x, y, z, receiver clock bias (m)."""
    x = np.array([x0[0], x0[1], x0[2], 0.0])
    for it in range(10):
        H, r = [], []
        for eph, tsv in obs:
            dtsv, _ = g.sat_clock(eph, tsv)
            tt = tsv - dtsv
            pr = g.C_LIGHT * (t_rx - tsv) + g.C_LIGHT * dtsv     # corrected pseudorange
            tau = 0.075
            for _ in range(3):
                sx, sy, sz, _ = g.sat_pos(eph, tt)
                th = g.OMEGA_E * tau
                sp = np.array([sx * math.cos(th) + sy * math.sin(th),
                               -sx * math.sin(th) + sy * math.cos(th), sz])
                rng = np.linalg.norm(sp - x[:3])
                tau = rng / g.C_LIGHT
            u = (x[:3] - sp) / rng
            H.append([u[0], u[1], u[2], 1.0])
            r.append(pr - (rng + x[3]))
        H, r = np.array(H), np.array(r)
        dx = np.linalg.lstsq(H, r, rcond=None)[0]
        x += dx
        if np.linalg.norm(dx[:3]) < 1e-4:
            break
    Q = np.linalg.inv(H.T @ H)
    return x, math.sqrt(np.trace(Q)), r


class Receiver:
    def __init__(self, si, sq, truth=None, ifw=0, log=print, acq_k=ACQ_K, prns=range(1, 33),
                 params=None, two_pass=True):
        self.si, self.sq = si, sq
        self.truth = truth
        self.log = log
        self.ifw = ifw
        self.params = params or hw.Params(ifw=ifw)
        self.trk = hw.Track(self.params)
        self.ch = [Channel(k) for k in range(hw.NCH)]
        self.acq_k = acq_k
        self.prns = list(prns)
        self.fixes = []
        self.records = []
        self.meas = []
        self.t_rx = None
        self.x = np.zeros(3)
        self.starts = []
        self.two_pass = two_pass

    def acquire(self, s0):
        """Search the snapshot si[s0:s0+16 ms]; start a channel per satellite found."""
        snap_i = self.si[s0:s0 + hw.SNAP_MS * hw.SPMS]
        snap_q = self.sq[s0:s0 + hw.SNAP_MS * hw.SPMS]
        nb = int(2 * ACQ_FMAX / ACQ_FSTEP) + 1
        fstart = self.ifw + hw.wordhz(-ACQ_FMAX)
        fstep = hw.wordhz(ACQ_FSTEP)
        found = []
        start_at = s0 + hw.SNAP_MS * hw.SPMS + 64
        for k_ms, thr16, fine_k in ((self.acq_k, THR16, FINE_K), (ACQ_K2, THR2_16, ACQ_K2)):
            if not self.two_pass and k_ms == ACQ_K2:
                break
            for prn in self.prns:
                if all(c.prn for c in self.ch):
                    break
                if any(c.prn == prn for c in self.ch):
                    continue
                if self.try_prn(prn, snap_i, snap_q, s0, start_at, nb, fstart, fstep, k_ms, thr16, fine_k):
                    found.append(prn)
        return found

    def try_prn(self, prn, snap_i, snap_q, s0, start_at, nb, fstart, fstep, k_ms, thr16, fine_k):
        peak, d, b, tot = hw.acq_search(snap_i, snap_q, prn, k_ms, fstart, fstep, nb, 0, 16)
        ncell = nb * 2048
        ratio = peak * ncell / max(tot, 1)
        if peak * ncell * 16 < thr16 * tot:
            self.log(f'ACQ PRN {prn:2d} -- K{k_ms} ratio {ratio:5.2f}')
            return False
        # fine search around the coarse bin, one block of delays centred on the peak
        fc = fstart + b * fstep
        ff0 = fc - (FINE_BINS // 2) * hw.wordhz(FINE_FSTEP)
        fpk, fd, fb, ftot = hw.acq_search(snap_i, snap_q, prn, fine_k, ff0, hw.wordhz(FINE_FSTEP),
                                          FINE_BINS, (d - 64) % 2048, 1)
        fcw = hw.wrap_py(ff0 + fb * hw.wordhz(FINE_FSTEP), 32)
        k = next(c.k for c in self.ch if not c.prn)
        p0, fcode = start_params(fcw, self.ifw, fd, s0, start_at)
        self.trk.start(k, prn, start_at, p0, fcw, fcode)
        self.starts.append((k, prn, start_at, p0, fcw, fcode))
        self.ch[k].reset()
        self.ch[k].prn = prn
        fhz = (fcw - self.ifw) / hw.HZ
        self.log(f'ACQ PRN {prn:2d} ok K{k_ms} ratio {ratio:5.2f} dop {fhz:8.1f} delay {fd} -> CH {k}')
        return True

    def step(self, upto):
        rec, meas = self.trk.run(self.si, self.sq, upto)
        self.records.extend(rec.tolist())
        self.meas.extend(meas.tolist())
        for k, e, si, sq in rec:
            ch = self.ch[k]
            if not ch.prn or ch.lost:
                continue
            si, sq = int(si), int(sq)
            ch.lockacc.append(cdiv((si * si - sq * sq) * 1024, max(1, si * si + sq * sq)))
            ch.si.append(si)
            if len(ch.lockacc) >= LOCK_BITS:
                if sum(ch.lockacc[-LOCK_BITS:]) < int(LOCK_MIN * 1024 * LOCK_BITS):
                    self.log(f'CH {k} PRN {ch.prn} lost lock')
                    ch.lost = True
                    self.trk.stop(k, self.trk.n)
                    continue
            handle_bit(ch, 1 if si < 0 else 0, int(e), self.log)
        for m in meas:
            self.fix(m)

    def run(self, reacq_s=5.0):
        """The firmware's main loop: search at the start, then every reacq_s seconds of signal
        while a channel slot is free (a channel that lost lock frees its slot)."""
        self.trk.run(self.si, self.sq, 0)
        self.acquire(0)
        last = 0
        step = hw.SPMS * 100
        snap = hw.SNAP_MS * hw.SPMS
        for upto in range(step, self.si.size + 1, step):
            self.step(upto)
            for c in self.ch:
                if c.prn and c.lost:
                    c.prn = 0
            if upto - last > reacq_s * hw.FS and upto + snap + 64 < self.si.size:
                last = upto
                if not all(c.prn for c in self.ch):
                    self.acquire(upto)

    def cn0(self, ch):
        v = np.array(ch.si[-CN0_BITS:], dtype=float)
        if v.size < 10:
            return 0.0
        m2, m4 = np.mean(v ** 2), np.mean(v ** 4)
        a2 = math.sqrt(max(0.0, (3 * m2 * m2 - m4) / 2))
        s2 = max(m2 - a2, 1e-9)
        return 10 * math.log10(max(a2 / (2 * s2 * 0.02), 1e-3))

    def fix(self, m):
        n = int(m[0])
        obs = []
        for ch in self.ch:
            w = m[1 + hw.NMW * ch.k: 1 + hw.NMW * (ch.k + 1)]
            if not (w[0] and ch.eph and ch.ref_e is not None and not ch.lost):
                continue
            de = (int(w[3]) - ch.ref_e) & 0xFFFF
            tsv = ch.ref_t + de * 1e-3 + (w[1] + w[2] / 65536.0) / g.F_CHIP
            obs.append((ch.eph, tsv, ch.prn))
        if len(obs) < 4:
            self.log(f'MEAS {n} sats {len(obs)}')
            return
        if self.t_rx is None:
            t_rx = max(t for _, t, _ in obs) + 0.075
        else:
            t_rx = self.t_rx[0] + (n - self.t_rx[1]) / hw.FS
        x, gdop, res = solve([(e, t) for e, t, _ in obs], t_rx, self.x)
        self.x = x[:3]
        t_corr = t_rx - x[3] / g.C_LIGHT
        self.t_rx = (t_corr, n)
        lat, lon, h = g.ecef_to_lla(x[:3])
        line = f'FIX {t_corr:.3f} {lat:.7f} {lon:.7f} {h:.2f} sats {len(obs)} gdop {gdop:.2f}'
        err = None
        if self.truth:
            e, nn, u = g.enu_error(x[:3], np.array(self.truth['ecef']))
            err = (e, nn, u)
            line += f'  err E {e:.2f} N {nn:.2f} U {u:.2f} m'
        self.log(line)
        self.fixes.append(dict(n=n, t=t_corr, ecef=list(x[:3]), lla=(lat, lon, h), sats=len(obs),
                               gdop=gdop, err=err, res=list(res), prns=[p for _, _, p in obs]))


def start_params(fcw, ifw, delay, s0, start_at):
    """Channel start: the code phase (chips << 32) at sample start_at, for a code that started
    (chip 0) at snapshot sample delay, and the code NCO word. Same formula as fw/gps.c."""
    fcode = (hw.FCODE0 + ((hw.wrap_py(fcw - ifw, 34) * hw.KA) >> 27)) & 0xFFFFFFFF
    dn = start_at - s0 - delay
    ph = (dn * fcode) % (1023 << 32)
    return int(ph), int(fcode)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('bin')
    ap.add_argument('--seconds', type=float, default=None)
    ap.add_argument('--acq-k', type=int, default=ACQ_K)
    ap.add_argument('--json', default='')
    args = ap.parse_args()
    raw = np.fromfile(args.bin, dtype=np.uint8)
    if args.seconds:
        raw = raw[:int(args.seconds * hw.FS / 2)]
    si, sq = gpssim.unpack(raw)
    try:
        truth = json.load(open(args.bin + '.json'))
    except OSError:
        truth = None
    rx = Receiver(si, sq, truth, acq_k=args.acq_k)
    rx.run()
    if args.json:
        json.dump(dict(fixes=rx.fixes, starts=rx.starts), open(args.json, 'w'), indent=1)


if __name__ == '__main__':
    main()

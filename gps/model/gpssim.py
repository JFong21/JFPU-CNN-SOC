#!/usr/bin/env python3
"""GPS L1 C/A signal simulator: what an antenna and a 2-bit radio front end would record.

A made-up but realistic constellation (6 orbital planes, 55 degrees, 12-hour orbits) flies
over a receiver at a known place. For every satellite above the horizon it works out, for
each millisecond of the recording, when the signal now arriving left the satellite (light
time, Earth rotation during the flight, the satellite clock with its relativistic term),
then writes the C/A code, the 50 bit/s navigation message (real LNAV subframes with
parity and the satellite's ephemeris) and the carrier (Doppler, the receiver's own
oscillator error) at that time, adds thermal noise and quantizes to 2 bits I + 2 bits Q.

Output: complex baseband at fs = 2.048 MHz, two samples per byte (gps/README.md, "Sample
format"), and a JSON file with the truth (where the receiver is, what each satellite does).

    python3 gpssim.py out.bin --seconds 25
    python3 gpssim.py weak.bin --seconds 4 --cn0 32
"""
import argparse
import json
import math
import sys

import numpy as np

import gpslib as g

FS = 2.048e6
SPMS = 2048                      # samples per millisecond


def constellation(toe, seed=7):
    """30 satellites (PRN 1..30; 31 and 32 stay off the air, so the receiver must find
    nothing there) on 6 planes, ephemerides with the harmonic terms a real one has."""
    rng = np.random.default_rng(seed)
    ephs = {}
    prn = 1
    for p in range(6):
        for s in range(5):
            omega0 = math.radians(p * 60.0 + 17.0)
            m0 = math.radians(s * 72.0 + p * 13.0 + 5.0)
            eph = dict(
                prn=prn, wn=2400 % 1024, ura=0, health=0,
                tgd=float(rng.uniform(-1e-8, 1e-8)), iodc=int(rng.integers(1, 255)),
                toc=float(toe), af2=0.0, af1=float(rng.uniform(-5e-12, 5e-12)),
                af0=float(rng.uniform(-4e-4, 4e-4)),
                crs=float(rng.uniform(-100, 100)), dn=float(rng.uniform(3e-9, 5e-9)),
                m0=(m0 + math.pi) % (2 * math.pi) - math.pi,
                cuc=float(rng.uniform(-5e-6, 5e-6)), e=float(rng.uniform(0.002, 0.02)),
                cus=float(rng.uniform(-1e-5, 1e-5)), sqrta=5153.7 + float(rng.uniform(-1, 1)),
                toe=float(toe), cic=float(rng.uniform(-2e-7, 2e-7)),
                omega0=(omega0 + math.pi) % (2 * math.pi) - math.pi,
                cis=float(rng.uniform(-2e-7, 2e-7)), i0=math.radians(55.0 + float(rng.uniform(-1.5, 1.5))),
                crc=float(rng.uniform(150, 300)), omega=float(rng.uniform(-math.pi, math.pi)),
                omegadot=-8.0e-9 + float(rng.uniform(-5e-10, 5e-10)),
                idot=float(rng.uniform(-3e-10, 3e-10)))
            eph['iode'] = eph['iodc'] & 0xFF
            ints, q = g.quantize_eph(eph)
            q['prn'] = prn
            q['ints'] = ints
            ephs[prn] = q
            prn += 1
    return ephs


def sv_time(eph, rx, t_r):
    """Signal arriving at the receiver at GPS time t_r: (the SV time on it - t_r, range),
    both evaluated with the same light-time and Earth-rotation model the receiver uses."""
    tau = 0.075
    for _ in range(6):
        t_t = t_r - tau
        x, y, z, _ = g.sat_pos(eph, t_t)
        th = g.OMEGA_E * tau
        xr = x * math.cos(th) + y * math.sin(th)
        yr = -x * math.sin(th) + y * math.cos(th)
        rng = math.sqrt((xr - rx[0]) ** 2 + (yr - rx[1]) ** 2 + (z - rx[2]) ** 2)
        tau = rng / g.C_LIGHT
    dtsv, _ = g.sat_clock(eph, t_r - tau)
    return -tau + dtsv, rng


def nav_bits(eph, tow_first, n_sub):
    """Transmitted bits of n_sub subframes from GPS time tow_first (a multiple of 6 s)."""
    bits = []
    d29 = d30 = 0
    for k in range(n_sub):
        t = tow_first + 6 * k
        sfid = (t // 6) % 5 + 1
        sf = g.encode_subframe(int(sfid), int((t + 6) // 6) % (1 << 17), eph['ints'], d29, d30)
        bits += sf
        d29, d30 = sf[28], sf[29]
    return np.array(bits, dtype=np.int8)


def pack(i, q):
    """+-1/+-3 I and Q -> nibbles {I sign, I mag, Q sign, Q mag}, two samples a byte (the
    first sample in the low nibble)."""
    nib = ((i < 0).astype(np.uint8) << 3) | ((np.abs(i) == 3).astype(np.uint8) << 2) | \
          ((q < 0).astype(np.uint8) << 1) | (np.abs(q) == 3).astype(np.uint8)
    return (nib[0::2] | (nib[1::2] << 4)).astype(np.uint8)


def unpack(b):
    b = np.frombuffer(b, dtype=np.uint8) if not isinstance(b, np.ndarray) else b
    nib = np.empty(b.size * 2, dtype=np.uint8)
    nib[0::2] = b & 15
    nib[1::2] = b >> 4
    i = np.where(nib & 4, 3, 1) * np.where(nib & 8, -1, 1)
    q = np.where(nib & 1, 3, 1) * np.where(nib & 2, -1, 1)
    return i.astype(np.int8), q.astype(np.int8)


def scenario(args):
    t0 = args.t0
    toe = math.floor(t0 / 7200.0) * 7200.0 + 7200.0      # ephemerides are cut every 2 hours
    ephs = constellation(toe, args.seed)
    rx = g.lla_to_ecef(args.lat, args.lon, args.alt)
    sats = []
    for prn, eph in ephs.items():
        x, y, z, _ = g.sat_pos(eph, t0)
        el = g.elevation(np.array([x, y, z]), rx)
        if el < args.mask:
            continue
        cn0 = args.cn0 if args.cn0 is not None else 41.0 + 9.0 * math.sin(math.radians(el))
        cn0 += args.cn0_offset
        sats.append(dict(prn=prn, el=el, cn0=cn0))
    return ephs, rx, sats


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out')
    ap.add_argument('--seconds', type=float, default=25.0)
    ap.add_argument('--t0', type=float, default=345627.5,
                    help='GPS time of week of the first sample (default: 2.5 s before a subframe 1)')
    ap.add_argument('--lat', type=float, default=45.0)
    ap.add_argument('--lon', type=float, default=7.0)
    ap.add_argument('--alt', type=float, default=300.0)
    ap.add_argument('--cn0', type=float, default=None, help='every satellite at this C/N0 (dB-Hz)')
    ap.add_argument('--cn0-offset', type=float, default=0.0, help='add this to every C/N0 (dB)')
    ap.add_argument('--fade-to', type=float, default=None,
                    help='every satellite fades to this C/N0 (dB-Hz) ... (weak-signal tracking)')
    ap.add_argument('--fade-at', type=float, default=4.0, help='... starting at this time (s)')
    ap.add_argument('--fade-len', type=float, default=2.0, help='... over this long (s)')
    ap.add_argument('--drift-ppm', type=float, default=0.8, help="receiver oscillator error")
    ap.add_argument('--if-hz', type=float, default=0.0, help='intermediate frequency')
    ap.add_argument('--mask', type=float, default=5.0, help='elevation mask (degrees)')
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--noise-seed', type=int, default=1)
    ap.add_argument('--prns', default='', help='only these PRNs (comma list)')
    args = ap.parse_args()

    ephs, rx, sats = scenario(args)
    if args.prns:
        keep = {int(p) for p in args.prns.split(',')}
        sats = [s for s in sats if s['prn'] in keep]
    t0 = args.t0
    assert abs(t0 / 0.02 - round(t0 / 0.02)) < 1e-9, 't0 must be on a 20 ms bit edge'
    delta = args.drift_ppm * 1e-6
    n_ms = int(round(args.seconds * 1000))
    tow_first = math.floor(t0 / 6.0) * 6.0 - 6.0
    n_sub = int(math.ceil((args.seconds + 12.0) / 6.0)) + 1
    rng = np.random.default_rng(args.noise_seed)

    # per satellite: SV time offset v(t) = t_sv - t0 at every millisecond of receiver time
    # (worked out every 10 ms: over 10 ms the path is a straight line to a few micrometres)
    ms_r = np.arange(0, n_ms + 11, 10)
    for s in sats:
        eph = ephs[s['prn']]
        v = np.empty(ms_r.size)
        r = np.empty(ms_r.size)
        for k in range(ms_r.size):
            u = ms_r[k] * 1e-3 / (1.0 + delta)               # true time since t0
            off, r[k] = sv_time(eph, rx, t0 + u)
            v[k] = u + off
        s['v'] = v
        s['bits'] = nav_bits(eph, tow_first, n_sub)
        s['amp'] = math.sqrt(10 ** (s['cn0'] / 10.0) * 2.0 / FS)
        s['phase0'] = float(rng.uniform(0, 1))
        s['code'] = g.ca_code(s['prn'])
        # truth at the first sample: Doppler (Hz) and the code phase (chips)
        s['doppler'] = g.F_L1 * ((v[1] - v[0]) / 10e-3 - 1.0) + args.if_hz
        s['code_phase'] = float((v[0] * g.F_CHIP) % g.CODE_LEN)
        s['range0'] = float(r[0])

    with open(args.out, 'wb') as f:
        chunk_ms = 250
        for c0 in range(0, n_ms, chunk_ms):
            c1 = min(n_ms, c0 + chunk_ms)
            n = np.arange(c0 * SPMS, c1 * SPMS)
            tau = n / FS                                         # receiver clock time
            x = (rng.standard_normal(n.size) + 1j * rng.standard_normal(n.size))
            if args.fade_to is not None:
                # 0 before the fade, 1 after it, linear in dB in between
                ramp = np.clip((tau - args.fade_at) / max(args.fade_len, 1e-9), 0.0, 1.0)
            for s in sats:
                amp = s['amp']
                if args.fade_to is not None:
                    amp = s['amp'] * 10 ** (ramp * (args.fade_to - s['cn0']) / 20.0)
                vv = np.interp(n / SPMS, ms_r, s['v'])
                chip = np.floor(vv * g.F_CHIP).astype(np.int64) % g.CODE_LEN
                bit = s['bits'][np.floor((vv + (t0 - tow_first)) / 0.02).astype(np.int64)]
                ph = g.F_L1 * (vv - tau) + args.if_hz * tau + s['phase0']
                ph -= np.floor(ph)
                x += amp * (1 - 2 * bit) * s['code'][chip] * np.exp(2j * np.pi * ph)
            i = np.where(np.abs(x.real) < 1.0, 1, 3) * np.where(x.real < 0, -1, 1)
            q = np.where(np.abs(x.imag) < 1.0, 1, 3) * np.where(x.imag < 0, -1, 1)
            f.write(pack(i, q).tobytes())
            print(f'\r{c1 / 1000:.2f}/{args.seconds:.2f} s', end='', file=sys.stderr)
    print(file=sys.stderr)

    truth = dict(t0=t0, fs=FS, seconds=args.seconds, lat=args.lat, lon=args.lon, alt=args.alt,
                 ecef=list(rx), drift_ppm=args.drift_ppm, if_hz=args.if_hz, seed=args.seed,
                 sats=[dict(prn=s['prn'], el=s['el'], cn0=s['cn0'], doppler=s['doppler'],
                            code_phase=s['code_phase'], range0=s['range0']) for s in sats])
    with open(args.out + '.json', 'w') as f:
        json.dump(truth, f, indent=1)
    for s in sats:
        print(f"PRN {s['prn']:2d} el {s['el']:5.1f} C/N0 {s['cn0']:4.1f} dop {s['doppler']:8.1f} Hz "
              f"code {s['code_phase']:7.2f}", file=sys.stderr)


if __name__ == '__main__':
    main()

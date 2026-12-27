#!/usr/bin/env python3
"""The GPS build end to end (make gps-soc-test): the whole SoC model (RISC-V core, fw/gps.c,
gps_unit with the file source) on a 25 s simulated recording with a known antenna position.

Checks:
  * the firmware gets SW = 4 position fixes (from 21 s on) and each is within 5 m of the truth;
  * the Python receiver (gps/model/receiver.py on the bit-exact hardware model), started with
    the firmware's own channel starts (its START lines), produces the same fixes at the same
    sample numbers to within 1 cm: the RTL, the firmware's navigation decoding and its
    position solver all agree with the reference.

    python3 gps/dv/gps_soc_test.py sim/obj/gps/Vsoc_top [--signal path.bin]
"""
import argparse
import json
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
GPS = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(GPS, 'model'))

import gpslib as g          # noqa: E402
import gpshw as hw          # noqa: E402
import gpssim               # noqa: E402
import receiver as R        # noqa: E402


def signal(path, seconds):
    if not os.path.exists(path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        subprocess.run([sys.executable, os.path.join(GPS, 'model', 'gpssim.py'), path,
                        '--seconds', str(seconds)], check=True, stderr=subprocess.DEVNULL)
    return path


def parse(lines):
    starts, fixes = [], []
    for ln in lines:
        f = ln.split()
        if ln.startswith('START '):
            starts.append((int(f[1]), int(f[2]), int(f[3]), int(f[4], 16), int(f[5], 16), int(f[6], 16)))
        elif ln.startswith('FIX '):
            i = f.index('ecef')
            fixes.append(dict(n=int(f[1]), lat=float(f[3]), lon=float(f[4]), h=float(f[5]),
                              sats=int(f[7]), ecef=[float(x) for x in f[i + 1:i + 4]]))
    return starts, fixes


def replay(path, truth, starts, n_end):
    """The Python receiver from the firmware's channel starts."""
    raw = np.fromfile(path, dtype=np.uint8)
    si, sq = gpssim.unpack(raw)
    rx = R.Receiver(si, sq, truth, log=lambda s: None)
    for k, prn, at, p0, fcw, fcode in starts:
        rx.trk.start(k, prn, at, p0, fcw, fcode)
        rx.ch[k].reset()
        rx.ch[k].prn = prn
    step = hw.SPMS * 100
    for upto in range(step, min(si.size, n_end + step) + 1, step):
        rx.step(upto)
    return rx.fixes


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('model')
    ap.add_argument('--signal', default=os.path.join(HERE, 'build', 's25.bin'))
    ap.add_argument('--fixes', type=int, default=4, help='fixes wanted (25 s gives 4)')
    ap.add_argument('--timeout', type=int, default=5400)
    args = ap.parse_args()
    path = signal(args.signal, 25)
    truth = json.load(open(path + '.json'))
    env = dict(os.environ, GPS_FILE=path)
    t0 = time.time()
    p = subprocess.run([args.model, f'+sw={args.fixes}', '+cycles=4000000000'], env=env,
                       capture_output=True, text=True, timeout=args.timeout)
    lines = p.stdout.splitlines()
    print(f'model ran {time.time() - t0:.0f} s')
    for ln in lines:
        if ln.startswith(('ACQ PRN', 'FIX', 'SATS', 'DONE', 'END', 'SIM')) and ' -- ' not in ln:
            print('  ' + ln[:150])
    starts, fixes = parse(lines)
    fails = []
    if len(fixes) < args.fixes:
        fails.append(f'{len(fixes)} fixes, wanted {args.fixes}')
    xt = np.array(truth['ecef'])
    for f in fixes:
        e, n, u = g.enu_error(np.array(f['ecef']), xt)
        d = float(np.sqrt(e * e + n * n + u * u))
        f['err'] = d
        print(f"fix at sample {f['n']}: {f['sats']} satellites, error E {e:+.2f} N {n:+.2f} U {u:+.2f} m "
              f"(3D {d:.2f} m)")
        if d > 5.0:
            fails.append(f"fix at {f['n']} is {d:.2f} m off")
    if fixes:
        ref = {f['n']: f for f in replay(path, truth, starts, fixes[-1]['n'])}
        for f in fixes:
            r = ref.get(f['n'])
            if r is None:
                fails.append(f"the Python receiver has no fix at sample {f['n']}")
                continue
            d = float(np.linalg.norm(np.array(f['ecef']) - np.array(r['ecef'])))
            print(f"  vs Python receiver at {f['n']}: {d * 1000:.1f} mm apart")
            if d > 0.01:
                fails.append(f"fix at {f['n']} differs from the Python receiver's by {d:.3f} m")
    if fails:
        print('FAIL: ' + '; '.join(fails))
        sys.exit(1)
    worst = max(f['err'] for f in fixes)
    print(f'PASS gps-soc-test: {len(fixes)} fixes, worst {worst:.2f} m, all == Python receiver')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Weak-signal study: how the receiver copes as the signals get weaker.

Two experiments, each simulated with gpssim.py and run through the bit-exact hardware model
(gpshw.py) plus the Python copy of the firmware (receiver.py):

  cold   every satellite at one C/N0 from the start. Measures acquisition (satellites found
         out of those visible, absent PRNs wrongly "found") for the 4, 8 and 16 ms searches,
         then the whole receiver: channels locked at the end, parity failures, position fixes
         and their error against the known antenna position.
  fade   normal strength (41..50 dB-Hz) for 4 s, then every satellite fades to one C/N0 over
         2 s (a receiver walking under trees). Channels are already tracking, so this measures
         tracking, bit decoding and fixes at that level, with the 20 ms bit loop on and off.

    python3 weak.py --out ../docs/weak.json            # ~40 min on 2 cores
    python3 weak.py --cold 45,36 --fade 26 --seconds 20  # a quick look

Each run uses its own noise seed, so the levels are independent draws.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import gpshw as hw            # noqa: E402
import gpssim                 # noqa: E402
import receiver as rcv        # noqa: E402

# Threshold (peak / mean cell, x 16) for the same false-alarm chance per search as the
# firmware's K = 4 / ratio 6 (about 0.6% that any of 29 x 2048 noise cells crosses it):
# chi-square with 2K degrees of freedom. More looks average the noise, so the bar drops.
THR16_K = {4: 96, 8: 64, 16: 46}


def acq_stats(si, sq, truth, k):
    """Coarse search of the first snapshot with K ms. Returns found, false, visible and the
    largest ratio seen on an absent PRN."""
    vis = {s['prn'] for s in truth['sats']}
    nb = int(2 * rcv.ACQ_FMAX / rcv.ACQ_FSTEP) + 1
    fstart = hw.wordhz(-rcv.ACQ_FMAX)
    fstep = hw.wordhz(rcv.ACQ_FSTEP)
    n = hw.SNAP_MS * hw.SPMS
    found, false, worst = 0, 0, 0.0
    for prn in range(1, 33):
        peak, d, b, tot = hw.acq_search(si[:n], sq[:n], prn, k, fstart, fstep, nb, 0, 16)
        hit = peak * nb * 2048 * 16 >= THR16_K[k] * tot
        if prn in vis:
            found += hit
        else:
            false += hit
            worst = max(worst, peak * nb * 2048 / max(tot, 1))
    return found, false, len(vis), worst


def simulate(args_list):
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 's.bin')
        subprocess.run([sys.executable, os.path.join(HERE, 'gpssim.py'), path] + args_list,
                       check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        truth = json.load(open(path + '.json'))
        raw = np.fromfile(path, dtype=np.uint8)
    si, sq = gpssim.unpack(raw)
    return si, sq, truth


def receive(si, sq, truth, params=None):
    """Run the whole receiver; return its statistics."""
    log = []
    rx = rcv.Receiver(si, sq, truth, log=log.append, params=params)
    rx.run()
    res = {}
    res['started'] = sum(1 for line in log if ' ok K' in line)
    res['locked_end'] = sum(1 for c in rx.ch if c.prn and not c.lost)
    res['lost'] = sum(1 for line in log if 'lost lock' in line)
    res['parity_fail'] = sum(1 for line in log if 'parity fail' in line)
    res['subframes'] = sum(1 for line in log if ' SF ' in line)
    errs = [f['err'] for f in rx.fixes if f['err']]
    res['fixes'] = len(errs)
    if errs:
        e = np.array(errs)
        h = np.hypot(e[:, 0], e[:, 1])
        d3 = np.sqrt((e ** 2).sum(axis=1))
        res['h_rms'] = float(np.sqrt(np.mean(h ** 2)))
        res['v_rms'] = float(np.sqrt(np.mean(e[:, 2] ** 2)))
        res['d3_rms'] = float(np.sqrt(np.mean(d3 ** 2)))
        res['d3_max'] = float(d3.max())
        res['gdop'] = float(np.mean([f['gdop'] for f in rx.fixes]))
        res['sats'] = float(np.mean([f['sats'] for f in rx.fixes]))
        res['first_fix_s'] = rx.fixes[0]['n'] / hw.FS
    return res


def cold(cn0, seconds, seed):
    si, sq, truth = simulate(['--seconds', str(seconds), '--cn0', str(cn0), '--noise-seed', str(seed)])
    res = dict(kind='cold', cn0=cn0, seconds=seconds, seed=seed, visible=len(truth['sats']))
    for k in (4, 8, 16):
        f, fa, _, worst = acq_stats(si, sq, truth, k)
        res[f'acq_k{k}'] = f
        res[f'false_k{k}'] = fa
        res[f'absent_max_k{k}'] = worst
    res.update(receive(si, sq, truth))
    return res


def fade(cn0, seconds, seed):
    si, sq, truth = simulate(['--seconds', str(seconds), '--fade-to', str(cn0), '--noise-seed', str(seed)])
    res = dict(kind='fade', cn0=cn0, seconds=seconds, seed=seed, visible=len(truth['sats']))
    for name, p in (('bit', hw.Params()), ('nobit', hw.Params(bit_en=0))):
        r = receive(si, sq, truth, p)
        res.update({f'{name}_{k}': v for k, v in r.items()})
    return res


def row(r, p=''):
    g_ = lambda k: r.get(p + k, math.nan)
    return (f"{r[p + 'locked_end']:2d}/{r[p + 'started']:<2d}  {r[p + 'parity_fail']:6d}  {r[p + 'fixes']:5d}  "
            f"{g_('sats'):4.1f}  {g_('h_rms'):5.2f}  {g_('v_rms'):5.2f}  {g_('d3_rms'):6.2f}  {g_('d3_max'):6.2f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cold', default='48,45,42,39,37,35,33')
    ap.add_argument('--fade', default='32,30,28,26,24,22,20')
    ap.add_argument('--seconds', type=float, default=40.0)
    ap.add_argument('--jobs', type=int, default=2)
    ap.add_argument('--out', default='')
    args = ap.parse_args()
    cl = [float(x) for x in args.cold.split(',') if x]
    fl = [float(x) for x in args.fade.split(',') if x]
    with ProcessPoolExecutor(args.jobs) as ex:
        fc = [ex.submit(cold, c, args.seconds, 100 + i) for i, c in enumerate(cl)]
        ff = [ex.submit(fade, c, args.seconds, 200 + i) for i, c in enumerate(fl)]
        crow = [f.result() for f in fc]
        frow = [f.result() for f in ff]
    hdr = 'locked  parity  fixes  sats  h_rms  v_rms  3D_rms  3D_max'
    print('Cold start, every satellite at one C/N0 (acquisition, then tracking):')
    print('C/N0  vis  found K4 K8 K16  false K4/8/16  ' + hdr)
    for r in crow:
        print(f"{r['cn0']:4.0f}  {r['visible']:3d}  {r['acq_k4']:8d} {r['acq_k8']:2d} {r['acq_k16']:3d}  "
              f"{r['false_k4']:7d}/{r['false_k8']}/{r['false_k16']}    " + row(r))
    print('Fade from normal strength to one C/N0 at 4..6 s:')
    print('C/N0  bit loop: ' + hdr + '  |  1 ms loops only: ' + hdr)
    for r in frow:
        print(f"{r['cn0']:4.0f}  " + row(r, 'bit_') + '  |  ' + row(r, 'nobit_'))
    if args.out:
        json.dump(dict(cold=crow, fade=frow), open(args.out, 'w'), indent=1)


if __name__ == '__main__':
    main()

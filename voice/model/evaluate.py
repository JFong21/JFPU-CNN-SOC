"""How well the voice detector hears a shout under the rotors: the bit-exact model
(vdmodel.py, the same numbers as voice/rtl/vd_core.sv) on simulated drone scenes
(drone_scene.py), with the firmware's notch and lag-mask plans fed from the scene's ESC reports.

    python3 voice/model/evaluate.py [--quick] [--out voice/EVAL.md]

Measured, per mounting:
  Pd      a shout that lasts 2.8 s is detected (det in any frame while it is going on)
  range   the distance a 90 dB-at-1-m shout is at when it arrives at that level
          (free field, 6 dB per doubling, no ground reflection)
  dir     the beam the detector names while speech is heard is the one pointing at the voice
  FA      detections per minute in scenes with no voice: hover, manoeuvres, wind gusts

Mountings (assumptions, see drone_scene.py):
  body    the ring under the body: rotors 92 dB SPL, prop wash 78 dB per mic
  boom    the ring 50 cm below on a boom in foam (or the drone at low throttle): rotors 80 dB,
          wash 64 dB
"""
import argparse
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vdmodel as V           # noqa: E402
import drone_scene as S       # noqa: E402

SEC = 4.0                    # scenes with a shout
FA_SEC = 20.0                # scenes without (false alarms)
V_START, V_STOP = 0.8, 3.6
MOUNTS = {'body': dict(rotor_db=92.0, wash_db=78.0), 'boom': dict(rotor_db=80.0, wash_db=64.0)}
LEVELS = {'body': (70, 74, 78, 82, 86, 90), 'boom': (58, 62, 66, 70, 74, 78)}
AZ = (0, 45, 90, 135, 180, 225, 270, 315)


def true_beam(az, off):
    return 0 if off == 0 else 1 + int(az // 45)


def one(job):
    mount, vdb, seed, extra = job
    rng = np.random.default_rng(seed + 1000)
    az = float(rng.choice(AZ))
    off = float(rng.choice([0, 40]))
    sc = S.scene(SEC if vdb is not None else FA_SEC, voice_db=vdb, az=az, off=off, seed=seed, voice_start=V_START,
                 voice_stop=V_STOP, **MOUNTS[mount], **extra)
    n12 = sc['mic'].shape[0] // V.DEC
    r = V.run(sc['mic'], sched=V.schedule_from_esc(sc['esc'], n12))
    cfg = {}
    for i, rpm in sc['esc']:                 # the firmware re-plans the lag mask on each report
        f = ((i // V.DEC) + 1) >> V.FRAME_LOG2
        cfg[f] = (V.THR_DEF, V.RHO_DEF, V.K_DEF, V.RISE_DEF, V.plan_lagmask(rpm))
    fr = V.decide(r['R0'], r['R'], cfg_at=cfg)
    return dict(mount=mount, vdb=vdb, seed=seed, extra=extra, beam=true_beam(az, off),
                det=np.array([x['det'] for x in fr]), sp=np.array([x['sp'] for x in fr]),
                best=np.array([x['best'] for x in fr]))


def jobs(quick):
    n_v, n_fa = (3, 1) if quick else (12, 4)
    out = []
    for m in MOUNTS:
        for vdb in LEVELS[m]:
            out += [(m, vdb, s, {}) for s in range(n_v)]
        out += [(m, 86 if m == 'body' else 74, 500 + s, {'manoeuvre': True}) for s in range(n_v // 2)]
        for kind, extra in (('hover', {}), ('manoeuvre', {'manoeuvre': True}), ('gusts', {'gusts': True})):
            out += [(m, None, 100 + 10 * len(out) + s, extra) for s in range(n_fa)]
    return out


def report(res):
    F = 1 << V.FRAME_LOG2
    vs, ve = int(V_START * V.FS) // F, int((V_STOP + 0.3) * V.FS) // F
    lines = ['| mounting | voice at the ring (dB SPL) | per-mic SNR vs rotors | range of a 90 dB shout '
             '| Pd | direction right |', '|---|---|---|---|---|---|']
    fa = {}
    for m, mk in MOUNTS.items():
        rows = {}
        for r in res:
            if r['mount'] != m:
                continue
            if r['vdb'] is None:
                k = 'manoeuvre' if r['extra'].get('manoeuvre') else 'gusts' if r['extra'].get('gusts') else 'hover'
                d = r['det'][50:]                # after the noise floor has settled
                ev = int(((d[1:] == 1) & (d[:-1] == 0)).sum() + d[0])
                t = len(d) * F / V.FS
                a = fa.setdefault((m, k), [0, 0.0])
                a[0] += ev
                a[1] += t
                continue
            key = (r['vdb'], bool(r['extra']))
            got = bool(r['det'][vs:ve].any())
            sp = r['sp'][vs:ve].astype(bool) & r['det'][vs:ve].astype(bool)
            ok = None if not sp.any() else bool(np.bincount(r['best'][vs:ve][sp], minlength=9).argmax() == r['beam'])
            rows.setdefault(key, []).append((got, ok))
        for (vdb, man), v in sorted(rows.items()):
            pd = np.mean([g for g, _ in v])
            dirs = [o for _, o in v if o is not None]
            rng_m = 10 ** ((S.SHOUT_DB - vdb) / 20)
            lines.append(f"| {m}{' (manoeuvring)' if man else ''} | {vdb} | {vdb - mk['rotor_db']:+.0f} dB "
                         f"| {rng_m:.1f} m | {100 * pd:.0f}% ({sum(g for g, _ in v)}/{len(v)}) "
                         f"| {'-' if not dirs else f'{100 * np.mean(dirs):.0f}% ({sum(dirs)}/{len(dirs)})'} |")
    lines += ['', '| mounting | scene (no voice) | minutes | false detections | per minute |', '|---|---|---|---|---|']
    for (m, k), (ev, t) in sorted(fa.items()):
        lines.append(f'| {m} | {k} | {t / 60:.2f} | {ev} | {60 * ev / t:.2f} |')
    return '\n'.join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--quick', action='store_true')
    ap.add_argument('--out')
    a = ap.parse_args()
    with Pool(os.cpu_count()) as p:
        res = p.map(one, jobs(a.quick))
    txt = report(res)
    print(txt)
    if a.out:
        with open(a.out, 'w') as f:
            f.write('# Voice detector: measured on simulated drone scenes\n\n'
                    'Generated by `python3 voice/model/evaluate.py --out voice/EVAL.md` '
                    f'(defaults THR {V.THR_DEF}, RHO {V.RHO_DEF}, K {V.K_DEF}, RISE {V.RISE_DEF}; '
                    f'{SEC:.0f} s scenes, shout from {V_START} s to {V_STOP} s; see the docstring of '
                    'voice/model/evaluate.py for what each column means).\n\n' + txt + '\n')


if __name__ == '__main__':
    main()

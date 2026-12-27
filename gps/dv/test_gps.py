"""GPS receiver tests: the model's basics against IS-GPS-200, then the RTL (gps_core under
tb/tb_gps_core.cpp) against the bit-exact model (gps/model/gpshw.py).

    make -C gps test          (or: python3 -m pytest -q gps/dv/test_gps.py)
"""
import json
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
GPS = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(GPS, 'model'))

import gpslib as g          # noqa: E402
import gpshw as hw          # noqa: E402
import gpssim               # noqa: E402
import receiver as R        # noqa: E402

BUILD = os.path.join(HERE, 'build')
RTL = [os.path.join(GPS, 'rtl', f) for f in
       ('gps_pkg.sv', 'gps_ca.sv', 'gps_chan.sv', 'gps_loop.sv', 'gps_acq.sv', 'gps_core.sv')]


# ------------------------------------------------------------------ helpers
def sim_file(name, *args):
    """A recording from gpssim.py, made once per set of arguments."""
    os.makedirs(BUILD, exist_ok=True)
    path = os.path.join(BUILD, name)
    stamp = path + '.args'
    want = ' '.join(args)
    if not (os.path.exists(path) and os.path.exists(stamp) and open(stamp).read() == want):
        subprocess.run([sys.executable, os.path.join(GPS, 'model', 'gpssim.py'), path, *args],
                       check=True, stderr=subprocess.DEVNULL)
        open(stamp, 'w').write(want)
    return path


def load(path):
    si, sq = gpssim.unpack(np.fromfile(path, dtype=np.uint8))
    return si, sq, json.load(open(path + '.json'))


_built = {}


def harness():
    if 'core' not in _built:
        obj = os.path.join(BUILD, 'obj_core')
        subprocess.run(['verilator', '--cc', '--exe', '--build', '-j', '0', '-O3', '-Wno-fatal', '-Wno-lint',
                        '-Wno-style', '--top-module', 'gps_core', '-Mdir', obj, *RTL,
                        os.path.join(HERE, 'tb', 'tb_gps_core.cpp'), '-o', 'tb_gps_core'],
                       check=True, stdout=subprocess.DEVNULL)
        _built['core'] = os.path.join(obj, 'tb_gps_core')
    return _built['core']


def run_core(rec, script):
    path = os.path.join(BUILD, 'script.txt')
    open(path, 'w').write('\n'.join(script) + '\n')
    out = subprocess.run([harness(), rec, path], check=True, capture_output=True, text=True).stdout
    return out.splitlines()


def u32(x):
    return x & 0xFFFFFFFF


def gain_words(params):
    """The 12 loop gain registers (0x040..) for a Params' pull, track and bit-loop sets."""
    words = []
    for gset in (params.pull, params.track, params.bit):
        kp1, sp1, kp2, sp2, kf1, sf1, kc, sc = gset
        for k, s in ((kp1, sp1), (kp2, sp2), (kf1, sf1), (kc, sc)):
            words.append((k & 0x3FFFF) | (s << 24))
    return words


def setup_script(params):
    s = [f'w 0x028 {u32(params.ifw)}', f'w 0x02C {params.pull_ms}', f'w 0x030 {params.sync_th}',
         f'w 0x034 {params.fcode0}', f'w 0x038 {params.ka}', f'w 0x014 {params.meas_n}',
         f'w 0x018 {params.meas_n}', f'w 0x03C {params.bit_en}']
    for i, w in enumerate(gain_words(params)):
        s.append(f'w {0x40 + 4 * i:#x} {w}')
    return s


# ------------------------------------------------------------------ model tests
def test_ca_codes():
    for prn in range(1, 33):
        b = g.ca_code_bits(prn)
        assert int(''.join(map(str, b[:10])), 2) == g.FIRST10_OCTAL[prn]
        # every code is balanced the way a Gold code is: 512 ones, 511 zeros
        assert int(b.sum()) == 512


def test_nav_roundtrip():
    eph = dict(wn=100, ura=0, health=0, tgd=-1e-8, iodc=77, toc=345600, af2=0, af1=1e-12, af0=1e-4,
               crs=10., dn=4e-9, m0=1.0, cuc=1e-6, e=0.01, cus=2e-6, sqrta=5153.6, toe=345600,
               cic=1e-7, omega0=-2.0, cis=-1e-7, i0=0.96, crc=200., omega=0.5, omegadot=-8e-9,
               iode=77, idot=1e-10)
    ints, q = g.quantize_eph(eph)
    d29 = d30 = 1
    for sf in (1, 2, 3, 4, 5):
        bits = g.encode_subframe(sf, 1234 + sf, ints, d29, d30)
        fields, sid, tow = g.decode_subframe(bits, d29, d30)
        assert (sid, tow) == (sf, 1234 + sf)
        for k, v in (fields or {}).items():
            assert v == q[k[:-1] if k in ('iode2', 'iode3') else k]
        assert bits[-2:] == [0, 0]
        # one wrong bit anywhere breaks a parity check
        bad = list(bits)
        bad[100] ^= 1
        assert g.decode_subframe(bad, d29, d30)[0] is None
        d29, d30 = bits[-2], bits[-1]


def test_model_fix():
    """The Python receiver (hardware model + firmware model) on a 25 s recording: a fix
    within 5 m from every measurement after the ephemerides are in."""
    path = sim_file('s25.bin', '--seconds', '25')
    si, sq, truth = load(path)
    logs = []
    rx = R.Receiver(si, sq, truth, log=logs.append)
    rx.acquire(0)
    for upto in range(204800, si.size + 1, 204800):
        rx.step(upto)
    assert len(rx.fixes) >= 3, '\n'.join(logs[-30:])
    for f in rx.fixes:
        assert np.linalg.norm(f['err']) < 5.0, f


# ------------------------------------------------------------------ RTL tests
def test_acq_rtl():
    """Acquisition engine == acq_search(), cell for cell, on present and absent PRNs, coarse
    and fine searches."""
    path = sim_file('s1.bin', '--seconds', '0.05')
    si, sq, truth = load(path)
    snap_i, snap_q = si[:32768], sq[:32768]
    present = [s['prn'] for s in truth['sats']][:3]
    cases = [(present[0], 1, hw.wordhz(-7000), hw.wordhz(500), 29, 0, 16),
             (present[1], 2, hw.wordhz(-5000), hw.wordhz(1000), 11, 0, 16),
             (31, 1, hw.wordhz(-2000), hw.wordhz(500), 9, 1000, 16),
             (present[2], 4, hw.wordhz(-3000), hw.wordhz(250), 5, 1900, 3),
             (present[0], 16, hw.wordhz(truth['sats'][0]['doppler']) - 10 * hw.wordhz(50), hw.wordhz(50),
              21, 2000, 1)]
    script = ['w 0x0AC 1', 'run 32768', 'r 0x0C4']
    for prn, k, fs, fst, nb, d0, nblk in cases:
        script += [f'w 0x090 {prn}', f'w 0x094 {k}', f'w 0x098 {u32(fs)}', f'w 0x09C {u32(fst)}',
                   f'w 0x0A0 {nb}', f'w 0x0A4 {d0}', f'w 0x0A8 {nblk}', 'w 0x0AC 2', 'wait',
                   'r 0x0B0', 'r 0x0B4', 'r 0x0B8', 'r 0x0BC', 'r 0x0C0']
    out = [ln.split() for ln in run_core(path, script) if ln.startswith('r ')]
    assert int(out[0][2], 16) == 0                 # the snapshot starts at sample 0
    vals = [int(o[2], 16) for o in out[1:]]
    for i, (prn, k, fs, fst, nb, d0, nblk) in enumerate(cases):
        peak, pd, pb, tot = hw.acq_search(snap_i, snap_q, prn, k, fs, fst, nb, d0, nblk)
        got = vals[5 * i: 5 * i + 5]
        assert got[:3] == [peak, pd, pb], (prn, got, (peak, pd, pb))
        assert got[3] | (got[4] << 32) == tot


def track_compare(path, seconds, start_after=32768 + 4096, params=None, nsat=None):
    """Start channels as the Python receiver would, run the RTL and the model, compare
    every nav record and measurement latch."""
    si, sq, truth = load(path)
    params = params or hw.Params(meas_n=204800)
    logs = []
    rx = R.Receiver(si, sq, truth, log=logs.append, params=params)
    rx.prns = [s['prn'] for s in truth['sats']][:nsat or 12]
    # the snapshot is samples 0..32767; channels start a little after the RTL's capture run
    orig = R.start_params

    rx_acq_at = start_after
    found = []
    snap_i, snap_q = si[:32768], sq[:32768]
    for prn in rx.prns:
        nb = int(2 * R.ACQ_FMAX / R.ACQ_FSTEP) + 1
        fstart, fstep = hw.wordhz(-R.ACQ_FMAX), hw.wordhz(R.ACQ_FSTEP)
        peak, d, b, tot = hw.acq_search(snap_i, snap_q, prn, 2, fstart, fstep, nb, 0, 16)
        ff0 = fstart + b * fstep - 10 * hw.wordhz(R.FINE_FSTEP)
        fpk, fd, fb, _ = hw.acq_search(snap_i, snap_q, prn, 8, ff0, hw.wordhz(R.FINE_FSTEP), 21,
                                       (d - 64) % 2048, 1)
        fcw = hw.wrap_py(ff0 + fb * hw.wordhz(R.FINE_FSTEP), 32)
        p0, fcode = orig(fcw, 0, fd, 0, rx_acq_at)
        found.append((len(found), prn, rx_acq_at, p0, fcw, fcode))
    trk = hw.Track(params)
    script = setup_script(params) + ['w 0x0AC 1', 'run 32768']
    for k, prn, at, p0, fcw, fcode in found:
        trk.start(k, prn, at, p0, fcw, fcode)
        script += [f'w 0x0D0 {prn}', f'w 0x0D4 {p0 >> 32}', f'w 0x0D8 {p0 & 0xFFFFFFFF}',
                   f'w 0x0DC {u32(fcw)}', f'w 0x0E0 {fcode}', f'w 0x0E4 {at}', f'w 0x0E8 {0x100 | k}']
    n_end = int(seconds * hw.FS)
    script += [f'run {n_end}', 'r 0x00C']
    out = run_core(path, script)
    n_rtl = int([ln for ln in out if ln.startswith('r c')][-1].split()[2], 16)
    rec_m, meas_m = trk.run(si, sq, n_rtl)
    rtl_rec = []
    for ln in out:
        if ln.startswith('rec '):
            hi, lo = int(ln.split()[1], 16), int(ln.split()[2], 16)
            v = (hi << 32) | lo
            si_ = (v >> 22) & 0x3FFFFF
            sq_ = v & 0x3FFFFF
            rtl_rec.append([v >> 60, (v >> 44) & 0xFFFF, si_ - (1 << 22) if si_ >> 21 else si_,
                            sq_ - (1 << 22) if sq_ >> 21 else sq_])
    rtl_meas = []
    for ln in out:
        if ln.startswith('meas '):
            f = ln.split()
            row = [int(f[1])]
            for k in range(12):
                m0, m1 = int(f[2 + 2 * k], 16), int(f[3 + 2 * k])
                row += [m0 >> 31, (m0 >> 16) & 0x3FF, m0 & 0xFFFF, m1]
            rtl_meas.append(row)
    key = lambda r: (r[0], r[1])
    assert sorted(rtl_rec, key=key) == sorted(rec_m.tolist(), key=key)
    assert rtl_meas == meas_m.tolist()
    return rec_m, meas_m, found


def test_track_rtl():
    """Tracking channels + loop engine == the model: every 20 ms bit record and every
    measurement latch, bit for bit, 12 channels, 1.6 s (bit sync happens in it)."""
    path = sim_file('s2.bin', '--seconds', '2')
    rec, meas, found = track_compare(path, 1.6)
    assert len(found) == 12
    assert len({r[0] for r in rec}) == 12          # every channel found its bit edges
    assert len(meas) >= 7


def test_track_rtl_weak():
    """The same comparison through a fade: 1.5 s at normal strength (bit sync, the bit loop
    takes over), then down to 27 dB-Hz, where only the 20 ms bit loop holds the carrier.
    Bit for bit for 4 s, and every channel still producing records at the end."""
    path = sim_file('fade27.bin', '--seconds', '4', '--fade-to', '27', '--fade-at', '1.5',
                    '--fade-len', '0.5')
    rec, meas, found = track_compare(path, 4.0)
    late = {r[0] for r in rec if r[1] > 3500}
    assert len(late) == 12, late
    # in phase: |I| well above |Q| over the last second, on the weak signal
    tail = np.array([r for r in rec if r[1] > 3000])
    assert np.mean(np.abs(tail[:, 2])) > 3 * np.mean(np.abs(tail[:, 3]))


def test_udp():
    """gps_udp on its own (tb/tb_gps_udp.sv): gaps filled, errors counted, other ports
    dropped, with the FIFO pushing back at random."""
    d = os.path.join(BUILD, 'udp')
    os.makedirs(d, exist_ok=True)
    subprocess.run(['verilator', '--binary', '-j', '0', '--timing', '-Wno-fatal', '-Wno-lint', '-Wno-style',
                    '--top-module', 'tb_gps_udp', '-Mdir', d,
                    os.path.join(GPS, '..', 'netstack', 'rtl', 'net_pkg.sv'),
                    os.path.join(GPS, 'rtl', 'gps_udp.sv'), os.path.join(HERE, 'tb', 'tb_gps_udp.sv'),
                    '-o', 'tb'], check=True, stdout=subprocess.DEVNULL)
    out = subprocess.run([os.path.join(d, 'tb')], capture_output=True, text=True).stdout
    assert 'PASS gps_udp' in out and 'FAIL' not in out, out[-2000:]


def test_fw_nav():
    """The firmware's navigation code compiled for the PC (tb/fw_nav_host.c): subframes 1-3
    from gpslib decode with good parity into the same ephemeris, the satellite position and
    clock match gpslib's to 1 mm / 1e-15 s over a day around toe, and the math library
    (gm_sin, gm_cos, gm_atan2, gm_sqrt) matches libm to 1e-15."""
    import math
    exe = os.path.join(BUILD, 'fw_nav_host')
    os.makedirs(BUILD, exist_ok=True)
    subprocess.run(['gcc', '-O2', '-Wall', '-Werror', '-Wno-unused-function', '-o', exe, os.path.join(HERE, 'tb', 'fw_nav_host.c'),
                    '-I', os.path.join(GPS, '..', 'fw'), '-lm'], check=True)
    eph = dict(wn=100, ura=0, health=0, tgd=-1.1e-8, iodc=77, toc=352800, af2=0, af1=1.3e-12,
               af0=-2.1e-4, crs=10.5, dn=4.1e-9, m0=1.0, cuc=1e-6, e=0.013, cus=2e-6, sqrta=5153.6,
               toe=352800, cic=1e-7, omega0=-2.0, cis=-1e-7, i0=0.96, crc=200.25, omega=0.5,
               omegadot=-8e-9, iode=77, idot=1e-10)
    ints, q = g.quantize_eph(eph)
    lines, d29, d30 = [], 0, 0
    for sf in (1, 2, 3):
        bits = g.encode_subframe(sf, 58800 + sf, ints, d29, d30)
        words = [int(''.join(str(b) for b in bits[30 * k:30 * k + 30]), 2) for k in range(10)]
        lines.append(' '.join(str(v) for v in [d29, d30] + words))
        d29, d30 = bits[-2], bits[-1]
    times = [352800 + dt for dt in (-43200, -7200, -1, 0, 3.5, 1800, 7199, 43200)]
    lines += [str(len(times))] + [repr(float(t)) for t in times]
    out = subprocess.run([exe], input='\n'.join(lines) + '\n', capture_output=True, text=True,
                         check=True).stdout.splitlines()
    assert out[:4] == ['sf 1 ok 1 tow 58801', 'sf 2 ok 1 tow 58802', 'sf 3 ok 1 tow 58803', 'eph_ok 1'], out[:4]
    qe = dict(q)
    qe['iode'] = q['iode']
    for t, ln in zip(times, out[4:4 + len(times)]):
        f = ln.split()
        p = np.array([float(x) for x in f[1:4]])
        ref = np.array(g.sat_pos(qe, t)[:3])
        assert np.linalg.norm(p - ref) < 1e-3, (t, p, ref)
        assert abs(float(f[5]) - g.sat_clock(qe, t)[0]) < 1e-15, (t, f[5], g.sat_clock(qe, t))
    lla = [float(v) for v in out[4 + len(times)].split()[1:]]
    ref = g.ecef_to_lla(np.array([4484127.992325785, 550581.6865701446, 4487560.540900275]))
    assert abs(math.degrees(lla[0]) - ref[0]) < 1e-9 and abs(math.degrees(lla[1]) - ref[1]) < 1e-9, (lla, ref)
    assert abs(lla[2] - ref[2]) < 1e-3, (lla, ref)
    for ln in out[5 + len(times):]:
        x, s, c, a, r = (float(v) for v in ln.split()[1:])
        i = round(x / 0.37)
        assert abs(s - math.sin(x)) < 1e-15 and abs(c - math.cos(x)) < 1e-15, ln
        assert abs(a - math.atan2(x, 1.3 - 0.07 * i)) < 1e-15, ln
        assert abs(r - math.sqrt(x * x * 1e6 + 1e-3)) <= 1e-15 * r, ln


def test_board_lint():
    """board/nexys_a7_gps_top.sv with the whole SoC (GPS = 1) and the Xilinx primitives
    stubbed (dv/tb/xilinx_stubs.sv) elaborates and lints without errors."""
    root = os.path.join(GPS, '..')
    files = [ln.strip() for ln in open(os.path.join(root, 'rtl', 'soc.f')) if ln.strip()]
    p = subprocess.run(['verilator', '--lint-only', '-Wno-fatal', '-Wno-lint', '-Wno-style', '-Wno-MULTIDRIVEN',
                        '--top-module', 'nexys_a7_gps_top', '-Ibeamformer/rtl', '-Ispectro/rtl', '-Ikws/rtl',
                        '-F', 'ip/riscv-core/rv32i_core.f', *files, 'dv/tb/xilinx_stubs.sv',
                        'board/nexys_a7_gps_top.sv'], cwd=root, capture_output=True, text=True)
    assert p.returncode == 0 and '%Error' not in p.stderr, p.stderr[-3000:]

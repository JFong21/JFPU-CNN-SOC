"""Functional coverage for the beamformer (make -C beamformer cov), the same scheme as the
SoC's dv/tb/fcov.py: every bin is named up front in ALL_BINS, a hole is a bin with a zero
count. Bins are taken from what the RTL did (its logs, read by dv/test_bf.py), never from
what a test meant to do:

    doa    every beam found as the direction of a block (all but -85 / +85 deg, which the
           design can't resolve from the endfire beams: test_bf.py NEVER_DOA)
    mode   automatic, manual (and clamped above the last beam), quiet, every raw mic
    sat    the FIR and the DC blocker saturating both ways; a block's power above 2^29
    pkt    packets with each header flag, the sequence number counting
    tx     udp_tx starts that came while busy (dropped), a start right as it went idle
    disp   every angle form (-45, -5, 0, 5, 45), each digit 0..9 in every place it can
           show, the quiet dashes, the manual mark
    led    each of the 16 LEDs lit, and all dark

The tests save into build/fcov/bf.json when pytest exits; make cov scores it with
dv/scripts/func_report.py --model beamformer/dv/fcov.py.
"""
import atexit
import collections
import json
import os

NBEAM = 37


def _bins():
    # every beam but 1 and 35, which are never the loudest (dv/test_bf.py NEVER_DOA)
    b = [f'doa:{k}' for k in range(NBEAM) if k not in (1, NBEAM - 2)]
    b += ['mode:auto', 'mode:manual', 'mode:manual_clamp', 'mode:quiet']
    b += [f'mode:raw:{m}' for m in range(8)]
    b += ['sat:fir_pos', 'sat:fir_neg', 'sat:dc_pos', 'sat:dc_neg', 'sat:pow_2_29']
    b += [f'pkt:flag:{f}' for f in ('quiet', 'manual', 'raw', 'none')] + ['pkt:seq_counts']
    b += ['tx:dropped', 'tx:start_at_idle']
    b += [f'disp:angle:{a}' for a in ('neg2', 'neg1', 'zero', 'pos1', 'pos2')]
    b += [f'disp:digit:tens:{d}' for d in range(1, 10)]      # angles step by 5 up to 90
    b += [f'disp:digit:ones:{d}' for d in (0, 5)]
    b += [f'disp:pow:{d}' for d in range(10)]
    b += ['disp:quiet', 'disp:manual']
    b += [f'led:{k}' for k in range(16)] + ['led:dark']
    return b


ALL_BINS = _bins()
_ALL = set(ALL_BINS)
assert len(_ALL) == len(ALL_BINS)


class Coverage:
    def __init__(self, path):
        self.path = path
        self.bins = collections.Counter()

    def hit(self, name, n=1):
        assert name in _ALL, f'bin {name} not in fcov.ALL_BINS'
        self.bins[name] += n

    def save(self):
        if not self.bins:
            return
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        old = {}
        if os.path.exists(self.path):
            with open(self.path) as f:
                old = json.load(f).get('bins', {})
        merged = collections.Counter(old)
        merged.update(self.bins)
        self.bins.clear()
        with open(self.path, 'w') as f:
            json.dump({'run': 'bf', 'bins': dict(merged)}, f, indent=1, sort_keys=True)


_cov = None


def cov():
    global _cov
    if _cov is None:
        here = os.path.dirname(os.path.abspath(__file__))
        _cov = Coverage(os.path.join(here, 'build', 'fcov', 'bf.json'))
        atexit.register(_cov.save)
    return _cov


def sample_display(disp, beam_angle=None, pow_digits=None, quiet=False, manual=False):
    """bins from one decoded display string ('P-25-45o', 'P 25----', ...)"""
    c = cov()
    if manual:
        c.hit('disp:manual')
    if quiet and not manual:
        c.hit('disp:quiet')
    c.hit(f'disp:pow:{int(disp[2])}')
    c.hit(f'disp:pow:{int(disp[3])}')
    if beam_angle is not None and not (quiet and not manual):
        a = beam_angle
        c.hit('disp:angle:' + ('zero' if a == 0 else ('neg' if a < 0 else 'pos') +
                               ('1' if abs(a) < 10 else '2')))
        if abs(a) >= 10:
            c.hit(f'disp:digit:tens:{abs(a) // 10}')
        c.hit(f'disp:digit:ones:{abs(a) % 10}')


def sample_led(led):
    c = cov()
    if led == 0:
        c.hit('led:dark')
    else:
        assert led & (led - 1) == 0, hex(led)
        c.hit(f'led:{15 - (led.bit_length() - 1)}')

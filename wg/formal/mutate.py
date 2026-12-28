#!/usr/bin/env python3
"""Mutants of wg_replay.sv that replay.sby's prove task must catch (each one fails it).
    python3 wg/formal/mutate.py"""
import os, shutil, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', 'rtl', 'wg_replay.sv')
MUTANTS = {
    'ignores_bits':     ("&& !bits[off[$clog2(WIN)-1:0]]", ""),
    'window_wraps':     ("off < 64'(WIN)", "off < 64'(2 * WIN)"),
    'no_reject_limit':  ("(ctr < REJECT) && ", ""),
    'equal_is_above':   ("ctr > top", "ctr >= top"),
    'slide_forgets':    ("((bits << sh[$clog2(WIN)-1:0]) | WIN'(1))", "WIN'(1)"),
    'mark_wrong_bit':   ("(WIN'(1) << off[$clog2(WIN)-1:0])", "(WIN'(2) << off[$clog2(WIN)-1:0])"),
}
src = open(SRC).read()
bad = 0
for name, (a, b) in MUTANTS.items():
    assert src.count(a) == 1, name
    d = tempfile.mkdtemp()
    os.makedirs(os.path.join(d, 'rtl')); os.makedirs(os.path.join(d, 'formal'))
    open(os.path.join(d, 'rtl', 'wg_replay.sv'), 'w').write(src.replace(a, b))
    for f in ('replay.sby', 'replay_formal.sv'):
        shutil.copy(os.path.join(HERE, f), os.path.join(d, 'formal', f))
    r = subprocess.run(['sby', '-f', 'replay.sby', 'prove'], cwd=os.path.join(d, 'formal'),
                       capture_output=True, text=True)
    caught = 'DONE (PASS' not in r.stdout
    bad += not caught
    print(f"  {'caught' if caught else 'MISSED'}  {name}", flush=True)
    shutil.rmtree(d)
print(f'wg replay mutants: {len(MUTANTS) - bad}/{len(MUTANTS)} caught')
sys.exit(1 if bad else 0)

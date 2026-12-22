"""sar/fusion_eval.py: its world model is lined up with the firmware's camera geometry, and on a
few fixed-seed search legs the fused firmware beats each camera alone where it should.
(The eval's inputs are models, not camera recordings: see its docstring.)"""
import math
import os
import random
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..'))
from sar import fusion_eval as E  # noqa: E402
from sar import geo as G          # noqa: E402
from sar import lepton as L       # noqa: E402


def test_recall_table():
    assert E.p_detect(4.3) == 0.15 and E.p_detect(16.6) == 0.63 and E.p_detect(40) == 0.63
    assert 0.15 < E.p_detect(5) < 0.28 and E.p_detect(1.5) == 0.035


def test_person_shows_where_the_firmware_projects():
    """A warm person drawn on the ground shows in the thermal frame at the pixel geo_float
    maps back to the person's place: the eval and fw/geo.h agree on the camera."""
    sc = dict(E.DEFAULTS, **E.SCENARIOS['night_40'])
    w = E.World(random.Random(3), sc)
    p = w.people[0]
    dy = p['y'] - 6.0                                      # the drone 6 m short of them
    w.np_rng = np.random.default_rng(0)
    with_p = w.thermal(dy).astype(np.int64)
    w.people = []                                          # the same ground (and noise) without anyone
    w.np_rng = np.random.default_rng(0)
    w._paint()
    without = w.thermal(dy).astype(np.int64)
    d = with_p - without
    y, x = np.unravel_index(np.argmax(d), d.shape)
    assert d[y, x] > 300                                   # 3 C warmer at least
    n, e = G.offset_float(sc['alt'], 0.0, 90.0, E.HFOV_TH, 2 * x + 1, 2 * y + 1)
    assert math.hypot(e - p['x'], n + dy - p['y']) < 0.6, (e, n + dy, p)


def test_fused_beats_each_camera(tmp_path):
    r = E.evaluate(['cool_40'], trials=4, seed=7, log=lambda *a: None)['cool_40']['modes']
    assert r['new']['found'] > r['colour']['found'], r
    assert r['new']['false'] * 3 < r['thermal']['false'], r
    r = E.evaluate(['night_40'], trials=2, seed=7, log=lambda *a: None)['night_40']['modes']
    assert r['new']['found'] == r['thermal']['found'] and r['colour']['found'] == 0, r

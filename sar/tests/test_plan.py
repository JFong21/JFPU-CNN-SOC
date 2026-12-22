"""Search planner: strips touch, patterns cover their area, exports load."""
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..'))
from sar import plan as P  # noqa: E402


def test_footprint_and_sweep():
    w, l = P.footprint(40, 50, 38.9)
    assert abs(w - 2 * 40 * math.tan(math.radians(25))) < 1e-9 and l < w
    # the colour camera is the narrower one, so it sets the sweep
    assert abs(P.sweep_width(40, detect=1.0) - w) < 1e-9


def test_parallel_covers_rectangle():
    sw = P.sweep_width(40, detect=1.0)
    pts = P.parallel(200, 200, sw)
    # every strip runs the full length, strips are `sw` apart, and they span the width
    xs = sorted({round(e, 6) for _, e in pts})
    assert all(abs((b - a) - sw) < 1e-6 for a, b in zip(xs, xs[1:]))
    assert xs[-1] - xs[0] + sw >= 200 - 1e-6
    assert P.coverage_grid(pts, sw, 100, cell=2) > 0.99


def test_parallel_rotated_same_length():
    a = P.parallel(300, 500, 30)
    b = P.parallel(300, 500, 30, heading=37)
    assert abs(P.path_length(a) - P.path_length(b)) < 1e-6
    assert all(abs(math.hypot(*p) - math.hypot(*q)) < 1e-6 for p, q in zip(a, b))


def test_expanding_square_no_gaps():
    sw = P.sweep_width(40, detect=1.0)
    pts = P.expanding_square(100, sw)
    assert pts[0] == (0.0, 0.0)
    legs = [math.dist(a, b) for a, b in zip(pts, pts[1:])]
    assert [round(x / sw) for x in legs[:6]] == [1, 1, 2, 2, 3, 3]
    assert P.coverage_grid(pts, sw, 100, cell=2) > 0.97


def test_sector_spokes():
    pts = P.sector(150, heading=10)
    # 3 legs through the datum, ends on the circle every 60 degrees
    ends = [p for p in pts if math.hypot(*p) > 1]
    assert len(ends) == 6 and all(abs(math.hypot(*p) - 150) < 1e-6 for p in ends)
    angs = sorted(round(math.degrees(math.atan2(e, n)) % 360) for n, e in ends)
    assert angs == [10, 70, 130, 190, 250, 310]
    assert pts[-1] == (0.0, 0.0)


def test_pod_formula():
    assert P.pod(10, 0, 1000) == 0
    assert abs(P.pod(10, 100, 1000) - (1 - math.exp(-1))) < 1e-12
    p = P.plan('parallel', 37.0, -122.0, 40, width=300, length=300)
    assert 0.5 < p['pod'] < 1


def test_latlon_round_trip():
    for n, e in [(0, 0), (500, -300), (-1200, 2500)]:
        la, lo = P.to_latlon(47.6, -122.3, n, e)
        n2, e2 = P.to_local(47.6, -122.3, la, lo)
        assert abs(n2 - n) < 1e-6 and abs(e2 - e) < 1e-6


def test_exports(tmp_path):
    out, w = tmp_path / 'a.plan', tmp_path / 'a.waypoints'
    p = P.main(['square', '--lat', '37.42', '--lon', '-122.08', '--radius', '120', '--alt', '35',
                '-o', str(out), '--wpl', str(w)])
    j = json.loads(out.read_text())
    items = j['mission']['items']
    assert items[0]['command'] == 22 and items[-1]['command'] == 20
    wps = [i for i in items if i['command'] == 16]
    assert len(wps) == len(p['latlon'])
    assert all(i['Altitude'] == 35 and i['frame'] == 3 for i in items)
    lines = w.read_text().splitlines()
    assert lines[0] == 'QGC WPL 110'
    rows = [l.split('\t') for l in lines[1:]]
    assert all(len(r) == 12 for r in rows)
    assert [int(r[0]) for r in rows] == list(range(len(rows)))
    assert int(rows[0][1]) == 1 and int(rows[-1][3]) == 20
    assert abs(float(rows[3][8]) - 37.42) < 1e-9          # first turn point is the datum


def test_zoom_speed():
    # zoom 1 is never the limit; each zoom step trades speed for detail
    v1, v2, v4 = (P.max_speed(40, z) for z in (1, 2, 4))
    assert v1 > 50 and 8 < v2 < 10 and 2 < v4 < 2.5 and v1 > v2 > v4
    # higher up, the view is longer, so the drone can go faster
    assert P.max_speed(60, 2) > v2
    assert abs(P.sweep_time(4) - 16 / 3.9) < 1e-9

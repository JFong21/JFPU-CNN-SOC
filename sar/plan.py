"""Search pattern planner for the search drone.

Turns "search this area" into a flight plan the flight controller can fly, sized from the
cameras so the strips touch, and says how much of the area the plan sees and how likely it
is to find someone there.

Patterns (the three that search-and-rescue manuals teach, IAMSAR vol. II):
  parallel   back-and-forth strips over a rectangle (a big area with an even chance anywhere)
  square     expanding square from the last known point (the person is probably near it)
  sector     wheel spokes through the last known point (small area, fast first look)

Probability of detection for one pass with sweep width W, track length L over area A is
POD = 1 - exp(-W L / A) (the "random search" formula of Koopman, which manuals use because
real searches are never perfectly even). The sweep width is the ground footprint of the
narrower camera times a detection factor (how often the detector fires on a person in view;
0.8 is a guess until flight tests measure it).

Output: a QGroundControl .plan file (JSON) and a Mission Planner / ArduPilot waypoint file
(QGC WPL 110 text). Both use heights above the take-off point.

  python3 -m sar.plan parallel --lat 37.42 --lon -122.08 --width 400 --length 600 --alt 40 -o leg.plan
  python3 -m sar.plan square --lat 37.42 --lon -122.08 --radius 300 --alt 40 --wpl sq.waypoints
"""
import argparse
import json
import math

EARTH_R = 6378137.0
CAMERAS = {                     # name: (horizontal, vertical field of view in degrees)
    'ov7670': (50.0, 38.9),     # the colour camera with its stock lens (320x240 used)
    'lepton': (57.0, 44.0),     # FLIR Lepton 3.5 (shutter version)
}


def footprint(alt_m, hfov_deg, vfov_deg):
    """Ground size (across, along) in metres of a camera looking straight down."""
    return (2 * alt_m * math.tan(math.radians(hfov_deg / 2)),
            2 * alt_m * math.tan(math.radians(vfov_deg / 2)))


def sweep_width(alt_m, cameras=('ov7670', 'lepton'), detect=0.8):
    """Effective sweep width: the narrowest camera's ground width times the detection factor."""
    return min(footprint(alt_m, *CAMERAS[c])[0] for c in cameras) * detect


# The colour camera's zoom scan (fw/zoom.h): tiles a second. rtl/cam_dvp.sv starts a capture
# at a frame boundary, and the firmware ARMs the next one only after copying the last frame out
# (and moving the window), which misses the boundary right after it: a tile every 2 frames.
# Zoom 1 is the QVGA picture at ~15 frames/s, zoom 2 and 4 VGA windows at ~7.8 frames/s.
ZOOM_TILES_PER_S = {1: 15.0 / 2, 2: 7.8 / 2, 4: 7.8 / 2}


def sweep_time(zoom):
    """seconds for the zoom scan to look at the whole view once"""
    return zoom * zoom / ZOOM_TILES_PER_S[zoom]


def max_speed(alt_m, zoom, sightings=3):
    """Fastest ground speed at which a person stays in the colour camera's view for `sightings`
    sweeps (fw/sar.c alerts after 3 sightings of a person), m/s"""
    along = footprint(alt_m, *CAMERAS['ov7670'])[1]
    return along / (sightings * sweep_time(zoom))


def to_latlon(lat0, lon0, north, east):
    """Local metres -> degrees (flat earth around the start point; fine for a few km)."""
    lat = lat0 + math.degrees(north / EARTH_R)
    lon = lon0 + math.degrees(east / (EARTH_R * math.cos(math.radians(lat0))))
    return lat, lon


def to_local(lat0, lon0, lat, lon):
    return (math.radians(lat - lat0) * EARTH_R,
            math.radians(lon - lon0) * EARTH_R * math.cos(math.radians(lat0)))


def rot(n, e, deg):
    """Rotate a local offset clockwise by deg (a compass rotation)."""
    a = math.radians(deg)
    return n * math.cos(a) - e * math.sin(a), n * math.sin(a) + e * math.cos(a)


def parallel(width, length, spacing, heading=0.0):
    """Strips along `heading`, `length` long, stepping right across `width`. The rectangle is
    centred on (0, 0). Returns local (north, east) turn points."""
    n_strips = max(1, math.ceil(width / spacing))
    # centre the strips: the first one is half a spacing in from the edge
    x0 = -(n_strips - 1) * spacing / 2
    pts = []
    for i in range(n_strips):
        x = x0 + i * spacing
        ys = (-length / 2, length / 2) if i % 2 == 0 else (length / 2, -length / 2)
        for y in ys:
            pts.append(rot(y, x, heading))
    return pts


def expanding_square(radius, spacing, heading=0.0):
    """Expanding square from the datum: legs of 1, 1, 2, 2, 3, 3 ... spacings, turning right,
    until the swept square reaches `radius` from the centre on all four sides."""
    pts = [(0.0, 0.0)]
    n = e = 0.0
    lo_n = hi_n = lo_e = hi_e = 0.0
    dirs = [(1, 0), (0, 1), (-1, 0), (0, -1)]       # north, east, south, west: right turns
    k = 0
    while True:
        leg = (k // 2 + 1) * spacing
        dn, de = dirs[k % 4]
        n, e = n + dn * leg, e + de * leg
        lo_n, hi_n, lo_e, hi_e = min(lo_n, n), max(hi_n, n), min(lo_e, e), max(hi_e, e)
        pts.append(rot(n, e, heading))
        # each leg sweeps the side it runs along; the west side is the last one a ring
        # reaches, so stop after the north leg that sweeps it
        if min(hi_n, -lo_n, hi_e, -lo_e) + spacing / 2 >= radius and k % 4 == 0:
            break
        k += 1
    return pts


def sector(radius, heading=0.0, n_legs=3):
    """IAMSAR sector search: legs through the datum, each 2 radii long, 120 degrees apart for
    3 legs (60 degrees between the spokes). Each leg runs out to the edge and straight back
    across through the datum to the far edge. Returns to the datum at the end."""
    turn = 180.0 / n_legs                         # degrees between neighbouring spokes
    pts = [(0.0, 0.0)]
    for i in range(n_legs):
        a = heading + i * 2 * turn
        pts.append(rot(radius, 0.0, a))
        pts.append(rot(radius, 0.0, a + 180))
    pts.append((0.0, 0.0))
    return pts


def path_length(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def pod(sweep, length, area):
    return 1 - math.exp(-sweep * length / area) if area > 0 else 1.0


def coverage_grid(pts, sweep, half, cell=2.0):
    """Fraction of the square [-half, half]^2 that lies within sweep/2 of the path (the swept
    area; what a perfect detector would see). Used to check the planner leaves no gaps."""
    n = int(2 * half / cell)
    seen = 0
    r = sweep / 2
    segs = list(zip(pts, pts[1:]))
    for i in range(n):
        for j in range(n):
            p = (-half + (i + 0.5) * cell, -half + (j + 0.5) * cell)
            for a, b in segs:
                if _dist_seg(p, a, b) <= r:
                    seen += 1
                    break
    return seen / (n * n)


def _dist_seg(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


# ---- exports -------------------------------------------------------------------------------
def qgc_plan(lat0, lon0, alt, latlons, speed):
    """A QGroundControl .plan file: take off, the turn points, return to launch."""
    items = []

    def item(cmd, params, seq):
        return {'type': 'SimpleItem', 'autoContinue': True, 'command': cmd, 'doJumpId': seq + 1,
                'frame': 3, 'params': params, 'AMSLAltAboveTerrain': None, 'Altitude': alt,
                'AltitudeMode': 1}

    items.append(item(22, [0, 0, 0, None, lat0, lon0, alt], 0))                 # NAV_TAKEOFF
    items.append(item(178, [1, speed, -1, 0, 0, 0, 0], 1))                      # DO_CHANGE_SPEED
    for i, (la, lo) in enumerate(latlons):
        items.append(item(16, [0, 0, 0, None, round(la, 7), round(lo, 7), alt], i + 2))  # NAV_WAYPOINT
    items.append(item(20, [0, 0, 0, 0, 0, 0, 0], len(items)))                   # NAV_RETURN_TO_LAUNCH
    return {
        'fileType': 'Plan', 'version': 1, 'groundStation': 'jfpu-sar',
        'geoFence': {'circles': [], 'polygons': [], 'version': 2},
        'rallyPoints': {'points': [], 'version': 2},
        'mission': {'version': 2, 'firmwareType': 3, 'vehicleType': 2, 'cruiseSpeed': speed,
                    'hoverSpeed': speed, 'plannedHomePosition': [lat0, lon0, 0], 'items': items},
    }


def wpl(lat0, lon0, alt, latlons, speed):
    """QGC WPL 110 text (Mission Planner, ArduPilot 'mission load'). Line 0 is home."""
    rows = [(0, 1, 0, 16, 0, 0, 0, 0, lat0, lon0, 0, 1),
            (1, 0, 3, 22, 0, 0, 0, 0, lat0, lon0, alt, 1),
            (2, 0, 3, 178, 1, speed, -1, 0, 0, 0, 0, 1)]
    for la, lo in latlons:
        rows.append((len(rows), 0, 3, 16, 0, 0, 0, 0, la, lo, alt, 1))
    rows.append((len(rows), 0, 3, 20, 0, 0, 0, 0, 0, 0, 0, 1))
    out = ['QGC WPL 110']
    for r in rows:
        out.append('\t'.join(f'{v:.7f}' if isinstance(v, float) else str(v) for v in r))
    return '\n'.join(out) + '\n'


def plan(kind, lat, lon, alt, width=0.0, length=0.0, radius=0.0, heading=0.0, speed=5.0,
         detect=0.8, cameras=('ov7670', 'lepton'), overlap=0.0):
    """Returns a dict: local points, lat/lon points, length, time, area, sweep, POD."""
    sweep = sweep_width(alt, cameras, detect)
    spacing = sweep * (1 - overlap)
    if kind == 'parallel':
        pts = parallel(width, length, spacing, heading)
        area = width * length
    elif kind == 'square':
        pts = expanding_square(radius, spacing, heading)
        area = (2 * radius) ** 2
    elif kind == 'sector':
        pts = sector(radius, heading)
        area = math.pi * radius ** 2
    else:
        raise ValueError(kind)
    L = path_length(pts)
    return {
        'kind': kind, 'local': pts, 'latlon': [to_latlon(lat, lon, n, e) for n, e in pts],
        'length_m': L, 'time_s': L / speed, 'area_m2': area, 'sweep_m': sweep, 'spacing_m': spacing,
        'pod': pod(sweep, L, area),
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('kind', choices=['parallel', 'square', 'sector'])
    ap.add_argument('--lat', type=float, required=True, help='centre / last known point')
    ap.add_argument('--lon', type=float, required=True)
    ap.add_argument('--alt', type=float, default=40.0, help='height above take-off, m')
    ap.add_argument('--width', type=float, default=300.0, help='parallel: across the strips, m')
    ap.add_argument('--length', type=float, default=300.0, help='parallel: along the strips, m')
    ap.add_argument('--radius', type=float, default=200.0, help='square/sector: m')
    ap.add_argument('--heading', type=float, default=0.0, help='strip / first leg direction, deg')
    ap.add_argument('--speed', type=float, default=5.0, help='m/s (slow enough for 8 fps thermal)')
    ap.add_argument('--detect', type=float, default=0.8, help='chance the detector fires on a person in view')
    ap.add_argument('--overlap', type=float, default=0.0, help='strip overlap, 0..0.9')
    ap.add_argument('--zoom', type=int, default=2, choices=(1, 2, 4),
                    help="the colour camera's zoom scan (fw/zoom.h; MAV_CMD_USER_3 param4), for the speed check")
    ap.add_argument('-o', '--out', help='QGroundControl .plan file')
    ap.add_argument('--wpl', help='QGC WPL 110 waypoint file')
    a = ap.parse_args(argv)
    p = plan(a.kind, a.lat, a.lon, a.alt, a.width, a.length, a.radius, a.heading, a.speed,
             a.detect, overlap=a.overlap)
    print(f"{p['kind']}: {len(p['local'])} points, {p['length_m']:.0f} m, "
          f"{p['time_s'] / 60:.1f} min at {a.speed} m/s, sweep {p['sweep_m']:.1f} m, "
          f"strips {p['spacing_m']:.1f} m apart, area {p['area_m2'] / 1e4:.2f} ha, "
          f"POD {100 * p['pod']:.0f}%")
    vmax = max_speed(a.alt, a.zoom)
    print(f"zoom {a.zoom}: a sweep of the view every {sweep_time(a.zoom):.1f} s; at most {vmax:.1f} m/s "
          f"for 3 sightings of each person" + (' - TOO FAST, slow down or zoom out' if a.speed > vmax else ''))
    if a.out:
        with open(a.out, 'w') as f:
            json.dump(qgc_plan(a.lat, a.lon, a.alt, p['latlon'], a.speed), f, indent=1)
    if a.wpl:
        with open(a.wpl, 'w') as f:
            f.write(wpl(a.lat, a.lon, a.alt, p['latlon'], a.speed))
    return p


if __name__ == '__main__':
    main()

"""Ground side of the search drone: listen to the drone, keep the list of finds, export them.

The drone's SAR board talks MAVLink through the flight controller, so whatever radio the
flight controller uses (SiK 915 MHz, Herelink, a Wi-Fi bridge) carries it, and a ground
station like QGroundControl forwards it on UDP. This tool listens on that UDP port (or a
serial port), and:

  - collects "SAR <kind><n> <lat> <lon> <conf>%|<temp>C" finds from STATUSTEXT, merges finds
    from several drones that are within a few metres of each other, and keeps the best;
  - records where the drone flew (GLOBAL_POSITION_INT) and turns that into a coverage map:
    the share of a search area its cameras have looked at;
  - writes the finds as GeoJSON (web maps, QGIS), KML (Google Earth) and Cursor-on-Target
    events, which ATAK / WinTAK / iTAK show on the team's phones (UDP multicast 239.2.3.1:6969,
    the TAK default "SA" address);
  - builds COMMAND_LONG frames for the payload: arm / disarm the drop, release, strobe and
    siren, and camera tilt / temperature thresholds.

  python3 -m sar.gcs listen --udp 14550 --geojson finds.geojson --kml finds.kml --cot
  python3 -m sar.gcs cmd drop --udp-out 127.0.0.1:14550
"""
import argparse
import json
import math
import re
import socket
import struct
import time
import xml.sax.saxutils as su

from . import mavlink_lite as ML

ALERT = re.compile(r'^SAR ([WPTHFV])(\d+) (-?\d+\.\d{7}) (-?\d+\.\d{7}) (-?\d+)([%C])$')
DROP = re.compile(r'^SAR DROP (-?\d+\.\d{7}) (-?\d+\.\d{7})$')
KIND_NAME = {'P': 'person (colour camera)', 'W': 'warm person (both cameras)',
             'T': 'heat source (thermal only)', 'F': 'fire',
             # by day a heat-only find is a candidate, not an alert (fw/sarcore.h): a NOTICE, shown
             # as its own layer to check (someone under a canopy the colour camera can't see)
             'H': 'heat candidate by day (thermal only: check)',
             'V': 'voice (mic ring)'}
KIND_RANK = {'F': 3, 'V': 3, 'W': 2, 'P': 1, 'T': 0, 'H': -1}
COT_TYPE = {'P': 'a-u-G', 'W': 'a-u-G', 'T': 'a-u-G', 'H': 'a-u-G', 'F': 'a-h-G', 'V': 'a-u-G'}
CMD_ARM, CMD_BEACON, CMD_CONFIG, CMD_GRIPPER = 31010, 31011, 31012, 211


def parse_alert(text):
    """A drone STATUSTEXT -> dict, or None if it isn't a find."""
    m = ALERT.match(text)
    if not m:
        return None
    k, n, la, lo, v, unit = m.groups()
    d = {'kind': k, 'id': int(n), 'lat': float(la), 'lon': float(lo)}
    if unit == 'C':
        d['temp_c'] = int(v)
    else:
        d['conf'] = int(v)
    return d


def dist_m(lat1, lon1, lat2, lon2):
    """Haversine distance in metres."""
    r = 6371008.8
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(a))


class Finds:
    """Finds from every drone, merged by place. A find within `gate` metres of an earlier one
    of a compatible kind is the same thing seen again (by another drone, or the same drone on
    the next leg): it adds a sighting and can raise the kind (a 'P' later seen warm is 'W')."""

    def __init__(self, gate=10.0, fire_gate=25.0):
        self.gate, self.fire_gate = gate, fire_gate
        self.items = []

    def add(self, f, sysid=1, t=None):
        t = time.time() if t is None else t
        # fires, voices and people are different things; a voice's place is as rough as a fire's
        cls = lambda k: k if k in 'FV' else 'person'   # noqa: E731
        for it in self.items:
            if cls(it['kind']) != cls(f['kind']):
                continue
            if dist_m(it['lat'], it['lon'], f['lat'], f['lon']) <= (self.fire_gate if cls(f['kind']) != 'person' else self.gate):
                n = it['sightings']
                it['lat'] = (it['lat'] * n + f['lat']) / (n + 1)
                it['lon'] = (it['lon'] * n + f['lon']) / (n + 1)
                it['sightings'] = n + 1
                it['drones'] = sorted(set(it['drones']) | {sysid})
                it['last'] = t
                if KIND_RANK[f['kind']] > KIND_RANK[it['kind']]:
                    it['kind'] = f['kind']
                for key in ('conf', 'temp_c'):
                    if key in f:
                        it[key] = max(it.get(key, f[key]), f[key])
                return it, False
        it = dict(f, sightings=1, drones=[sysid], first=t, last=t, uid=f'sar-{sysid}-{f["kind"]}{f["id"]}')
        self.items.append(it)
        return it, True

    # ---- exports ----
    def geojson(self):
        feats = []
        for it in self.items:
            props = {k: it[k] for k in ('kind', 'sightings', 'drones', 'first', 'last', 'uid')}
            props['what'] = KIND_NAME[it['kind']]
            props.update({k: it[k] for k in ('conf', 'temp_c') if k in it})
            feats.append({'type': 'Feature', 'properties': props,
                          'geometry': {'type': 'Point', 'coordinates': [round(it['lon'], 7), round(it['lat'], 7)]}})
        return {'type': 'FeatureCollection', 'features': feats}

    def kml(self, track=()):
        out = ['<?xml version="1.0" encoding="UTF-8"?>',
               '<kml xmlns="http://www.opengis.net/kml/2.2"><Document><name>SAR finds</name>']
        for it in self.items:
            extra = f"{it['temp_c']} C" if 'temp_c' in it else f"{it.get('conf', 0)}%"
            out.append(f"<Placemark><name>{su.escape(it['kind'] + ' ' + extra)}</name>"
                       f"<description>{su.escape(KIND_NAME[it['kind']])}, seen {it['sightings']} times"
                       f"</description><Point><coordinates>{it['lon']:.7f},{it['lat']:.7f},0"
                       "</coordinates></Point></Placemark>")
        if track:
            coords = ' '.join(f'{lo:.7f},{la:.7f},0' for la, lo, *_ in track)
            out.append(f'<Placemark><name>flight track</name><LineString><tessellate>1</tessellate>'
                       f'<coordinates>{coords}</coordinates></LineString></Placemark>')
        out.append('</Document></kml>')
        return '\n'.join(out)

    def cot(self, it, stale_s=600, now=None):
        """A Cursor-on-Target event (the XML that TAK clients share positions with)."""
        now = time.time() if now is None else now
        ts = lambda s: time.strftime('%Y-%m-%dT%H:%M:%S.000Z', time.gmtime(s))
        extra = f"{it['temp_c']} C" if 'temp_c' in it else f"{it.get('conf', 0)}%"
        remarks = su.escape(f"{KIND_NAME[it['kind']]} {extra}, seen {it['sightings']}x by drone(s) "
                            f"{','.join(map(str, it['drones']))}")
        return (f'<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
                f'<event version="2.0" uid="{su.escape(it["uid"])}" type="{COT_TYPE[it["kind"]]}" how="m-g" '
                f'time="{ts(now)}" start="{ts(now)}" stale="{ts(now + stale_s)}">'
                f'<point lat="{it["lat"]:.7f}" lon="{it["lon"]:.7f}" hae="9999999.0" ce="15.0" le="9999999.0"/>'
                f'<detail><contact callsign="SAR {it["kind"]}{it["id"]}"/><remarks>{remarks}</remarks></detail>'
                f'</event>')


class Coverage:
    """Where the cameras have looked: a grid of `cell`-metre squares over a search area, marked
    when the drone flew over it with the camera footprint (straight-down cameras)."""

    def __init__(self, lat0, lon0, width, length, cell=5.0):
        self.lat0, self.lon0 = lat0, lon0
        self.half_w, self.half_l, self.cell = width / 2, length / 2, cell
        self.nx, self.ny = int(math.ceil(width / cell)), int(math.ceil(length / cell))
        self.seen = bytearray(self.nx * self.ny)

    def local(self, lat, lon):
        n = math.radians(lat - self.lat0) * 6378137.0
        e = math.radians(lon - self.lon0) * 6378137.0 * math.cos(math.radians(self.lat0))
        return n, e

    def mark(self, lat, lon, alt_m, hdg_deg, hfov=50.0, vfov=38.9):
        """Mark the footprint of a camera at alt_m looking down, rotated to the heading."""
        if alt_m <= 0:
            return
        n0, e0 = self.local(lat, lon)
        hw = alt_m * math.tan(math.radians(hfov / 2))      # half width (across track)
        hl = alt_m * math.tan(math.radians(vfov / 2))      # half length (along track)
        r = math.hypot(hw, hl)
        a = math.radians(hdg_deg)
        ca, sa = math.cos(a), math.sin(a)
        i0 = max(0, int((e0 - r + self.half_w) / self.cell))
        i1 = min(self.nx - 1, int((e0 + r + self.half_w) / self.cell))
        j0 = max(0, int((n0 - r + self.half_l) / self.cell))
        j1 = min(self.ny - 1, int((n0 + r + self.half_l) / self.cell))
        for j in range(j0, j1 + 1):
            cn = -self.half_l + (j + 0.5) * self.cell - n0
            for i in range(i0, i1 + 1):
                ce = -self.half_w + (i + 0.5) * self.cell - e0
                along = cn * ca + ce * sa
                across = -cn * sa + ce * ca
                if abs(along) <= hl and abs(across) <= hw:
                    self.seen[j * self.nx + i] = 1

    def fraction(self):
        return sum(self.seen) / len(self.seen)

    def ascii(self, step=1):
        rows = []
        for j in range(self.ny - 1, -1, -step):
            rows.append(''.join('#' if self.seen[j * self.nx + i] else '.' for i in range(0, self.nx, step)))
        return '\n'.join(rows)


def command_long(cmd, params=(0, 0, 0, 0, 0, 0, 0), target=(1, 100), seq=0, sysid=255, compid=190):
    """A COMMAND_LONG frame for the payload (default target: system 1, the camera component)."""
    p = list(params) + [0] * (7 - len(params))
    f = {f'param{i + 1}': float(v) for i, v in enumerate(p)}
    f.update(command=cmd, target_system=target[0], target_component=target[1], confirmation=0)
    return ML.encode(76, f, seq=seq, sysid=sysid, compid=compid)


COMMANDS = {
    'arm': lambda: command_long(CMD_ARM, (1,)),
    'disarm': lambda: command_long(CMD_ARM, (0,)),
    'drop': lambda: command_long(CMD_GRIPPER, (1, 0)),          # instance 1, action release
    'strobe': lambda: command_long(CMD_BEACON, (1,)),
    'siren': lambda: command_long(CMD_BEACON, (3,)),
    'quiet': lambda: command_long(CMD_BEACON, (0,)),
}


class Station:
    """Feeds MAVLink bytes in, keeps finds, the flight track, acks and the payload's other
    messages. Transport-free, so tests can push bytes straight in."""

    def __init__(self, coverage=None, finds=None, on_find=None):
        self.parser = ML.Parser()
        self.finds = finds or Finds()
        self.cov = coverage
        self.track = []
        self.acks = []
        self.texts = []
        self.drops = []
        self.on_find = on_find
        self.hdg = {}

    def feed(self, data, t=None):
        for name, f, sysid, compid in self.parser.feed(data):
            if name == 'GLOBAL_POSITION_INT' and compid == 1:
                la, lo, alt = f['lat'] / 1e7, f['lon'] / 1e7, f['relative_alt'] / 1000
                hdg = f['hdg'] / 100 if f['hdg'] != 65535 else self.hdg.get(sysid, 0.0)
                self.hdg[sysid] = hdg
                self.track.append((la, lo, alt, hdg, sysid))
                if self.cov:
                    self.cov.mark(la, lo, alt, hdg)
            elif name == 'STATUSTEXT':
                self.texts.append((sysid, f['severity'], f['text']))
                a = parse_alert(f['text'])
                if a:
                    it, new = self.finds.add(a, sysid, t)
                    if self.on_find:
                        self.on_find(it, new)
                m = DROP.match(f['text'])
                if m:
                    self.drops.append((sysid, float(m.group(1)), float(m.group(2))))
            elif name == 'COMMAND_ACK':
                self.acks.append((sysid, f['command'], f['result']))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = ap.add_subparsers(dest='op', required=True)
    li = sub.add_parser('listen')
    li.add_argument('--udp', type=int, default=14550, help='UDP port to listen on')
    li.add_argument('--serial', help='serial port instead (pyserial)')
    li.add_argument('--baud', type=int, default=57600)
    li.add_argument('--geojson'), li.add_argument('--kml')
    li.add_argument('--cot', action='store_true', help='send finds to TAK (239.2.3.1:6969)')
    li.add_argument('--area', nargs=4, type=float, metavar=('LAT', 'LON', 'WIDTH', 'LENGTH'),
                    help='search area for the coverage map (centre, metres)')
    li.add_argument('--seconds', type=float, default=0, help='stop after this long (0: never)')
    cm = sub.add_parser('cmd')
    cm.add_argument('what', choices=sorted(COMMANDS) + ['tilt', 'band', 'fire'])
    cm.add_argument('value', nargs='?', type=float, default=0)
    cm.add_argument('--udp-out', default='127.0.0.1:14550', help='host:port of the MAVLink router')
    a = ap.parse_args(argv)

    if a.op == 'cmd':
        if a.what in COMMANDS:
            fr = COMMANDS[a.what]()
        else:
            p = {'tilt': (a.value,), 'band': (0, a.value), 'fire': (0, 0, a.value)}[a.what]
            fr = command_long(CMD_CONFIG, p)
        host, port = a.udp_out.rsplit(':', 1)
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(fr, (host, int(port)))
        print(fr.hex())
        return

    cov = Coverage(*a.area) if a.area else None
    tak = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if a.cot else None

    def on_find(it, new):
        print(('NEW  ' if new else 'SEEN ') + f"{it['kind']} {it['lat']:.7f} {it['lon']:.7f} "
              f"x{it['sightings']} drones {it['drones']}")
        if tak:
            tak.sendto(st.finds.cot(it).encode(), ('239.2.3.1', 6969))

    st = Station(cov, on_find=on_find)
    if a.serial:
        import serial
        src = serial.Serial(a.serial, a.baud, timeout=0.2)
        read = lambda: src.read(4096)
    else:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(('0.0.0.0', a.udp))
        s.settimeout(0.2)

        def read():
            try:
                return s.recv(4096)
            except socket.timeout:
                return b''
    t_end = time.time() + a.seconds if a.seconds else None
    last = 0
    try:
        while t_end is None or time.time() < t_end:
            st.feed(read())
            if time.time() - last > 5:
                last = time.time()
                if a.geojson:
                    with open(a.geojson, 'w') as f:
                        json.dump(st.finds.geojson(), f, indent=1)
                if a.kml:
                    with open(a.kml, 'w') as f:
                        f.write(st.finds.kml(st.track))
                if cov:
                    print(f'coverage {100 * cov.fraction():.0f}%')
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()

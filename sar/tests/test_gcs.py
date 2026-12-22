"""Ground station: parses the drone's finds, merges them, maps coverage, builds commands."""
import json
import os
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..'))
from sar import gcs as G  # noqa: E402
from sar import mavlink_lite as ML  # noqa: E402
from sar import plan as P  # noqa: E402


def text(t, sysid=1, sev=2):
    return ML.encode(253, {'severity': sev, 'text': t}, sysid=sysid, compid=100)


def gpi(lat, lon, alt_m, hdg_deg, sysid=1):
    return ML.encode(33, {'lat': round(lat * 1e7), 'lon': round(lon * 1e7), 'alt': 0,
                          'relative_alt': round(alt_m * 1000), 'hdg': round(hdg_deg * 100)},
                     sysid=sysid, compid=1)


def test_parse_alert_formats():
    # the exact strings fw/sarcore.h makes (fw/test_sar.py checks the C side)
    assert G.parse_alert('SAR W3 37.4219983 -122.0840000 87%') == \
        {'kind': 'W', 'id': 3, 'lat': 37.4219983, 'lon': -122.084, 'conf': 87}
    assert G.parse_alert('SAR F1 -33.8000001 151.2000000 412C')['temp_c'] == 412
    assert G.parse_alert('SAR T12 0.0000000 0.0000000 -5C')['temp_c'] == -5
    assert G.parse_alert('SAR H2 37.4219983 -122.0840000 27C')['kind'] == 'H'    # day heat candidate
    assert G.parse_alert('SAR V5 37.4219983 -122.0840000 75%')['conf'] == 75      # a voice
    for bad in ('SAR DROP 1.0000000 2.0000000', 'SAR drop: not armed', 'SAR X1 1.0000000 2.0000000 5%',
                'SAR P1 1.0 2.0 5%', 'hello'):
        assert G.parse_alert(bad) is None


def test_merge_two_drones():
    st = G.Station()
    events = []
    st.on_find = lambda it, new: events.append(new)
    st.feed(text('SAR P1 37.4219983 -122.0840000 70%', sysid=1), t=1)
    st.feed(text('SAR W4 37.4220200 -122.0840100 91%', sysid=2), t=2)      # 2.5 m away: same person
    st.feed(text('SAR P2 37.4230000 -122.0840000 66%', sysid=1), t=3)      # 111 m away: another
    st.feed(text('SAR F1 37.4220000 -122.0840000 380C', sysid=1), t=4)     # fire never merges with people
    assert events == [True, False, True, True]
    a = st.finds.items[0]
    assert a['kind'] == 'W' and a['sightings'] == 2 and a['drones'] == [1, 2] and a['conf'] == 91
    assert len(st.finds.items) == 3 and st.finds.items[2]['temp_c'] == 380


def test_day_heat_candidate_and_voice():
    """A day-time heat candidate ('H') merges with people and is raised to 'W' when both cameras
    confirm it; a voice is its own class (never merged with a person 5 m away)."""
    st = G.Station()
    st.feed(text('SAR H1 37.4219983 -122.0840000 27C'), t=1)
    st.feed(text('SAR V2 37.4220400 -122.0840000 80%'), t=2)               # 4.5 m away
    st.feed(text('SAR W3 37.4220100 -122.0840000 85%'), t=3)               # 1.3 m away
    k = [it['kind'] for it in st.finds.items]
    assert k == ['W', 'V'], k
    assert 'check' in G.KIND_NAME['H']


def test_drop_text_and_acks():
    st = G.Station()
    st.feed(text('SAR DROP 37.4219983 -122.0840000'))
    st.feed(ML.encode(77, {'command': 211, 'result': 0, 'target_system': 255}, sysid=1, compid=100))
    assert st.drops == [(1, 37.4219983, -122.084)] and st.acks == [(1, 211, 0)]
    assert not st.finds.items


def test_exports_are_valid():
    st = G.Station()
    st.feed(text('SAR W1 37.4219983 -122.0840000 87%') + text('SAR F2 37.4300000 -122.0900000 450C'))
    st.feed(gpi(37.42, -122.08, 40, 90) + gpi(37.4201, -122.08, 40, 90))
    gj = json.loads(json.dumps(st.finds.geojson()))
    assert gj['features'][0]['geometry']['coordinates'] == [-122.084, 37.4219983]
    assert gj['features'][1]['properties']['temp_c'] == 450
    root = ET.fromstring(st.finds.kml(st.track))
    ns = '{http://www.opengis.net/kml/2.2}'
    assert len(root.findall(f'.//{ns}Placemark')) == 3      # two finds + the track
    ev = ET.fromstring(st.finds.cot(st.finds.items[1], now=0))
    assert ev.get('type') == 'a-h-G' and ev.get('stale') == '1970-01-01T00:10:00.000Z'
    assert ev.find('point').get('lat') == '37.4300000'


def test_coverage_follows_plan():
    # fly a parallel plan over a 200 x 200 m box at 40 m and check the map sees it all
    lat0, lon0 = 37.42, -122.08
    p = P.plan('parallel', lat0, lon0, 40, width=200, length=200, detect=1.0)
    cov = G.Coverage(lat0, lon0, 200, 200, cell=4)
    st = G.Station(cov)
    pts = p['latlon']
    for (la1, lo1), (la2, lo2) in zip(pts, pts[1:]):
        n1, e1 = P.to_local(lat0, lon0, la1, lo1)
        n2, e2 = P.to_local(lat0, lon0, la2, lo2)
        hdg = (G.math.degrees(G.math.atan2(e2 - e1, n2 - n1)) + 360) % 360
        steps = int(G.math.hypot(n2 - n1, e2 - e1) / 4) + 1
        for k in range(steps + 1):
            la, lo = P.to_latlon(lat0, lon0, n1 + (n2 - n1) * k / steps, e1 + (e2 - e1) * k / steps)
            st.feed(gpi(la, lo, 40, hdg))
    assert cov.fraction() > 0.97, cov.fraction()
    # half the plan: about half the area
    cov2 = G.Coverage(lat0, lon0, 200, 200, cell=4)
    for la, lo, alt, hdg, _ in st.track[:len(st.track) // 2]:
        cov2.mark(la, lo, alt, hdg)
    assert 0.35 < cov2.fraction() < 0.65


def test_commands_decode_like_the_firmware():
    for name, cmd, p1, p2 in (('arm', 31010, 1, 0), ('disarm', 31010, 0, 0), ('drop', 211, 1, 0),
                              ('strobe', 31011, 1, 0), ('siren', 31011, 3, 0)):
        got = ML.Parser().feed(G.COMMANDS[name]())
        assert len(got) == 1 and got[0][0] == 'COMMAND_LONG'
        f = got[0][1]
        assert (f['command'], f['param1'], f['param2']) == (cmd, p1, p2), name
        assert (f['target_system'], f['target_component']) == (1, 100)
    f = ML.Parser().feed(G.command_long(G.CMD_CONFIG, (0, 0, 60)))[0][1]
    assert f['param3'] == 60

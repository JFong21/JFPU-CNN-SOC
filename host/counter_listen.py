#!/usr/bin/env python3
"""The people counter's PC side: listen to the board's JSON reports, configure it, and bridge it
to MQTT / Home Assistant.

The board (fw/people.h) sends one JSON object per UDP datagram to its report host, by default
192.168.7.1:5006, so give the PC's Ethernet adapter that address (as for detect_cam.py --eth):

    python host/counter_listen.py listen                     # print every report
    python host/counter_listen.py listen --log counts.jsonl  # and keep them, one per line
    python host/counter_listen.py listen --mqtt localhost    # and publish them to an MQTT broker
    python host/counter_listen.py status                     # ask for a status now
    python host/counter_listen.py line 80 0 80 119           # counting line A -> B, frame pixels
    python host/counter_listen.py line off
    python host/counter_listen.py reset                      # zero the in/out totals
    python host/counter_listen.py period 1000                # status every 1000 ms (0 = off)
    python host/counter_listen.py here [--port 5006]         # make this PC the report host

Only `listen` binds the report port. The other commands use a port of their own (the board
replies to whoever asked, tagged "re"), so they never take reports away from a running listener.

Line direction (fw/counter.h): a line drawn top to bottom (80 0 80 119) counts left-to-right
walkers as "in"; one drawn left to right (0 60 159 60) counts bottom-to-top walkers as "in". Swap
A and B to flip it.

MQTT (needs `pip install paho-mqtt`): reports go to <prefix>/<dev>/event (crossings) and
<prefix>/<dev>/status, both JSON; <prefix>/<dev>/state is a retained {"in","out","occ","people"}
updated by both. With --ha, Home Assistant MQTT discovery configs for occupancy, in, out, people
in view and uptime are published (retained) under homeassistant/sensor/, so the sensors appear
by themselves.
"""
import argparse
import json
import socket
import struct
import sys
import time

BOARD = ('192.168.7.2', 5006)
PORT = 5006


# ---- commands (fw/people.h) -------------------------------------------------------------------
def cmd_status():
    return b'CQ'


def cmd_line(ax, ay, bx, by):
    for v, hi in ((ax, 159), (ay, 119), (bx, 159), (by, 119)):
        if not 0 <= v <= hi:
            raise ValueError(f'line points must be inside the 160x120 frame, got {(ax, ay, bx, by)}')
    return b'CL' + bytes([ax, ay, bx, by])


def cmd_line_off():
    return b'CL' + bytes(4)


def cmd_reset():
    return b'CR'


def cmd_host(port=0):
    return b'CH' + struct.pack('<H', port)


def cmd_period(ms):
    if not 0 <= ms <= 3_600_000:
        raise ValueError('period is 0 (off) to 3,600,000 ms')
    return b'CP' + struct.pack('<I', ms)


class Board:
    """A socket on the report port: commands out, the board's replies and reports in."""
    def __init__(self, board=BOARD, port=PORT, bind='0.0.0.0', timeout=2.0):
        """port: the report port to listen on, or 0 for just sending commands"""
        self.board = board
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind((bind, port))
        self.s.settimeout(timeout)
        self.last_seq = {}
        self.lost = 0

    def recv(self, timeout=None):
        """the next report as a dict, or None after `timeout` s of silence"""
        if timeout is not None:
            self.s.settimeout(timeout)
        try:
            b, _ = self.s.recvfrom(4096)
        except socket.timeout:
            return None
        try:
            m = json.loads(b)
        except ValueError:
            return {'t': 'garbled', 'raw': b.hex()}
        dev, seq = m.get('dev'), m.get('seq')
        # replies to commands (ours or anyone's) carry "re" and don't advance seq
        if dev is not None and isinstance(seq, int) and 're' not in m and m.get('t') != 'error':
            last = self.last_seq.get(dev)
            if last is not None and seq > last + 1:
                self.lost += seq - last - 1
            self.last_seq[dev] = seq
        return m

    def command(self, payload, tries=3):
        """send a command; the board's reply to it (a status tagged "re", or an error). Anything
        else that arrives meanwhile is returned too, in order, ahead of it"""
        re = payload[:2].decode('latin-1')
        seen = []
        for _ in range(tries):
            self.s.sendto(payload, self.board)
            t0 = time.time()
            while time.time() - t0 < self.s.gettimeout():
                m = self.recv()
                if m is None:
                    break
                if m.get('t') == 'error' or (m.get('t') == 'status' and m.get('re') == re):
                    return m, seen
                seen.append(m)
        raise TimeoutError(f'no reply from {self.board[0]}:{self.board[1]}')

    def close(self):
        self.s.close()


# ---- MQTT -------------------------------------------------------------------------------------
HA_SENSORS = [   # key in state/status, name, unit, device class, state class
    ('occ', 'Occupancy', 'people', None, 'measurement'),
    ('in', 'People in', 'people', None, 'total_increasing'),
    ('out', 'People out', 'people', None, 'total_increasing'),
    ('people', 'People in view', 'people', None, 'measurement'),
    ('up', 'Uptime', 's', 'duration', 'measurement'),
]


def mqtt_messages(m, prefix='jfcam'):
    """one report -> [(topic, payload, retain)]"""
    dev = m.get('dev', 'unknown')
    base = f'{prefix}/{dev}'
    t = m.get('t')
    out = []
    if t == 'cross':
        out.append((f'{base}/event', json.dumps(m), False))
    elif t == 'status':
        out.append((f'{base}/status', json.dumps(m), False))
    elif t == 'error':
        out.append((f'{base}/error', json.dumps(m), False))
    if t in ('cross', 'status'):
        state = {k: m[k] for k in ('in', 'out', 'occ', 'people', 'up') if k in m}
        out.append((f'{base}/state', json.dumps(state), True))
    return out


def ha_discovery(dev, prefix='jfcam'):
    """Home Assistant MQTT discovery configs for one board -> [(topic, payload, retain)]"""
    out = []
    for key, name, unit, dclass, sclass in HA_SENSORS:
        cfg = {
            'name': name,
            'unique_id': f'{dev}_{key}',
            'state_topic': f'{prefix}/{dev}/state',
            'value_template': '{{ value_json.%s }}' % key,
            'unit_of_measurement': unit,
            'state_class': sclass,
            'device': {'identifiers': [dev], 'name': f'People counter {dev}', 'model': 'JFPU smart camera'},
        }
        if dclass:
            cfg['device_class'] = dclass
        out.append((f'homeassistant/sensor/{dev}_{key}/config', json.dumps(cfg), True))
    return out


class Bridge:
    """publishes reports through any client with paho's publish(topic, payload, retain=...)"""
    def __init__(self, client, prefix='jfcam', ha=False):
        self.c, self.prefix, self.ha, self.announced = client, prefix, ha, set()
        self.state = {}

    def handle(self, m):
        dev = m.get('dev')
        if self.ha and dev and dev not in self.announced:
            for topic, payload, retain in ha_discovery(dev, self.prefix):
                self.c.publish(topic, payload, retain=retain)
            self.announced.add(dev)
        for topic, payload, retain in mqtt_messages(m, self.prefix):
            if topic.endswith('/state'):          # a crossing carries no "people" or "up": keep the last
                st = self.state.setdefault(dev, {})
                st.update(json.loads(payload))
                payload = json.dumps(st)
            self.c.publish(topic, payload, retain=retain)


def mqtt_client(host, port, user=None, password=None):
    try:
        import paho.mqtt.client as mqtt
    except ImportError:
        sys.exit('--mqtt needs paho-mqtt: pip install paho-mqtt')
    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    except AttributeError:                       # paho-mqtt 1.x
        c = mqtt.Client()
    if user:
        c.username_pw_set(user, password)
    c.connect(host, port)
    c.loop_start()
    return c


# ---- the commands -----------------------------------------------------------------------------
def describe(m):
    t = m.get('t')
    if t == 'cross':
        return f"{m['dev']}  #{m['seq']}  person {m['id']} went {m['dir'].upper():3}  in {m['in']}  out {m['out']}  inside {m['occ']}"
    if t == 'status':
        line = m.get('line', [0, 0, 0, 0])
        ln = 'off' if line[:2] == line[2:] else '({},{})->({},{})'.format(*line)
        return (f"{m['dev']}  #{m['seq']}  status: up {m['up']} s, {m['fps_x10'] / 10:.1f} fps from {m['src']}, "
                f"{m['people']} in view, in {m['in']} out {m['out']} inside {m['occ']}, line {ln}, "
                f"self-test {'ok' if m.get('selftest') else 'FAILED'}")
    if t == 'error':
        return f"{m.get('dev')}  error {m.get('code')} ({ {1: 'unknown command', 2: 'too short'}.get(m.get('code'), '?') })"
    return json.dumps(m)


def listen(a, board):
    log = open(a.log, 'a') if a.log else None
    bridge = None
    if a.mqtt:
        bridge = Bridge(mqtt_client(a.mqtt, a.mqtt_port, a.mqtt_user, a.mqtt_password), a.prefix, a.ha)
    t_end = time.time() + a.seconds if a.seconds else None
    n = 0
    try:
        while t_end is None or time.time() < t_end:
            m = board.recv(1.0)
            if m is None:
                continue
            n += 1
            m.setdefault('rx_time', round(time.time(), 3))
            print(describe(m), flush=True)
            if log:
                log.write(json.dumps(m) + '\n')
                log.flush()
            if bridge:
                bridge.handle(m)
    except KeyboardInterrupt:
        pass
    if board.lost:
        print(f'{board.lost} reports lost (gaps in seq)')
    return n


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--board', default=BOARD[0], help='the board\'s IP (default %(default)s)')
    ap.add_argument('--board-port', type=int, default=BOARD[1])
    ap.add_argument('--port', type=int, default=PORT, help='local UDP port the reports come to')
    ap.add_argument('--timeout', type=float, default=2.0)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('listen', help='print reports (and log / publish them)')
    p.add_argument('--log', help='append every report to this JSON-lines file')
    p.add_argument('--seconds', type=float, help='stop after this long')
    p.add_argument('--mqtt', metavar='HOST', help='publish to this MQTT broker')
    p.add_argument('--mqtt-port', type=int, default=1883)
    p.add_argument('--mqtt-user')
    p.add_argument('--mqtt-password')
    p.add_argument('--prefix', default='jfcam', help='MQTT topic prefix')
    p.add_argument('--ha', action='store_true', help='publish Home Assistant discovery configs')
    sub.add_parser('status', help='ask for a status now')
    p = sub.add_parser('line', help='set the counting line: ax ay bx by, or "off"')
    p.add_argument('pts', nargs='+')
    sub.add_parser('reset', help='zero the in/out totals')
    p = sub.add_parser('period', help='status period in ms, 0 = off')
    p.add_argument('ms', type=int)
    p = sub.add_parser('here', help='make this PC the report host')
    p.add_argument('--to-port', type=int, default=0, help='report port (default: --port, 5006)')
    a = ap.parse_args(argv)

    board = Board((a.board, a.board_port), a.port if a.cmd == 'listen' else 0, timeout=a.timeout)
    try:
        if a.cmd == 'listen':
            listen(a, board)
            return 0
        if a.cmd == 'status':
            payload = cmd_status()
        elif a.cmd == 'line':
            if a.pts == ['off']:
                payload = cmd_line_off()
            elif len(a.pts) == 4:
                payload = cmd_line(*(int(v) for v in a.pts))
            else:
                ap.error('line takes ax ay bx by, or off')
        elif a.cmd == 'reset':
            payload = cmd_reset()
        elif a.cmd == 'period':
            payload = cmd_period(a.ms)
        else:
            port = a.to_port or a.port
            if not port:
                ap.error('here needs a fixed report port (--to-port or --port), not 0')
            payload = cmd_host(port)
        reply, _ = board.command(payload)
        print(describe(reply))
        return 0 if reply.get('t') == 'status' else 1
    finally:
        board.close()


if __name__ == '__main__':
    sys.exit(main())

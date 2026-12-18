#!/usr/bin/env python3
"""host/counter_listen.py without a board or a broker: a fake board on localhost that speaks
fw/people.h's command protocol, and a fake MQTT client that records what would be published.
The real firmware's side of the same commands is checked in scripts/sys_test.py detect.

    python host/test_counter_listen.py
"""
import json
import os
import socket
import struct
import subprocess
import sys
import tempfile
import threading

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import counter_listen as cl  # noqa: E402


class FakeBoard(threading.Thread):
    """answers commands like fw/people.h, from 127.0.0.1:<port>, and can push reports"""
    def __init__(self):
        super().__init__(daemon=True)
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(('127.0.0.1', 0))
        self.port = self.s.getsockname()[1]
        self.seq, self.line, self.n_in, self.n_out, self.period = 0, [0, 0, 0, 0], 3, 1, 5000
        self.got = []

    def msg(self, t, **kw):
        m = {'v': 1, 'dev': 'jfcam-5501', 't': t, 'seq': self.seq, **kw}
        self.seq += 1
        return json.dumps(m, separators=(',', ':')).encode()

    def status(self, re=None):
        st = dict(up=12, frames=100, fps_x10=144, people=1, tracks=1, **{'in': self.n_in}, out=self.n_out,
                  occ=max(self.n_in - self.n_out, 0), src='cam', line=self.line, zone=0, alarm=False, selftest=True)
        if re:                                        # a reply: tagged, and doesn't advance seq
            m = self.msg('status', re=re, **st)
            self.seq -= 1
            return m
        return self.msg('status', **st)

    def run(self):
        while True:
            try:
                b, addr = self.s.recvfrom(2048)
            except OSError:
                return
            self.got.append(b)
            if len(b) < 2 or b[:1] != b'C':
                self.s.sendto(self.msg('error', code=2 if len(b) < 2 and b[:1] == b'C' or not b else 1), addr)
                continue
            c = b[1:2]
            if c == b'L':
                self.line = list(b[2:6])
            elif c == b'R':
                self.n_in = self.n_out = 0
            elif c == b'P':
                self.period = struct.unpack('<I', b[2:6])[0]
            elif c not in (b'Q', b'H'):
                self.s.sendto(self.msg('error', code=1), addr)
                continue
            self.s.sendto(self.status(re=b[:2].decode()), addr)

    def push(self, to, b):
        self.s.sendto(b, to)


class FakeMqtt:
    def __init__(self):
        self.pub = []

    def publish(self, topic, payload, retain=False):
        self.pub.append((topic, payload, retain))


def check(cond, what):
    if not cond:
        raise AssertionError(what)
    print('  ok ', what)


def main():
    fb = FakeBoard()
    fb.start()
    board = cl.Board(('127.0.0.1', fb.port), port=0, bind='127.0.0.1', timeout=2.0)
    me = board.s.getsockname()

    # command encodings, as fw/people.h parses them
    check(cl.cmd_line(80, 0, 80, 119) == b'CL\x50\x00\x50\x77', 'CL: four bytes, ax ay bx by')
    check(cl.cmd_period(1000) == b'CP\xe8\x03\x00\x00', 'CP: u32 little-endian ms')
    check(cl.cmd_host(6000) == b'CH\x70\x17', 'CH: u16 little-endian port')
    for bad in ((160, 0, 0, 0), (0, 120, 0, 0), (-1, 0, 0, 0)):
        try:
            cl.cmd_line(*bad)
            raise AssertionError(f'cmd_line{bad} accepted')
        except ValueError:
            pass
    check(True, 'line points outside 160x120 rejected')
    try:
        cl.cmd_period(3_600_001)
        raise AssertionError('period over an hour accepted')
    except ValueError:
        check(True, 'period over an hour rejected')

    # round trips with the fake board
    st, _ = board.command(cl.cmd_line(80, 0, 80, 119))
    check(st['t'] == 'status' and st['line'] == [80, 0, 80, 119], 'line command -> status with the line')
    st, _ = board.command(cl.cmd_reset())
    check((st['in'], st['out']) == (0, 0), 'reset -> zeroed totals')
    e, _ = board.command(b'X')
    check(e['t'] == 'error' and e['code'] == 1, 'unknown command -> error 1')
    fb.push(me, fb.msg('cross', frame=5, id=2, dir='in', **{'in': 1}, out=0, occ=1))
    fb.push(me, fb.status())                          # a periodic status: not the reply
    st, seen = board.command(cl.cmd_status())
    check([m['t'] for m in seen] == ['cross', 'status'] and st.get('re') == 'CQ',
          'the reply is the status tagged "re", not a periodic one; reports before it kept in order')
    fb.seq += 3                                       # three messages that never arrive
    fb.push(me, fb.msg('cross', frame=6, id=2, dir='out', **{'in': 1}, out=1, occ=0))
    board.recv()
    check(board.lost == 3, 'gaps in seq counted as lost reports')
    print('   ', cl.describe(st))
    print('   ', cl.describe(seen[0]))

    # MQTT mapping and Home Assistant discovery
    mq = FakeMqtt()
    br = cl.Bridge(mq, ha=True)
    br.handle(json.loads(fb.status()))
    br.handle(json.loads(fb.msg('cross', frame=7, id=3, dir='in', **{'in': 1}, out=0, occ=1)))
    topics = [t for t, _, _ in mq.pub]
    disc = [t for t in topics if t.startswith('homeassistant/')]
    check(len(disc) == len(cl.HA_SENSORS) and len(set(disc)) == len(disc), 'one discovery config per sensor, once')
    check(all(r for t, _, r in mq.pub if t.startswith('homeassistant/')), 'discovery configs retained')
    cfg = json.loads(next(p for t, p, _ in mq.pub if t == 'homeassistant/sensor/jfcam-5501_occ/config'))
    check(cfg['state_topic'] == 'jfcam/jfcam-5501/state' and cfg['value_template'] == '{{ value_json.occ }}',
          'occupancy sensor reads occ from the state topic')
    check('jfcam/jfcam-5501/status' in topics and 'jfcam/jfcam-5501/event' in topics, 'status and event topics')
    states = [(json.loads(p), r) for t, p, r in mq.pub if t == 'jfcam/jfcam-5501/state']
    check(all(r for _, r in states), 'state retained')
    check(states[-1][0] == {'in': 1, 'out': 0, 'occ': 1, 'people': 1, 'up': 12},
          'a crossing updates in/out/occ and keeps people/up from the last status')
    br.handle(json.loads(fb.status()))
    check(sum(t.startswith('homeassistant/') for t, _, _ in mq.pub) == len(cl.HA_SENSORS),
          'no second discovery for the same board')

    board.close()

    # the CLI end to end: listen with a log, against reports pushed to its port
    with tempfile.TemporaryDirectory() as d:
        log = os.path.join(d, 'c.jsonl')
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(('127.0.0.1', 0))
        port = s.getsockname()[1]
        s.close()
        p = subprocess.Popen([sys.executable, os.path.join(HERE, 'counter_listen.py'), '--port', str(port),
                              'listen', '--log', log, '--seconds', '4'], stdout=subprocess.PIPE, text=True)
        import time
        time.sleep(1.5)
        fb.push(('127.0.0.1', port), fb.msg('cross', frame=8, id=4, dir='in', **{'in': 2}, out=0, occ=2))
        fb.push(('127.0.0.1', port), fb.status())
        out, _ = p.communicate(timeout=20)
        lines = [json.loads(l) for l in open(log)]
        check(p.returncode == 0 and [m['t'] for m in lines] == ['cross', 'status'], 'listen logs every report')
        check('went IN' in out and 'status:' in out, 'listen prints them readably')
        # a command through the CLI
        # a command while a listener holds the report port: it must still work, and not take the port
        lp = subprocess.Popen([sys.executable, os.path.join(HERE, 'counter_listen.py'), '--port', str(port),
                               'listen', '--seconds', '6'], stdout=subprocess.PIPE, text=True)
        time.sleep(1.5)
        r = subprocess.run([sys.executable, os.path.join(HERE, 'counter_listen.py'), '--board', '127.0.0.1',
                            '--board-port', str(fb.port), '--port', str(port), 'line', '0', '60', '159', '60'],
                           capture_output=True, text=True, timeout=20)
        check(r.returncode == 0 and fb.line == [0, 60, 159, 60] and 'line (0,60)->(159,60)' in r.stdout,
              'line command from the CLI')
        fb.push(('127.0.0.1', port), fb.msg('cross', frame=9, id=5, dir='out', **{'in': 2}, out=1, occ=1))
        out, _ = lp.communicate(timeout=20)
        check('went OUT' in out, 'a running listener still gets reports while a command runs')
    print('all passed')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""xv6 on a microSD card in the SoC model (guide 44): the SD = 1 build, its card model holding a raw
card image (os/xv6/mksdimg.py: MBR + fs.img) that outlives each simulation. A "reset" is a whole new
simulation on the same image: everything in the SoC, DDR2 included, starts over; only the card keeps
what it had programmed, exactly like pulling the board's power.

    xv6_sd_sim.py <Vsoc_top> [--port P] persist      write files, reset, read them back; faults
    xv6_sd_sim.py <Vsoc_top> [--port P] cut [--cuts phases|all|N,M,...]
                                                     power cuts in the middle of a file write

persist: boot 1 on a fresh card runs the usual shell steps (scripts/xv6_sim.py) and writes some
files; boot 2 reads them back and removes one; boot 3 runs with the card misbehaving (read CRC
errors, a write garbled on the line, a command with no answer) and the driver must retry its way
through. After each boot the card image is checked on the host (os/xv6/fsck.py) and the files read
straight off it.

cut: a dry run counts the card writes of booting and of one command, `echo <text> > f`. Then for
each chosen write N, a fresh card: boot with the card set to lose power while programming its N-th
write (+sd_cut=N; the simulation ends there), boot again, and check that xv6's log put the file
system back together: fsck clean, and f absent, empty, or holding the whole text (the shell's
create and its write are two system calls, each atomic; nothing in between). --cuts phases picks
one write in each part of the log's protocol (log blocks, the commit's two sectors, installing,
clearing the log); all takes every write.

Exit code 0 when every check passed.
"""
import argparse
import os
import shutil
import socket
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
XV6 = os.path.join(ROOT, 'os', 'xv6')
sys.path.insert(0, XV6)
sys.path.insert(0, HERE)
import fsck                     # noqa: E402
from xv6_sim import STEPS       # noqa: E402

BUILD = os.path.join(XV6, 'build', 'sd_test')
TEXT = 'the new text'


class Sim:
    """one simulation: the model's UART over TCP, its stdout collected in a thread"""

    def __init__(self, exe, port, plus, name):
        self.name = name
        self.lines = []
        self.uart = open(os.path.join(BUILD, name + '.uart.txt'), 'w')
        self.p = subprocess.Popen([exe, f'+tcp={port}', '+uart_div=16', '+cycles=0xffffffffffff'] + plus,
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        first = self.p.stdout.readline()
        if not first.startswith('UART tcp:'):
            raise RuntimeError('the model did not open its UART socket: ' + first)
        self.t = threading.Thread(target=self._out, daemon=True)
        self.t.start()
        self.s = None
        for _ in range(100):
            try:
                self.s = socket.create_connection(('127.0.0.1', port))
                break
            except OSError:
                time.sleep(0.1)
        if self.s is None:
            self.kill()
            raise RuntimeError('could not connect to the model')
        self.s.settimeout(0.5)
        self.buf = ''
        self.t0 = time.time()

    def _out(self):
        for ln in self.p.stdout:
            self.lines.append(ln.rstrip('\n'))

    def read_until(self, text, timeout=1200):
        end = time.time() + timeout
        while text not in self.buf:
            if time.time() > end or self.p.poll() is not None:
                return None
            try:
                d = self.s.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                return None
            if not d:
                return None
            d = d.decode('latin-1')
            self.uart.write(d)
            self.uart.flush()
            self.buf += d
        i = self.buf.index(text) + len(text)
        out, self.buf = self.buf[:i], self.buf[i:]
        return out

    def boot(self):
        out = self.read_until('$ ')
        if out is None:
            raise RuntimeError('%s: no shell prompt' % self.name)
        print('[%s: shell prompt after %.0f s]' % (self.name, time.time() - self.t0))
        return out

    def cmd(self, line):
        self.s.sendall((line + '\n').encode())
        out = self.read_until('$ ')
        if out is None:
            raise RuntimeError('%s: no prompt after "%s"' % (self.name, line))
        body = out[len(line) + 1:] if out.startswith(line) else out
        return body[:-2]

    def writes(self):
        return [ln for ln in self.lines if ln.startswith('sd_card: write ')]

    def wait_exit(self, timeout=1200):
        try:
            self.p.wait(timeout)
        except subprocess.TimeoutExpired:
            pass
        self.t.join(5)
        return self.p.poll() is not None

    def kill(self):
        if self.s:
            self.s.close()
        if self.p.poll() is None:
            self.p.kill()
        self.p.wait()
        self.t.join(5)
        self.uart.close()
        open(os.path.join(BUILD, self.name + '.out.txt'), 'w').write('\n'.join(self.lines) + '\n')


fails = []


def check(cond, what):
    print(('  ok    ' if cond else '  FAIL  ') + what)
    if not cond:
        fails.append(what)


def fresh_card(path):
    subprocess.run([sys.executable, os.path.join(XV6, 'mksdimg.py'), os.path.join(XV6, 'build', 'fs.img'), path],
                   check=True)


def check_image(img, what):
    errs = fsck.Fs(img).check()
    check(not errs, '%s: fsck clean%s' % (what, '' if not errs else ': ' + '; '.join(errs[:5])))
    return fsck.Fs(img)


def no_violations(sim):
    v = [ln for ln in sim.lines if 'VIOLATION' in ln]
    check(not v, '%s: the card saw no protocol violations%s' % (sim.name, '' if not v else ': ' + v[0]))


# ---------------------------------------------------------------------------------------------
def persist(a):
    img = os.path.join(BUILD, 'persist.img')
    fresh_card(img)
    plus = ['+sd_image=' + img]

    print('boot 1: a fresh card')
    s = Sim(a.sim, a.port, plus, 'boot1')
    try:
        out = s.boot()
        check('file system at sector 2048' in out, 'boot 1: xv6 found the card and its partition')
        for cmd, want in STEPS:
            body = s.cmd(cmd)
            if cmd.startswith('cat README | grep'):
                good = len(body.split()) == 3
            elif want is None:
                good = ' f ' not in body.replace('\n', ' ') + ' '
            else:
                good = want in body
            check(good, 'boot 1: "%s"' % cmd)
        s.cmd('echo persist across reset > keep')
        s.cmd('mkdir saved')
        s.cmd('echo second file > saved/b')
        check('keep' in s.cmd('ls'), 'boot 1: keep is listed')
        s.s.sendall(b'\x10')                         # ^P: the driver's counters
        st = s.read_until('cpu1 runs ')
        st = (st or '') + (s.read_until('\n') or '')
        line = [ln for ln in st.splitlines() if ln.startswith('sd: ')]
        print('  ' + (line[0] if line else 'no sd counters'))
        check(line and line[0].endswith(' 0 retries'), 'boot 1: no retries')
    finally:
        s.kill()
    no_violations(s)
    fs = check_image(img, 'after boot 1')
    check(fs.read('/keep') == b'persist across reset\n', 'after boot 1: /keep on the card, read on the host')
    check(fs.read('/saved/b') == b'second file\n', 'after boot 1: /saved/b on the card')
    check(fs.read('/console') is not None, 'after boot 1: init made /console on the card')

    print('boot 2: reset, the same card')
    s = Sim(a.sim, a.port, plus, 'boot2')
    try:
        s.boot()
        check(s.cmd('cat keep').strip() == 'persist across reset', 'boot 2: cat keep after the reset')
        check(s.cmd('cat saved/b').strip() == 'second file', 'boot 2: cat saved/b')
        s.cmd('rm keep')
        check('keep' not in s.cmd('ls'), 'boot 2: keep removed')
    finally:
        s.kill()
    no_violations(s)
    fs = check_image(img, 'after boot 2')
    check(fs.read('/keep') is None and fs.read('/saved/b') == b'second file\n', 'after boot 2: keep gone, saved/b kept')

    print('boot 3: the card misbehaves')
    s = Sim(a.sim, a.port, plus + ['+inj_noresp=1', '+inj_rd_crc=2', '+inj_wr_flip=1'], 'boot3')
    try:
        out = s.boot()
        s.cmd('echo after faults > g')
        check(s.cmd('cat g').strip() == 'after faults', 'boot 3: write and read back with faults')
        check(s.cmd('cat saved/b').strip() == 'second file', 'boot 3: old file still there')
        allout = out + open(os.path.join(BUILD, 'boot3.uart.txt')).read()
        n = allout.count('retrying')
        print('  driver retries: %d' % n)
        check(n >= 3, 'boot 3: the driver retried the failed reads and the garbled write')
    finally:
        s.kill()
    no_violations(s)
    fs = check_image(img, 'after boot 3')
    check(fs.read('/g') == b'after faults\n', 'after boot 3: /g on the card')


# ---------------------------------------------------------------------------------------------
def classify(blocks, logstart, nlog):
    """name each card write by what the log protocol is doing (sectors -> xv6 blocks)"""
    names = []
    for sec in blocks:
        b = (sec - 2048) // 2
        half = (sec - 2048) % 2
        if b == logstart:
            names.append('header.%d' % half)
        elif logstart < b <= logstart + nlog:
            names.append('log.%d' % half)
        else:
            names.append('home.%d' % half)
    return names


def cut(a):
    base = os.path.join(BUILD, 'cut_base.img')
    fresh_card(base)
    fs0 = fsck.Fs(base)

    print('dry run: count the writes')
    img = os.path.join(BUILD, 'cut_dry.img')
    shutil.copy(base, img)
    s = Sim(a.sim, a.port, ['+sd_image=' + img, '+sd_wtrace'], 'cut_dry')
    try:
        s.boot()
        time.sleep(1)
        w0 = len(s.writes())
        s.cmd('echo %s > f' % TEXT)
        time.sleep(1)
        ws = s.writes()
    finally:
        s.kill()
    secs = [int(ln.split()[-1]) for ln in ws]
    names = classify(secs, fs0.logstart, fs0.nlog)
    print('  booting wrote %d sectors; the command wrote %d:' % (w0, len(ws) - w0))
    print('  ' + ' '.join('%d:%s' % (i + 1, names[i]) for i in range(w0, len(ws))))
    check(len(ws) > w0, 'the command wrote to the card')

    cmd_w = list(range(w0 + 1, len(ws) + 1))
    if a.cuts == 'all':
        chosen = cmd_w
    elif a.cuts == 'phases':
        # one in each part of the protocol: the first log block, each half of the first commit,
        # the first block installed, the last write (clearing the log)
        nm = {n: names[n - 1] for n in cmd_w}
        heads = [n for n in cmd_w if nm[n].startswith('header')]
        chosen = sorted({cmd_w[0], heads[0], heads[1],
                         next(n for n in cmd_w if n > heads[1] and nm[n].startswith('home')),
                         cmd_w[-1]})
    else:
        chosen = [int(x) for x in a.cuts.split(',')]
    print('  cutting at writes ' + ', '.join(str(n) for n in chosen))

    outcomes = {}
    for n in chosen:
        img = os.path.join(BUILD, 'cut_%d.img' % n)
        shutil.copy(base, img)
        print('cut at write %d (%s)' % (n, names[n - 1]))
        s = Sim(a.sim, a.port, ['+sd_image=' + img, '+sd_cut=%d' % n], 'cut%d_a' % n)
        try:
            s.boot()
            s.s.sendall(('echo %s > f\n' % TEXT).encode())
            died = s.wait_exit(600)
        finally:
            s.kill()
        check(died and any('POWER CUT' in ln for ln in s.lines), 'write %d: the power went' % n)
        s = Sim(a.sim, a.port, ['+sd_image=' + img], 'cut%d_b' % n)
        try:
            out = s.boot()
            rec = [ln for ln in out.splitlines() if ln.startswith('log: recovering')]
            got = s.cmd('cat f')
        finally:
            s.kill()
        no_violations(s)
        fs = check_image(img, 'write %d' % n)
        data = fs.read('/f')
        kind = 'absent' if data is None else 'empty' if data == b'' else \
               'whole' if data == (TEXT + '\n').encode() else 'BROKEN %r' % data
        shell = 'absent' if 'cannot open' in got else 'empty' if got.strip() == '' else \
                'whole' if got.strip() == TEXT else 'BROKEN'
        check(kind in ('absent', 'empty', 'whole') and kind == shell,
              'write %d: f is %s on the card and to xv6 (%s)' % (n, kind, rec[0] if rec else 'no log replay'))
        outcomes[n] = (names[n - 1], kind, bool(rec))
    print('\nwrite  what           f after recovery   log replayed')
    for n, (nm, kind, rec) in outcomes.items():
        print('%5d  %-13s  %-17s  %s' % (n, nm, kind, 'yes' if rec else ''))
    check(any(rec for _, _, rec in outcomes.values()) or a.cuts not in ('phases', 'all'),
          'at least one cut was repaired by replaying the log')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('sim')
    ap.add_argument('test', choices=['persist', 'cut'])
    ap.add_argument('--port', type=int, default=5591)
    ap.add_argument('--cuts', default='phases')
    a = ap.parse_args()
    a.sim = os.path.abspath(a.sim)
    os.makedirs(BUILD, exist_ok=True)
    (persist if a.test == 'persist' else cut)(a)
    print('\nXV6 SD %s: %s' % (a.test.upper(), 'PASS' if not fails else 'FAIL (%d)' % len(fails)))
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()

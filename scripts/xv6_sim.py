#!/usr/bin/env python3
"""xv6 on the SoC model, end to end (guide 41): boot the kernel from the DDR2 model, wait for the
shell's prompt on the UART (over TCP), type commands at it and check what comes back.

    xv6_sim.py <Vsoc_top> <tcp port> [--log FILE] [--boot-only] [--harts 2] [plusargs...]

With --harts 2 (the two-hart SoC, guide 42) the boot must also print "hart 1 starting", and after
the steps a ^P (procdump) must show that both harts have run processes. Extra arguments that
start with + go to the model (+ddr_image=..., which kernel to boot).

Each step sends one line to the shell and waits for the next "$ " prompt; the output in between
must contain the expected text. The simulation has no other way to end, so the script stops it.
Exit code 0 when every step passed.
"""
import argparse
import socket
import subprocess
import sys
import os
import signal
import time

# (command, text that must appear in its output before the next prompt)
STEPS = [
    ('echo hello from xv6', 'hello from xv6'),
    ('ls', 'README'),
    ('cat README | grep xv6 | wc', ''),             # a three-stage pipeline (checked below)
    ('mkdir d', ''),
    ('echo some text > d/f', ''),
    ('cat d/f', 'some text'),
    ('ls d', 'f'),
    ('rm d/f', ''),
    ('ls d', None),                                  # None: 'f' must NOT be listed any more
    ('forktest', 'fork test OK'),
    ('stressfs', 'read'),
    ('usertests-not-here', 'exec usertests-not-here failed'),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('sim')
    ap.add_argument('port', type=int)
    ap.add_argument('--log', default=None)
    ap.add_argument('--boot-only', action='store_true')
    ap.add_argument('--timeout', type=float, default=1800, help='seconds of wall time in all')
    ap.add_argument('--harts', type=int, default=1)
    ap.add_argument('plusargs', nargs='*')
    a = ap.parse_args()

    log = open(a.log, 'w') if a.log else None
    readme = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'os', 'xv6', 'README')
    readme_xv6 = sum('xv6' in line for line in open(readme))
    sim = subprocess.Popen([a.sim, f'+tcp={a.port}', '+uart_div=16', '+cycles=0xffffffffffff'] + a.plusargs,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    line = sim.stdout.readline()
    if not line.startswith('UART tcp:'):
        print(line, end='')
        sys.exit('xv6: the model did not open its UART socket')

    s = None
    for _ in range(100):
        try:
            s = socket.create_connection(('127.0.0.1', a.port))
            break
        except OSError:
            time.sleep(0.1)
    if s is None:
        sim.kill()
        sys.exit('xv6: could not connect to the model')
    s.settimeout(1.0)

    deadline = time.time() + a.timeout
    buf = ''
    t0 = time.time()

    def read_until(text):
        nonlocal buf
        while text not in buf:
            if time.time() > deadline or sim.poll() is not None:
                return None
            try:
                d = s.recv(4096)
            except socket.timeout:
                continue
            if not d:
                return None
            d = d.decode('latin-1')
            sys.stdout.write(d)
            sys.stdout.flush()
            if log:
                log.write(d)
            buf += d
        i = buf.index(text) + len(text)
        out, buf = buf[:i], buf[i:]
        return out

    ok = True
    boot = read_until('$ ')
    if boot is None or 'init: starting sh' not in boot:
        print('\nxv6: FAIL, no shell prompt')
        ok = False
    elif a.harts > 1 and 'hart 1 starting' not in boot:
        print('\nxv6: FAIL, hart 1 did not start')
        ok = False
    else:
        sim.send_signal(signal.SIGUSR1)              # the model prints "[cycle N]"
        cyc = ''
        while not cyc.startswith('[cycle'):              # after the boot loader's console lines
            cyc = sim.stdout.readline().strip()
        cyc = cyc.strip('[]')
        print(f'\n[xv6: shell prompt after {time.time() - t0:.0f} s of wall time, {cyc}]')
    if ok and not a.boot_only:
        for cmd, want in STEPS:
            s.sendall((cmd + '\n').encode())
            out = read_until('$ ')
            if out is None:
                print(f'\nxv6: FAIL, no prompt after "{cmd}"')
                ok = False
                break
            body = out[len(cmd) + 1:] if out.startswith(cmd) else out
            body = body[:-2]                         # the next prompt
            if cmd.startswith('cat README | grep'):
                # wc prints lines words bytes: as many lines as the README has with "xv6" in them
                f = body.split()
                good = len(f) == 3 and f[0] == str(readme_xv6)
            elif want is None:
                good = ' f ' not in body.replace('\n', ' ') + ' '
            else:
                good = want in body
            if not good:
                print(f'\nxv6: FAIL, "{cmd}" printed {body!r}')
                ok = False
                break
    if ok and not a.boot_only and a.harts > 1:
        # ^P: procdump, which ends with one "cpuN runs M" line per hart
        s.sendall(b'\x10')
        out = read_until(f'cpu{a.harts - 1} runs ')
        out = (out or '') + (read_until('\n') or '')
        runs = {}
        for ln in out.splitlines():
            f = ln.split()
            if len(f) == 3 and f[0].startswith('cpu') and f[1] == 'runs':
                runs[f[0]] = int(f[2])
        print(f'\n[xv6: processes run per hart: {runs}]')
        if len(runs) != a.harts or min(runs.values()) == 0:
            print('\nxv6: FAIL, not every hart ran processes')
            ok = False
    s.close()
    sim.kill()
    sim.wait()
    print('\nXV6', 'PASS' if ok else 'FAIL')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()

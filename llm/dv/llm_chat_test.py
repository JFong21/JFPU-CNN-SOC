#!/usr/bin/env python3
"""The board chat program on the whole SoC (make llm-chat-test, guide 47).

  llm_chat_test.py <Vsoc_top built with PROG=llmchat> <model.hex> [port]

The model starts with DDR2 empty, as a board does after programming, and its UART on a TCP
socket. The PC side is host/llm_chat.py's own Board class (the code the real board talks to):
  1. no model: the banner says so, 'S' answers "bad", a prompt gets "#err nomodel"
  2. a short load (the image's first 4 KiB) is stored and checksummed, the model still bad;
     a length that isn't a multiple of 4 is refused
  3. the whole 897 KiB image over the UART: "#load <its checksum> ok"
  4. a story of 200 characters from "ROMEO:\\n" (seed 7): 6 prompt positions + 200, so the
     context slides twice (at position 129, then every 65); character for character the PC
     reference's (llm_ref ... story)
  5. a long one stopped after a few characters by a byte from the PC: "stopped", and the
     characters before the stop are the reference's start
  6. greedy, software only (the core's nn.mac): the reference's greedy text
Prints the characters per second each run means at 100 MHz.
"""
import os
import socket
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, 'host'))
import llm_chat  # noqa: E402


class Sock:
    """A TCP socket with pyserial's read/write/timeout, so llm_chat.Board drives it unchanged."""

    def __init__(self, port):
        for _ in range(200):
            try:
                self.s = socket.create_connection(('127.0.0.1', port))
                break
            except OSError:
                time.sleep(0.1)
        else:
            raise RuntimeError('the model never opened its UART socket')
        self.timeout = 1.0
        self.buf = b''

    def write(self, b):
        self.s.sendall(b)

    def read(self, n=1):
        if not self.buf:
            self.s.settimeout(self.timeout)
            try:
                self.buf = self.s.recv(65536)
            except socket.timeout:
                return b''
            if not self.buf:
                raise RuntimeError('the model closed its UART')
        out, self.buf = self.buf[:n], self.buf[n:]
        return out


def ref_story(hexf, n, greedy, seed, prompt):
    exe = os.path.join(REPO, 'build', 'llm_ref')
    os.makedirs(os.path.dirname(exe), exist_ok=True)
    subprocess.run(['cc', '-O2', '-Wall', '-I' + os.path.join(REPO, 'fw'),
                    os.path.join(REPO, 'llm', 'model', 'llm_ref.c'), '-o', exe], check=True)
    out = subprocess.run([exe, hexf, str(n), str(int(greedy)), str(seed), prompt, 'story'],
                         check=True, capture_output=True, text=True).stdout
    assert out.startswith(prompt) and out.endswith('\n')
    return out[len(prompt):-1]


def cps(st):
    return st['chars'] * 100e6 / st['cycles']


def main():
    sim, hexf = sys.argv[1], sys.argv[2]
    port = int(sys.argv[3]) if len(sys.argv) > 3 else 5556
    log = open(os.path.join(os.path.dirname(sim), 'llm_chat_test.log'), 'w')
    p = subprocess.Popen([sim, '+tcp=%d' % port, '+cycles=4000000000'], stdout=log, stderr=subprocess.STDOUT)
    fails = []

    def check(cond, what):
        print(('ok   ' if cond else 'FAIL ') + what, flush=True)
        if not cond:
            fails.append(what)

    try:
        b = llm_chat.Board(Sock(port), out=sys.stdout)
        b.port.timeout = 1.0
        banner = b.line('llmchat:', timeout=600)
        check('no model' in banner, 'banner says there is no model: ' + banner)
        s, ok = b.sum()
        check(not ok, 'S: checksum %08x, bad' % s)
        try:
            b.generate('ROMEO:\n', 10, 1)
            check(False, 'a prompt without a model is refused')
        except RuntimeError as e:
            check('nomodel' in str(e), 'a prompt without a model is refused (%s)' % e)

        data = llm_chat.image_bytes(hexf)
        b.port.write(b'L' + (6).to_bytes(4, 'little'))
        check(b.line('#err', timeout=60) == '#err len', 'a load of 6 bytes is refused')
        try:
            ok = b.load(data[:4096], progress=False, timeout=300)
            check(not ok, 'a 4 KiB load: its checksum matches, the model still bad')
        except RuntimeError as e:
            check(False, 'a 4 KiB load: %s' % e)

        t0 = time.time()
        ok = b.load(data, progress=False, timeout=1800)
        check(ok, 'the whole image (%d bytes) over the UART: model ok (%.0f s wall)' % (len(data), time.time() - t0))
        check(b.sum()[1], 'S after the load: ok')

        prompt, n, seed = 'ROMEO:\n', 200, 7
        exp = ref_story(hexf, n, 0, seed, prompt)
        got, st = b.generate(prompt, n, seed)
        check(got == exp, 'a %d-character story, the context sliding twice: the reference\'s text' % n)
        if got != exp:
            print('board:\n' + got + '\nreference:\n' + exp)
        check(st['chars'] == n and st['slides'] == 2 and not st['stopped'],
              'stats: %s (%.0f chars/s at 100 MHz)' % (st, cps(st)))

        exp = ref_story(hexf, 600, 0, 99, 'JULIET:\n')
        got_chars = []
        got, st = b.generate('JULIET:\n', 600, 99, emit=got_chars.append, stop=lambda: len(got_chars) >= 5)
        check(st['stopped'] and 5 <= st['chars'] < 40 and got == exp[:len(got)],
              'stopped from the PC after %d characters, the reference\'s start' % st['chars'])

        exp = ref_story(hexf, 8, 1, 1, 'KING:\n')
        got, st = b.generate('KING:\n', 8, 1, greedy=True, soft=True)
        check(got == exp, 'greedy, software only: %r, the reference\'s (%.0f chars/s)' % (got, cps(st)))
    finally:
        p.kill()
        p.wait()
        log.close()
    if fails:
        sys.exit('llm-chat-test: %d FAILED' % len(fails))
    print('llm-chat-test: PASS')


if __name__ == '__main__':
    main()

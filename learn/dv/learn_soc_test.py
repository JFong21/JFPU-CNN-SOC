#!/usr/bin/env python3
"""The learning build on the whole SoC (make learn-test, guide 50).

  learn_soc_test.py <Vsoc_top built with PROG=learn> [port]

The model runs fw/learn.c's self-test first (SW15: the engine's scores are the accelerator's
exactly, engine training == the reference == the CPU's), then its UART loop (SW14) on a TCP
socket, driven by host/learn_digits.py's own LearnBoard (the code a real board talks to):
  1. one QMNIST writer (learn/dv/data/writer.npz, a person MNIST never saw): their digits and the
     100 ROM test images classified before learning; every score equal to the reference's
  2. 2 digits of each class taught ('T'): the board's prediction before each one == reference
  3. 'L': the engine trains 10 epochs over the 30 rehearsal digits + the 20 taught; cycles, right
     and the layer checksum == reference; 'W' dumps every weight and bias: == reference
  4. the writer's other digits and the ROM images again: scores == reference; accuracy before and
     after printed (the writer's should go up, the ROM images' shouldn't fall much)
  5. keeping what it learned (guide 51): 'X', then 'U' puts the dumped layer back (the same
     weights and scores), a 'U' with a wrong checksum changes nothing (E1), and a profile file
     (layer + the 20 digits) saved and restored through LearnBoard.restore
  6. 'X' forgets: the shipped scores again; the same 20 taught; 'L' on the CPU alone: the same
     layer bit for bit, and the cycles of both (the speed comparison)
  7. errors: label 10 (E6), 'L' with nothing taught (E7), a bad checksum (E1), a 'T' cut short
     (E2), a 'T' one byte short followed by more commands (E1, the rest thrown away, not run);
     the 34th and 35th digits replace the oldest (slots 30, 31; still 33 kept)
"""
import os
import socket
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(REPO, 'host'))
sys.path.insert(0, os.path.join(ROOT, 'model'))
sys.path.insert(0, os.path.join(ROOT, 'ml'))
import tempfile  # noqa: E402
from learn_digits import LearnBoard, layer_bytes, save_profile, load_profile  # noqa: E402
import odl_ref as R  # noqa: E402
import data  # noqa: E402
import learn_export as export  # noqa: E402


class Sock:
    """A TCP socket with pyserial's read/write/timeout/reset_input_buffer, for LearnBoard."""

    def __init__(self, port):
        for _ in range(300):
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
        out = b''
        t_end = time.time() + (self.timeout or 1e9)
        while len(out) < n:
            if not self.buf:
                self.s.settimeout(max(0.01, t_end - time.time()))
                try:
                    self.buf = self.s.recv(65536)
                except socket.timeout:
                    return out
                if not self.buf:
                    raise RuntimeError('the model closed its UART')
            take = min(n - len(out), len(self.buf))
            out, self.buf = out + self.buf[:take], self.buf[take:]
        return out

    def reset_input_buffer(self):
        pass


def board_on(port):
    b = LearnBoard.__new__(LearnBoard)
    b.s = Sock(port)
    b.s.timeout = 60.0            # simulation runs ~1/100 of real time
    return b


def rom_images():
    q, _ = export.rom_images()
    return (q.astype(np.uint8) << 1)[:100], [int(l, 16) for l in open(os.path.join(REPO, 'mem', 'labels.hex')) if l.strip()]


def main():
    sim = sys.argv[1]
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 5557
    d = np.load(os.path.join(HERE, 'data', 'writer.npz'))
    wimg, wlab, writer = d['img'], d['lab'].astype(int), int(d['writer'])
    rimg, rlab = rom_images()
    h = export.hyper()
    W, B = R.init_from_int8(*export.shipped_layer())
    W0, B0 = W.copy(), B.copy()
    # the rehearsal digits are ROM images 100..129 of mem/learn/images.hex
    vals = [int(l, 16) for l in open(os.path.join(REPO, 'mem', 'learn', 'images.hex')) if l.strip()]
    lrom = np.frombuffer(b''.join(v.to_bytes(4, 'little') for v in vals), np.uint8).reshape(-1, 28, 28)
    RX = data.feats(lrom[100:130].astype(np.uint8) << 1)
    RY = np.array([int(v) for v in export.header_replay_labels()])
    WX = data.feats(wimg)
    MX = data.feats(rimg)

    rng = np.random.default_rng(1)
    per = [rng.permutation(np.where(wlab == c)[0])[:2] for c in range(10)]
    shots = np.array([per[c][j] for j in range(2) for c in range(10)])
    rest = np.setdiff1d(np.arange(len(wlab)), shots)

    log = open(os.path.join(os.path.dirname(sim), 'learn_test.log'), 'w')
    proc = subprocess.Popen([sim, '+sw=0xC000', '+tcp=%d' % port, '+cycles=4000000000'],
                            stdout=log, stderr=subprocess.STDOUT)
    fails = 0

    def check(what, ok):
        nonlocal fails
        print(('  ok    ' if ok else '  FAIL  ') + what, flush=True)
        fails += 0 if ok else 1

    try:
        b = board_on(port)
        check('ping: learning build', b.ping() == 'ODL1')

        def accuracy(imgs, X, labels, Wr, Br):
            right = bad = 0
            for im, x, y in zip(imgs, X, labels):
                pred, sc, _, _ = b.classify(im)
                acc, ref = R.forward(Wr, Br, x)
                bad += [int(v) for v in ref] != sc or pred != int(np.argmax(acc))
                right += pred == y
            return right, bad

        w0, bad = accuracy(wimg[rest], WX[rest], wlab[rest], W, B)
        check('writer %d before: %d/%d right, scores == reference' % (writer, w0, len(rest)), bad == 0)
        m0, bad = accuracy(rimg, MX, rlab, W, B)
        check('ROM test images before: %d/100 right, scores == reference' % m0, bad == 0)

        bad = 0
        for n, i in enumerate(shots):
            slot, pred, taught = b.teach(wimg[i], int(wlab[i]))
            acc, _ = R.forward(W, B, WX[i])
            bad += (slot, pred, taught) != (30 + n, int(np.argmax(acc)), n + 1)
        check('20 digits taught, slots and predictions == reference', bad == 0)

        X = np.concatenate([RX, WX[shots]])
        Y = np.concatenate([RY, wlab[shots]])
        right = R.train(W, B, X, Y, h, export.EPOCHS)
        st = b.learn()
        check('learned on the engine: %d steps, %d cycles, right %d' % (st['steps'], st['cycles'], st['right']),
              st['steps'] == 50 * export.EPOCHS and st['right'] == right[-1]
              and st['cksum'] == export.layer_cksum(W, B))
        Wb, Bb = b.weights()
        check('every weight and bias == reference', (Wb == W).all() and (Bb == B).all())

        w1, bad = accuracy(wimg[rest], WX[rest], wlab[rest], W, B)
        check('writer %d after: %d/%d right, scores == reference' % (writer, w1, len(rest)), bad == 0)
        m1, bad = accuracy(rimg, MX, rlab, W, B)
        check('ROM test images after: %d/100 right, scores == reference' % m1, bad == 0)

        # keeping it: dump, forget, put back
        b.forget()
        ck = b.upload(Wb, Bb)
        Wu, Bu = b.weights()
        _, bad = accuracy(rimg[:10], MX[:10], rlab[:10], W, B)
        check('upload: the layer back (%08x), weights and scores == reference' % ck,
              (Wu == W).all() and (Bu == B).all() and bad == 0 and ck == st['cksum'])
        pay = bytearray(layer_bytes(W0, B0))
        pay[-1] ^= 1
        b.s.write(b'U' + bytes(pay))
        r = b.s.read(2)
        Wu, Bu = b.weights()
        check('upload with a wrong checksum refused (%r), layer unchanged' % r,
              r == b'E\x01' and (Wu == W).all() and (Bu == B).all())
        prof = os.path.join(tempfile.mkdtemp(), 'mine.npz')
        save_profile(prof, Wb, Bb, wimg[shots], wlab[shots])
        Wp, Bp, ip, lp = load_profile(prof)
        b.forget()
        kept = b.restore(Wp, Bp, ip, lp)
        Wu, Bu = b.weights()
        _, bad = accuracy(rimg[10:15], MX[10:15], rlab[10:15], W, B)
        check('profile saved and restored: %d digits kept, layer and scores == reference' % kept,
              kept == 20 and (Wu == W).all() and (Bu == B).all() and bad == 0)

        b.forget()
        _, bad = accuracy(rimg[:5], MX[:5], rlab[:5], W0, B0)
        check('forget: the shipped scores again', bad == 0)
        for i in shots:
            b.teach(wimg[i], int(wlab[i]))
        sc = b.learn(cpu=True)
        check('learned on the CPU alone: %d cycles, the same layer' % sc['cycles'],
              sc['cksum'] == st['cksum'] and sc['right'] == st['right'] and sc['steps'] == st['steps'])

        # errors
        try:
            b.teach(wimg[0], 10)
            check('label 10 refused', False)
        except RuntimeError as e:
            check('label 10 refused (%s)' % e, 'error 6' in str(e))
        b.forget()
        try:
            b.learn()
            check('learn with nothing taught refused', False)
        except RuntimeError as e:
            check('learn with nothing taught refused (%s)' % e, 'error 7' in str(e))
        px = wimg[0].reshape(-1)
        b.s.write(b'T\x03' + px.tobytes() + bytes([(int(px.sum()) + 1) & 0xFF]))
        check('bad checksum refused', b.s.read(2) == b'E\x01')
        b.s.write(b'T\x03' + px[:100].tobytes())             # then the line goes quiet
        r = b.s.read(2)
        check('a digit cut short: timeout (%r), then the board answers' % r, r == b'E\x02' and b.ping() == 'ODL1')
        # one pixel lost: the checksum byte is read as the last pixel and 'X' as the checksum; the
        # 'X' after it must be thrown away, not run (it would forget, and answer 'x')
        b.teach(wimg[0], int(wlab[0]))
        sent = px[:-1].tobytes() + bytes([int(px.sum()) & 0xFF])
        assert (sum(sent) & 0xFF) != ord('X')
        b.s.write(b'T\x03' + sent + b'XX')
        r = b.s.read(2)
        b.s.write(b'P')
        r2 = b.s.read(5)
        b.s.write(b'L\x01\x00')                                 # still something taught: not forgotten
        r3 = b.s.read(1)
        b.s.read(16)
        check('a digit one byte short: refused (%r), the bytes after it dropped (%r, %r)' % (r, r2, r3),
              r == b'E\x01' and r2 == b'pODL1' and r3 == b'l')
        b.forget()
        for n in range(33):
            b.teach(wimg[n % len(wimg)], int(wlab[n % len(wimg)]))
        r34 = b.teach(wimg[0], int(wlab[0]))
        r35 = b.teach(wimg[1], int(wlab[1]))
        check('34th and 35th digits replace the oldest: %r %r' % (r34, r35),
              (r34[0], r34[2], r35[0], r35[2]) == (30, 33, 31, 33))
        b.s.write(b'Z')
        b.s.read(1)
        proc.wait(timeout=600)
    finally:
        if proc.poll() is None:
            proc.kill()
        log.close()
    out = open(os.path.join(os.path.dirname(sim), 'learn_test.log')).read()
    check('self-test passed', 'self-test passed' in out)
    print()
    print('writer %d: %d/%d -> %d/%d right (%.1f%% -> %.1f%%); ROM test images %d -> %d of 100' % (
        writer, w0, len(rest), w1, len(rest), 100 * w0 / len(rest), 100 * w1 / len(rest), m0, m1))
    print('training %d steps: engine %d cycles (%d a step), CPU alone %d cycles (%d a step): %.0fx' % (
        st['steps'], st['cycles'], st['cycles'] // st['steps'], sc['cycles'], sc['cycles'] // sc['steps'],
        sc['cycles'] / st['cycles']))
    print('LEARN TEST %s' % ('PASS' if fails == 0 else 'FAIL (%d)' % fails))
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()

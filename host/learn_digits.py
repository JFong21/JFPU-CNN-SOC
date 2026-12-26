#!/usr/bin/env python3
"""Teach the learning build (fw/learn.c, guide 50) someone's handwriting over the UART.

  python host/learn_digits.py --port COM5 ping
  python host/learn_digits.py --port COM5 writer 42564       # one QMNIST writer, before and after
  python host/learn_digits.py --port COM5 writer 42564 --cpu # the same, trained by the CPU alone
  python host/learn_digits.py --port COM5 forget             # back to the shipped weights
  python host/draw_digit.py                                  # draw your own: keys 0-9 teach, L learns

'writer' plays one of QMNIST's writers (people MNIST never saw; learn/ml/get_data.sh fetches the
data): it shows the board 2 digits of each class with their labels ('T'), asks it to learn ('L':
the engine trains on them plus the 30 rehearsal digits in its ROM), and classifies the writer's
other digits before and after, so you see the board adapt to that one person.

Protocol (fw/learn.c): 'T' label + 784 pixels + sum8 -> 't' slot pred taught;
'L' epochs flags -> 'l' cycles right steps checksum; 'W' -> 'w' weights + biases; 'X' -> 'x'.
'P', 'I' and 'Z' are fw/infer.c's (host/cnn_host.py's Board). Needs pyserial and numpy.
"""
import argparse
import os
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from cnn_host import Board, CLK_HZ  # noqa: E402

ERRORS = {1: 'bad checksum', 2: 'timeout mid-image', 3: 'receive overrun', 4: 'unknown command',
          5: 'no free slot (33 digits taught: train, or forget)', 6: 'label must be 0..9',
          7: 'nothing to train on: teach some digits first'}


class LearnBoard(Board):
    """The board running fw/learn.c. Works over a serial port or socket://host:port (the model)."""

    def _reply(self, tag, n):
        t = self.read(1)
        if t == b'E':
            code = self.read(1)[0]
            raise RuntimeError(f'board error {code}: {ERRORS.get(code, "?")}')
        if t != tag:
            raise RuntimeError(f'unexpected reply {t!r}, wanted {tag!r}')
        return self.read(n)

    def teach(self, pixels, label):
        """One labelled digit (784 uint8, raw 0..255). Returns (slot, prediction before learning it,
        digits taught so far)."""
        px = np.asarray(pixels, dtype=np.uint8).reshape(-1)
        assert px.size == 784
        self.s.write(b'T' + bytes([label]) + px.tobytes() + bytes([int(px.sum()) & 0xFF]))
        return tuple(self._reply(b't', 3))

    def learn(self, epochs=0, cpu=False, rehearse=True):
        """Train on what was taught (and the rehearsal digits). epochs 0: the firmware's default.
        Returns dict(cycles, right, steps, cksum)."""
        old = self.s.timeout
        self.s.timeout = max(old or 1, 120)        # the CPU alone takes a few seconds on a board
        try:
            self.s.write(b'L' + bytes([epochs, (1 if cpu else 0) | (0 if rehearse else 2)]))
            c, r, n, k = struct.unpack('<4I', self._reply(b'l', 16))
        finally:
            self.s.timeout = old
        return dict(cycles=c, right=r, steps=n, cksum=k)

    def weights(self):
        """The engine's layer: W [10][400] int16, B [10] int32."""
        self.s.write(b'W')
        b = self._reply(b'w', 8040)
        W = np.frombuffer(b[:8000], dtype='<i2').reshape(10, 400).astype(np.int64)
        B = np.frombuffer(b[8000:], dtype='<i4').astype(np.int64)
        return W, B

    def forget(self):
        self.s.write(b'X')
        self._reply(b'x', 0)


def cmd_writer(board, a):
    sys.path.insert(0, os.path.join(ROOT, 'learn', 'ml'))
    import data
    img, lab, wid = data.qmnist_writers()
    idx = np.where(wid == a.writer)[0]
    if len(idx) == 0:
        raise SystemExit(f'no writer {a.writer} (ids look like 42564: NIST series x 10000 + writer)')
    rng = np.random.default_rng(a.seed)
    per = [rng.permutation(idx[lab[idx] == c])[:a.k] for c in range(10)]
    shots = [per[c][j] for j in range(a.k) for c in range(10) if j < len(per[c])]
    rest = np.setdiff1d(idx, shots)
    board.forget()
    before = sum(board.classify(img[i])[0] == lab[i] for i in rest)
    print(f'writer {a.writer}: {len(idx)} digits; before learning {before}/{len(rest)} of the rest right')
    for i in shots:
        _, pred, n = board.teach(img[i], int(lab[i]))
        print(f'  taught a {lab[i]} (the board read it as {pred})')
    st = board.learn(a.epochs, cpu=a.cpu, rehearse=not a.no_rehearse)
    print(f'learned: {st["steps"]} training steps in {st["cycles"]} cycles '
          f'({st["cycles"] / CLK_HZ * 1e3:.1f} ms at 100 MHz, {"CPU" if a.cpu else "engine"})')
    after = sum(board.classify(img[i])[0] == lab[i] for i in rest)
    print(f'after learning {after}/{len(rest)} right')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', required=True, help='serial port, or socket://127.0.0.1:PORT for the model')
    ap.add_argument('--baud', type=int, default=1_000_000)
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('ping')
    sub.add_parser('forget')
    w = sub.add_parser('writer')
    w.add_argument('writer', type=int)
    w.add_argument('-k', type=int, default=2, help='digits of each class to teach (default 2)')
    w.add_argument('--epochs', type=int, default=0, help='0: the firmware default')
    w.add_argument('--cpu', action='store_true', help='train on the CPU alone (same result, slower)')
    w.add_argument('--no-rehearse', action='store_true')
    w.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()
    board = LearnBoard(a.port, a.baud, 2.0)
    kind = board.ping()
    if kind != 'ODL1':
        raise SystemExit(f'the board runs {kind}, not the learning build (fw/learn.c)')
    if a.cmd == 'ping':
        print('learning build (ODL1) answering')
    elif a.cmd == 'forget':
        board.forget()
        print('back to the shipped weights')
    else:
        cmd_writer(board, a)


if __name__ == '__main__':
    main()

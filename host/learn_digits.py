#!/usr/bin/env python3
"""Teach the learning build (fw/learn.c, guide 50) someone's handwriting over the UART.

  python host/learn_digits.py --port COM5 ping
  python host/learn_digits.py --port COM5 writer 42564       # one QMNIST writer, before and after
  python host/learn_digits.py --port COM5 writer 42564 --cpu # the same, trained by the CPU alone
  python host/learn_digits.py --port COM5 forget             # back to the shipped weights
  python host/learn_digits.py --port COM5 save mine.npz      # keep what the board learned
  python host/learn_digits.py --port COM5 restore mine.npz   # put it back (after a power cycle, say)
  python host/draw_digit.py                                  # draw your own: keys 0-9 teach, L learns

'writer' plays one of QMNIST's writers (people MNIST never saw; learn/ml/get_data.sh fetches the
data): it shows the board 2 digits of each class with their labels ('T'), asks it to learn ('L':
the engine trains on them plus the 30 rehearsal digits in its ROM), and classifies the writer's
other digits before and after, so you see the board adapt to that one person.

What the board learns lives in the engine's RAMs and is gone when the FPGA loses power or is
reprogrammed (the CPU reset button too: the firmware starts from the shipped weights). 'save'
reads the trained layer out ('W') into a file; 'restore' sends it back ('U'). A file saved by
host/draw_digit.py also holds the digits you taught, which 'restore' teaches the board again so
that the next 'L' still trains on them (guide 51).

Protocol (fw/learn.c): 'T' label + 784 pixels + sum8 -> 't' slot pred kept;
'L' epochs flags -> 'l' cycles right steps checksum; 'W' -> 'w' weights + biases;
'U' weights + biases + checksum -> 'u' checksum; 'X' -> 'x'.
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

ERRORS = {1: 'bad checksum', 2: 'timeout mid-command', 3: 'receive overrun', 4: 'unknown command',
          5: 'no free slot', 6: 'label must be 0..9', 7: 'nothing to train on: teach some digits first'}
MAX_KEPT = 33               # user slots: past this a new digit replaces the oldest
PROFILE_VERSION = 1


def layer_cksum(W, B):
    """fw/learn.c's layer_cksum (rotl5-xor over two int16 weights a word, then the biases)."""
    h = 0
    w = np.asarray(W, dtype=np.int64).reshape(10, 400) & 0xFFFF
    words = (w[:, 0::2] | (w[:, 1::2] << 16)).reshape(-1)
    for v in list(int(x) for x in words) + [int(b) & 0xFFFFFFFF for b in np.asarray(B).reshape(-1)]:
        h = (((h << 5) | (h >> 27)) & 0xFFFFFFFF) ^ v
    return h


def layer_bytes(W, B):
    """'U''s payload: 4000 x int16 (class-major), 10 x int32, the checksum."""
    W = np.asarray(W, dtype=np.int64).reshape(10, 400)
    B = np.asarray(B, dtype=np.int64).reshape(10)
    if W.min() < -32768 or W.max() > 32767 or B.min() < -2**31 or B.max() >= 2**31:
        raise ValueError('weights must fit int16 and biases int32')
    return (W.astype('<i2').tobytes() + B.astype('<i4').tobytes()
            + layer_cksum(W, B).to_bytes(4, 'little'))


def save_profile(path, W, B, images=(), labels=()):
    """A trained layer, and optionally the digits it was taught on (the last MAX_KEPT)."""
    img = np.asarray(images, dtype=np.uint8).reshape(-1, 28, 28)[-MAX_KEPT:]
    lab = np.asarray(labels, dtype=np.uint8).reshape(-1)[-MAX_KEPT:]
    assert len(img) == len(lab)
    W = np.asarray(W, dtype=np.int16).reshape(10, 400)
    B = np.asarray(B, dtype=np.int32).reshape(10)
    tmp = path + '.tmp.npz'                 # a crash mid-write can't leave half a profile
    np.savez(tmp, version=PROFILE_VERSION, W=W, B=B, img=img, lab=lab,
             cksum=np.uint32(layer_cksum(W, B)))
    os.replace(tmp, path)


def load_profile(path):
    """-> (W, B, images, labels); checks the version and the layer's checksum."""
    with np.load(path) as d:
        if int(d['version']) != PROFILE_VERSION:
            raise ValueError(f'{path}: profile version {int(d["version"])}, this tool reads {PROFILE_VERSION}')
        W, B = d['W'].astype(np.int64), d['B'].astype(np.int64)
        img, lab = d['img'].astype(np.uint8), d['lab'].astype(int)
        if layer_cksum(W, B) != int(d['cksum']):
            raise ValueError(f'{path}: the layer does not match its checksum (damaged file?)')
    if W.shape != (10, 400) or B.shape != (10,) or img.shape[1:] != (28, 28) or len(img) != len(lab):
        raise ValueError(f'{path}: not a learning profile')
    if len(lab) and (lab.min() < 0 or lab.max() > 9):
        raise ValueError(f'{path}: a label outside 0..9')
    return W, B, img, lab


class LearnBoard(Board):
    """The board running fw/learn.c. Works over a serial port or socket://host:port (the model)."""

    def _reply(self, tag, n):
        t = self.read(1)
        if t == b'E':
            c = self.read(1)
            code = c[0] if c else -1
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

    def upload(self, W, B):
        """Put a layer (as weights() returns it) back into the engine. Returns its checksum."""
        payload = layer_bytes(W, B)
        old = self.s.timeout
        self.s.timeout = max(old or 1, 5)          # 8 KB at 1 Mbaud: ~80 ms
        try:
            self.s.write(b'U' + payload)
            ck = int.from_bytes(self._reply(b'u', 4), 'little')
        finally:
            self.s.timeout = old
        if ck != int.from_bytes(payload[-4:], 'little'):
            raise RuntimeError(f'board stored checksum {ck:08x}, sent {payload[-4:][::-1].hex()}')
        return ck

    def forget(self):
        self.s.write(b'X')
        self._reply(b'x', 0)

    def restore(self, W, B, images=(), labels=()):
        """A saved profile back on the board: forget, the layer, then its digits taught again
        (teaching doesn't train, so the layer stays as saved). Returns the digits kept."""
        self.forget()
        self.upload(W, B)
        n = 0
        for im, y in zip(images, labels):
            n = self.teach(im, int(y))[2]
        return n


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


def cmd_save(board, a):
    W, B = board.weights()
    save_profile(a.file, W, B)
    print(f'saved the layer ({layer_cksum(W, B):08x}) to {a.file} (no digits: host/draw_digit.py '
          'saves those too)')


def cmd_restore(board, a):
    W, B, img, lab = load_profile(a.file)
    n = board.restore(W, B, img, lab)
    print(f'restored {a.file}: layer {layer_cksum(W, B):08x}, {n} taught digits back on the board')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', required=True, help='serial port, or socket://127.0.0.1:PORT for the model')
    ap.add_argument('--baud', type=int, default=1_000_000)
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('ping')
    sub.add_parser('forget')
    sub.add_parser('save').add_argument('file')
    sub.add_parser('restore').add_argument('file')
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
    elif a.cmd == 'save':
        cmd_save(board, a)
    elif a.cmd == 'restore':
        cmd_restore(board, a)
    else:
        cmd_writer(board, a)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Send images to the CNN SoC over its UART and read back the scores.

  python host/cnn_host.py --port COM5 ping
  python host/cnn_host.py --port COM5 mnist -n 10000        # every test image, checked bit-exact
  python host/cnn_host.py --port COM5 image my_digit.png    # your own image
  python host/cnn_host.py --port /dev/pts/3 mnist -n 20     # the Verilator model (make uart-sim)

The board runs fw/infer.c, which accepts images at any time (1 Mbaud 8N1). The
protocol is in fw/infer.c: 'I' + 784 uint8 pixels + sum8 -> 'R' + pred + 10 int32
scores + total cycles + 3 layer cycles. In 'mnist' mode every score is compared
with ml/intmodel.py, so a pass means the board matches the integer model exactly.

Needs pyserial and numpy; Pillow for 'image'. On Windows the port is the Nexys A7's
USB serial COM port, or the higher-numbered one if it shows up as two.
"""
import argparse
import gzip
import os
import struct
import sys
import time

import numpy as np
import serial

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'ml'))

ERRORS = {1: 'bad checksum', 2: 'timeout mid-image', 3: 'receive overrun', 4: 'unknown command'}
CLK_HZ = 100e6


class Board:
    def __init__(self, port, baud, timeout):
        self.s = serial.serial_for_url(port, baud, timeout=timeout)    # or socket://host:port (scripts/sys_test.py)
        self.s.reset_input_buffer()

    def read(self, n):
        b = self.s.read(n)
        if len(b) != n:
            raise TimeoutError(f'board sent {len(b)} of {n} bytes')
        return b

    def ping(self):
        """Returns the firmware's name: 'CNN1' (fw/infer.c) or 'ODL1' (fw/learn.c, the learning
        build, which also takes everything here; host/learn_digits.py has its extra commands)."""
        self.s.write(b'P')
        r = self.read(5)
        if r not in (b'pCNN1', b'pODL1'):
            raise RuntimeError(f'unexpected ping reply {r!r}')
        self.kind = r[1:].decode()
        return self.kind

    def classify(self, pixels):
        """pixels: 784 uint8 (raw MNIST 0..255). Returns (pred, scores[10], cycles, layer_cycles[3])."""
        px = np.asarray(pixels, dtype=np.uint8).reshape(-1)
        assert px.size == 784
        self.s.reset_input_buffer()     # a reply that arrived after an earlier timeout
        self.s.write(b'I' + px.tobytes() + bytes([int(px.sum()) & 0xFF]))
        tag = self.read(1)
        if tag == b'E':
            code = self.read(1)[0]
            raise RuntimeError(f'board error {code}: {ERRORS.get(code, "?")}')
        if tag != b'R':
            raise RuntimeError(f'unexpected reply {tag!r}')
        body = self.read(57)
        pred = body[0]
        scores = list(struct.unpack('<10i', body[1:41]))
        cycles, *layers = struct.unpack('<4I', body[41:57])
        return pred, scores, cycles, layers

    def selftest(self):
        """The board's error replies: unknown command, bad checksum, then a good image."""
        self.s.write(b'Q')
        assert self.read(2) == b'E\x04', 'unknown command not rejected'
        px = bytes(range(256)) * 3 + bytes(16)
        self.s.write(b'I' + px + bytes([(sum(px) + 1) & 0xFF]))
        assert self.read(2) == b'E\x01', 'bad checksum not rejected'
        self.ping()

    def end_sim(self):
        self.s.write(b'Z')
        self.read(1)


def load_mnist_test(data_dir):
    raw = os.path.join(data_dir, 'MNIST', 'raw')
    def idx(name):
        for p in (os.path.join(raw, name), os.path.join(raw, name + '.gz')):
            if os.path.exists(p):
                with (gzip.open if p.endswith('.gz') else open)(p, 'rb') as f:
                    return f.read()
        raise FileNotFoundError(f'{name} not in {raw}; run ml/train.py once, or pass --data')
    img = idx('t10k-images-idx3-ubyte')
    lab = idx('t10k-labels-idx1-ubyte')
    images = np.frombuffer(img, dtype=np.uint8, offset=16).reshape(-1, 28, 28)
    labels = np.frombuffer(lab, dtype=np.uint8, offset=8)
    return images, labels


def cmd_mnist(board, a):
    import intmodel as im
    params = im.load_params(os.path.join(ROOT, 'ml', 'build', 'qparams.npz'))
    images, labels = load_mnist_test(a.data)
    end = min(a.start + a.n, len(images))
    correct = mismatch = 0
    t0 = time.time()
    for i in range(a.start, end):
        pred, scores, cyc, layers = board.classify(images[i])
        want_pred, want_scores, _ = im.run(params, im.quantize_input(images[i])[None])
        ok = pred == want_pred and scores == want_scores.tolist()
        correct += pred == labels[i]
        mismatch += not ok
        if not ok or a.verbose:
            print(f'img {i}: pred {pred} label {labels[i]} {"match" if ok else "MISMATCH"} '
                  f'cycles {cyc} ({cyc / CLK_HZ * 1e3:.2f} ms at 100 MHz) layers {layers}')
            if not ok:
                print(f'   board   {scores}\n   intmodel {want_scores.tolist()}')
        if (i - a.start + 1) % 500 == 0:
            print(f'{i - a.start + 1} images, {mismatch} mismatches, {time.time() - t0:.0f} s')
    n = end - a.start
    print(f'{n} images: accuracy {correct / n:.4f}, mismatches vs intmodel {mismatch}, '
          f'{n / (time.time() - t0):.1f} images/s over the link')
    return mismatch == 0


def cmd_image(board, a):
    from PIL import Image, ImageOps
    img = Image.open(a.file).convert('L')
    if not a.no_invert and np.asarray(img).mean() > 127:
        img = ImageOps.invert(img)                  # MNIST is a light digit on black
    img = img.resize((28, 28), Image.BILINEAR)
    px = np.asarray(img, dtype=np.uint8)
    pred, scores, cyc, layers = board.classify(px)
    for row in px[::2]:
        print(''.join(' .:-=+*#%@'[v * 10 // 256] for v in row[::1]))
    print(f'prediction {pred}   scores {scores}   {cyc} cycles')
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', required=True)
    ap.add_argument('--baud', type=int, default=1_000_000)
    ap.add_argument('--timeout', type=float, default=5.0)
    ap.add_argument('--end-sim', action='store_true', help='end a simulation run afterwards')
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('ping')
    sub.add_parser('selftest', help='check the error replies')
    m = sub.add_parser('mnist')
    m.add_argument('-n', type=int, default=100)
    m.add_argument('--start', type=int, default=0)
    m.add_argument('--data', default=os.path.join(ROOT, 'ml', 'data'))
    m.add_argument('-v', '--verbose', action='store_true')
    im_ = sub.add_parser('image')
    im_.add_argument('file')
    im_.add_argument('--no-invert', action='store_true')
    a = ap.parse_args()

    board = Board(a.port, a.baud, a.timeout)
    board.ping()
    ok = True
    if a.cmd == 'ping':
        print('board answered: CNN1')
    elif a.cmd == 'selftest':
        board.selftest()
        print('selftest ok')
    elif a.cmd == 'mnist':
        ok = cmd_mnist(board, a)
    elif a.cmd == 'image':
        ok = cmd_image(board, a)
    if a.end_sim:
        board.end_sim()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()

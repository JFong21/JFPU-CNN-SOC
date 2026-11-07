#!/usr/bin/env python3
"""Checks host/draw_digit.py's preprocessing against the integer model.

  python host/test_draw_digit.py                # preprocessing only
  python host/test_draw_digit.py --port PORT    # also send them to a board or the SoC model,
                                                # each compared bit-exact with the integer model
"""
import argparse
import os
import random
import sys

import numpy as np
from PIL import Image

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'ml'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import intmodel as im
from cnn_host import Board
from draw_digit import fit_mnist, preprocess

# one plain way to draw each digit, on a 0..10 x 0..14 grid, pen lifts between strokes
DIGITS = {
    0: [[(5, 0), (2, 1), (0, 5), (0, 9), (2, 13), (5, 14), (8, 13), (10, 9), (10, 5), (8, 1), (5, 0)]],
    1: [[(5, 0), (5, 14)]],
    2: [[(0, 3), (2, 0), (7, 0), (10, 3), (9, 6), (0, 14), (10, 14)]],
    3: [[(0, 1), (8, 0), (10, 3), (8, 6), (4, 7), (8, 8), (10, 11), (8, 14), (0, 13)]],
    4: [[(7, 0), (0, 9), (10, 9)], [(7, 0), (7, 14)]],
    5: [[(9, 0), (2, 0), (1, 6), (6, 5), (10, 8), (9, 12), (5, 14), (0, 13)]],
    6: [[(8, 0), (3, 3), (0, 9), (2, 13), (6, 14), (9, 12), (9, 9), (6, 7), (2, 8), (0, 10)]],
    7: [[(0, 0), (10, 0), (4, 14)]],
    8: [[(8, 2), (5, 0), (2, 2), (2, 5), (5, 7), (8, 9), (8, 12), (5, 14), (2, 12), (2, 9), (5, 7), (8, 5), (8, 2)]],
    9: [[(9, 3), (6, 0), (2, 1), (1, 4), (3, 7), (7, 6), (9, 3), (9, 8), (7, 14)]],
}


def sampled(stroke, rng, scale, jitter):
    """A polyline as a mouse would report it: many close points, a slightly unsteady hand."""
    out = []
    for (x0, y0), (x1, y1) in zip(stroke, stroke[1:]):
        for t in np.linspace(0, 1, 12, endpoint=False):
            out.append((scale * (x0 + t * (x1 - x0)) + rng.gauss(0, jitter),
                        scale * (y0 + t * (y1 - y0)) + rng.gauss(0, jitter)))
    out.append((scale * stroke[-1][0], scale * stroke[-1][1]))
    return out


def drawn_digits(rng):
    """Each digit at a range of sizes, positions and slants on a canvas."""
    for digit, strokes in DIGITS.items():
        for scale in (6, 12, 20):
            for slant in (-0.15, 0.0, 0.15):
                dx, dy = rng.uniform(0, 40), rng.uniform(0, 40)
                yield digit, [[(x + slant * (y - 70) + dx, y + dy) for x, y in sampled(s, rng, scale, 0.5)]
                              for s in strokes]


def rom_images():
    words = [int(w, 16) for w in open(os.path.join(ROOT, 'mem', 'images.hex')).read().split()]
    raw = np.array(words, dtype=np.uint32).astype('<u4').tobytes()
    px = np.frombuffer(raw, dtype=np.uint8).reshape(100, 28, 28)
    labels = [int(w, 16) for w in open(os.path.join(ROOT, 'mem', 'labels.hex')).read().split()]
    return px * 2, labels


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port')
    ap.add_argument('--timeout', type=float, default=5.0)
    a = ap.parse_args()
    params = im.load_params(os.path.join(ROOT, 'ml', 'build', 'qparams.npz'))
    classify = lambda px: im.run(params, im.quantize_input(px)[None])

    # known answers on the geometry
    blob = Image.new('L', (100, 40))
    blob.paste(255, (10, 0, 90, 40))
    px = fit_mnist(blob)
    ys, xs = np.nonzero(px > 127)
    assert np.ptp(xs) + 1 == 20 and np.ptp(ys) + 1 == 10, 'long side should fill 20 pixels, aspect kept'
    assert abs((xs.mean() - 13.5)) <= 0.5 and abs((ys.mean() - 13.5)) <= 0.5, 'should be centred'
    assert not fit_mnist(Image.new('L', (10, 10))).any(), 'blank stays blank'
    assert preprocess([[(5, 5)]]).any(), 'a lone click is a dot'

    # real MNIST digits, blown up and thresholded into a bitmap like a drawing
    images, labels = rom_images()
    base = sum(classify(i)[0] == l for i, l in zip(images, labels))
    refit = sum(classify(fit_mnist(Image.fromarray(i).resize((280, 280), Image.BICUBIC).point(
        lambda v: 255 if v > 80 else 0)))[0] == l for i, l in zip(images, labels))
    print(f'MNIST ROM images: {base}/100 as stored, {refit}/100 through fit_mnist')
    assert refit >= base - 5, 'preprocessing loses too much on real MNIST digits'

    # synthetic mouse strokes, which is what the drawing app sends
    rng = random.Random(1)
    drawn = list(drawn_digits(rng))
    hits = {d: 0 for d in DIGITS}
    for digit, strokes in drawn:
        hits[digit] += classify(preprocess(strokes))[0] == digit
    n = len(drawn) // len(DIGITS)
    print(f'drawn strokes: {sum(hits.values())}/{len(drawn)}, per digit (of {n}) {hits}')
    assert sum(hits.values()) >= 0.85 * len(drawn), 'drawn digits classified too poorly'

    if a.port:
        board = Board(a.port, 1_000_000, a.timeout)
        board.ping()
        for digit, strokes in drawn[::3]:
            px = preprocess(strokes)
            pred, scores, _, _ = board.classify(px)
            want_pred, want_scores, _ = classify(px)
            assert pred == want_pred and scores == want_scores.tolist(), f'digit {digit}: board differs'
        print(f'{len(drawn[::3])} drawn digits over the UART: all match the integer model exactly')
    print('ok')


if __name__ == '__main__':
    main()

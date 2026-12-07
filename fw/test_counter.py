#!/usr/bin/env python3
"""fw/counter.h, compiled for the PC, against host/people_counter.py, and both against scenes
with a known answer.

1. Scenes with a known count: one person across a vertical, horizontal and diagonal line each
   way, standing on the line and jittering, a missed detection or two mid-crossing, two people
   crossing opposite ways at once, a person who turns back before the line, a gone track, a
   line moved under a standing person, the 16-bit id wrapping.
2. Random scenes (walkers with noise, dropped and false detections, people entering and
   leaving, random lines including diagonal and zero-length ones, resets): the firmware's
   tracks and crossings must equal the model's after every frame.

    python3 fw/test_counter.py [-n 3000] [--seed 1]
"""
import argparse
import os
import random
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'host'))
import people_counter as pc  # noqa: E402

HARNESS = r'''
#include <stdio.h>
#include "counter.h"
static counter_t c;
int main(void) {
    char op[4];
    counter_init(&c);
    while (scanf("%3s", op) == 1) {
        if (op[0] == 'L') {
            int a, b, d, e;
            if (scanf("%d %d %d %d", &a, &b, &d, &e) != 4) return 1;
            counter_set_line(&c, a, b, d, e);
        } else if (op[0] == 'R') {
            counter_reset_counts(&c);
        } else if (op[0] == 'I') {
            int v;
            if (scanf("%d", &v) != 1) return 1;
            c.next_id = (uint16_t)v;
        } else if (op[0] == 'F') {
            int n;
            box_t b[BOX_MAX + 4];
            if (scanf("%d", &n) != 1) return 1;
            for (int i = 0; i < n; i++) {
                int s, x0, y0, x1, y1;
                if (scanf("%d %d %d %d %d", &s, &x0, &y0, &x1, &y1) != 5) return 1;
                if (i < BOX_MAX + 4) { b[i].score = s; b[i].x0 = x0; b[i].y0 = y0; b[i].x1 = x1; b[i].y1 = y1; }
            }
            counter_update(&c, b, n);
            printf("E %u", (unsigned)c.n_ev);
            for (unsigned i = 0; i < c.n_ev; i++) printf(" %u %u", c.ev[i].id, c.ev[i].dir);
            printf(" C %u %u %u %u T", (unsigned)c.n_in, (unsigned)c.n_out, (unsigned)counter_occupancy(&c),
                   (unsigned)counter_tracks(&c));
            for (int i = 0; i < CNT_TRACKS; i++)
                printf(" %u %d %d %d %u", c.t[i].id, c.t[i].cx, c.t[i].cy, c.t[i].side, c.t[i].miss);
            printf("\n");
        }
    }
    return 0;
}
'''


def build(tmp):
    src = os.path.join(tmp, 'h.c')
    exe = os.path.join(tmp, 'h')
    with open(src, 'w') as f:
        f.write(HARNESS)
    subprocess.check_call(['gcc', '-O1', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function', '-I', HERE, src, '-o', exe])
    return exe


def box(cx, cy, w=20, h=40, score=200):
    x0, y0 = int(round(cx - w / 2)), int(round(cy - h / 2))
    c = lambda v, hi: max(0, min(hi, v))  # noqa: E731
    return (score, c(x0, 159), c(y0, 119), c(x0 + w, 159), c(y0 + h, 119))


class Pair:
    """the firmware harness and the model, fed the same ops; every frame's output compared"""
    def __init__(self):
        self.lines, self.m, self.exp = [], pc.Counter(), []

    def line(self, *a):
        self.lines.append('L %d %d %d %d' % a)
        self.m.set_line(*a)

    def reset(self):
        self.lines.append('R')
        self.m.reset_counts()

    def next_id(self, v):
        self.lines.append('I %d' % v)
        self.m.next_id = v

    def frame(self, boxes):
        boxes = list(boxes)
        self.lines.append('F %d ' % len(boxes) + ' '.join('%d %d %d %d %d' % b for b in boxes))
        ev = self.m.update(boxes)
        dirs = {'in': 1, 'out': 2}
        s = 'E %d' % len(ev) + ''.join(' %d %d' % (i, dirs[d]) for i, d in ev)
        s += ' C %d %d %d %d T' % (self.m.n_in, self.m.n_out, self.m.occupancy(), self.m.tracks())
        s += ''.join(' %d %d %d %d %d' % t for t in self.m.state())
        self.exp.append(s)
        return ev


def run_fw(exe, lines):
    r = subprocess.run([exe], input='\n'.join(lines) + '\n', capture_output=True, text=True, check=True)
    return r.stdout.splitlines()


def compare(exe, p, name):
    got = run_fw(exe, p.lines)
    assert len(got) == len(p.exp), f'{name}: {len(got)} frames from the firmware, {len(p.exp)} expected'
    for k, (g, e) in enumerate(zip(got, p.exp)):
        assert g == e, f'{name}: frame {k} differs\n  fw:    {g}\n  model: {e}'


# ---- scenes with a known answer ----------------------------------------------------------------
def walk(p, x0, y0, x1, y1, steps, **kw):
    ev = []
    for k in range(steps + 1):
        f = k / steps
        ev += p.frame([box(x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, **kw)])
    return ev


def known(exe):
    results = []

    def scene(name, fn, want_in, want_out):
        p = Pair()
        fn(p)
        compare(exe, p, name)
        got = (p.m.n_in, p.m.n_out)
        assert got == (want_in, want_out), f'{name}: counted in/out {got}, expected {(want_in, want_out)}'
        results.append(name)

    scene('left to right across a vertical line is in',
          lambda p: (p.line(80, 0, 80, 119), walk(p, 20, 60, 140, 60, 12)), 1, 0)
    scene('right to left is out',
          lambda p: (p.line(80, 0, 80, 119), walk(p, 140, 60, 20, 60, 12)), 0, 1)
    scene('bottom to top across a horizontal line is in',
          lambda p: (p.line(0, 60, 159, 60), walk(p, 80, 110, 80, 10, 10)), 1, 0)
    scene('top to bottom is out',
          lambda p: (p.line(0, 60, 159, 60), walk(p, 80, 10, 80, 110, 10)), 0, 1)
    scene('swapping A and B flips the direction',
          lambda p: (p.line(80, 119, 80, 0), walk(p, 20, 60, 140, 60, 12)), 0, 1)
    scene('diagonal line',
          lambda p: (p.line(40, 0, 120, 119), walk(p, 20, 90, 140, 30, 12)), 1, 0)
    scene('no line, no counts',
          lambda p: walk(p, 20, 60, 140, 60, 12), 0, 0)

    def jitter(p):
        p.line(80, 0, 80, 119)
        walk(p, 20, 60, 79, 60, 6)
        for k in range(30):                       # standing on the line, +-4 px (inside the band)
            p.frame([box(80 + (4 if k % 2 else -4), 60)])
        walk(p, 80, 60, 140, 60, 6)
    scene('standing on the line counts once', jitter, 1, 0)

    def jitter_wide(p):                           # wobbling right across the band: counts both ways
        p.line(80, 0, 80, 119)
        for k in range(10):
            p.frame([box(80 + (10 if k % 2 else -10), 60)])
    scene('wobbling across the band counts each crossing', jitter_wide, 5, 4)

    def dropout(p):
        p.line(80, 0, 80, 119)
        walk(p, 20, 60, 70, 60, 5)
        p.frame([]); p.frame([])                  # two missed frames right at the line
        walk(p, 92, 60, 140, 60, 4)
    scene('two missed detections mid-crossing', dropout, 1, 0)

    def lost(p):
        p.line(80, 0, 80, 119)
        walk(p, 20, 60, 70, 60, 5)
        for _ in range(pc.MISS + 1):
            p.frame([])
        walk(p, 92, 60, 140, 60, 4)               # a new track, already past the line
    scene('a track gone too long starts over', lost, 0, 0)

    def two(p):
        p.line(80, 0, 80, 119)
        for k in range(13):
            f = k / 12
            p.frame([box(20 + 120 * f, 30), box(140 - 120 * f, 90)])
    scene('two people crossing opposite ways', two, 1, 1)

    def turn_back(p):
        p.line(80, 0, 80, 119)
        walk(p, 20, 60, 76, 60, 6)
        walk(p, 76, 60, 20, 60, 6)
    scene('turning back before the line', turn_back, 0, 0)

    def moved_line(p):
        p.line(80, 0, 80, 119)
        for _ in range(3):
            p.frame([box(60, 60)])
        p.line(40, 0, 40, 119)                    # the line jumps over a standing person
        for _ in range(3):
            p.frame([box(60, 60)])
    scene('moving the line counts nobody', moved_line, 0, 0)

    def wrap(p):
        p.next_id(0xFFFF)
        p.line(80, 0, 80, 119)
        p.frame([box(20, 30), box(20, 90)])       # ids 0xFFFF, then 1 (never 0)
        assert sorted(t.id for t in p.m.t if t.id) == [1, 0xFFFF], p.m.state()
    scene('track ids wrap past 0', wrap, 0, 0)

    def too_many(p):                              # more boxes than BOX_MAX: the rest are ignored
        p.frame([box(10 + 12 * k, 60, w=8) for k in range(12)])
        assert p.m.tracks() == pc.BOX_MAX
    scene('more boxes than BOX_MAX', too_many, 0, 0)

    def reset(p):
        p.line(80, 0, 80, 119)
        walk(p, 20, 60, 140, 60, 12)
        p.reset()
        walk(p, 140, 30, 20, 30, 12)
    scene('reset clears the totals only', reset, 0, 1)

    def occupancy(p):
        p.line(80, 0, 80, 119)
        walk(p, 140, 60, 20, 60, 12)              # out before anyone came in: occupancy stays 0
        assert p.m.occupancy() == 0
        walk(p, 20, 60, 140, 60, 12)
        walk(p, 20, 60, 140, 60, 12)
        assert p.m.occupancy() == 1
    scene('occupancy never goes negative', occupancy, 2, 1)
    return results


# ---- random scenes ---------------------------------------------------------------------------
def random_scene(p, rng, frames):
    lines = [(80, 0, 80, 119), (0, 60, 159, 60), (rng.randrange(160), rng.randrange(120),
             rng.randrange(160), rng.randrange(120)), (50, 50, 50, 50), (0, 0, 159, 119)]
    p.line(*rng.choice(lines))
    people = []
    for _ in range(frames):
        if rng.random() < 0.08 and len(people) < 6:
            y = rng.uniform(10, 110)
            left = rng.random() < 0.5
            people.append([0.0 if left else 159.0, y, rng.uniform(2, 9) * (1 if left else -1),
                           rng.uniform(-2, 2), rng.randrange(8, 40), rng.randrange(16, 70)])
        boxes = []
        for q in people:
            q[0] += q[2] + rng.gauss(0, 1.5)
            q[1] += q[3] + rng.gauss(0, 1.5)
            if rng.random() < 0.15:
                continue                          # missed detection
            boxes.append(box(q[0], q[1], q[4], q[5], rng.randrange(100, 256)))
        people = [q for q in people if -20 < q[0] < 180 and -20 < q[1] < 140]
        if rng.random() < 0.1:                    # a false detection
            boxes.append(box(rng.uniform(0, 159), rng.uniform(0, 119), rng.randrange(4, 50), rng.randrange(4, 80)))
        if rng.random() < 0.02:                   # a burst at the box limit
            boxes += [box(rng.uniform(0, 159), rng.uniform(0, 119)) for _ in range(9)]
        rng.shuffle(boxes)
        p.frame(boxes)
        if rng.random() < 0.01:
            p.reset()
        if rng.random() < 0.01:
            p.line(rng.randrange(160), rng.randrange(120), rng.randrange(160), rng.randrange(120))
        if rng.random() < 0.005:
            p.next_id(rng.choice([0xFFFE, 0xFFFF, 1]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-n', type=int, default=3000, help='random scenes')
    ap.add_argument('--frames', type=int, default=120)
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        exe = build(tmp)
        names = known(exe)
        for n in names:
            print('  ok ', n)
        rng = random.Random(a.seed)
        crossings = frames = 0
        for k in range(a.n):
            p = Pair()
            random_scene(p, rng, a.frames)
            compare(exe, p, f'random scene {k} (seed {a.seed})')
            crossings += p.m.n_in + p.m.n_out
            frames += len(p.exp)
        print(f'{len(names)} known scenes; {a.n} random scenes, {frames} frames, {crossings} crossings: '
              'firmware == model on every frame')


if __name__ == '__main__':
    main()

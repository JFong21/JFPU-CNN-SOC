#!/usr/bin/env python3
"""fw/tracker.h, compiled for the PC, in a closed loop with a simulated room.

The room, in milliseconds:
  servo     rtl/snd_track.sv's servo_pwm: the pulse steps SERVO_STEP us towards the target
            every 20 ms period, clamped to 600..2400 us; 'moving' is the RTL's moving bit.
            The horn follows the pulse (a hobby servo turns ~600 deg/s, faster than the
            90 deg/s slew limit, so the limit is what we see)
  mics      every 42 ms block, the loudest beam: the true direction rounded to 5 degrees, off
            by one beam now and then. While the servo moves, the motor is the loudest thing
            around: a loud block from a random beam (the firmware must ignore those)
  camera    a frame every 67 ms (15 fps), captured over the last frame time and decoded
            ~15 ms later. A person within the field of view (50 degrees) gives a box at
            80 + (angle - pan) * 160 / 50 pixels, with jitter; missed detections, false boxes,
            and motion blur (few detections while turning)

Scenes with a known answer, then random ones:
  clap_then_center      a person claps at +40: TRACK, centred within 3 deg in 4 s
  walker                locked on at -60, they walk to -10 at 8 deg/s: kept within 6 deg
  sound_nobody          a sound from +70 with nobody there: swing, LOOK, back to LISTEN
  motor_noise_ignored   no swing is ever caused by a sound heard while the servo moves
  quiet_ignored         sounds under the threshold never move the camera
  track_ignores_sound   while tracking, a loud sound elsewhere is ignored; when the person
                        leaves, LOOK then LISTEN, and the next sound is answered
  near_sound_looks      a sound right in front: no swing, straight to LOOK
  edge_clamp            a person at +88 deg (past the servo's reach): pan stops at +81
  no_camera             no frames at all (SW1 down): each loud sound turns the head, every time
  pulse_symmetry        the pan -> pulse width mapping is symmetric, 600..2400 us at +-81 deg
  random                300 random scenes: a person somewhere who speaks three times in the
                        first 4 s, other sounds (some loud), random slew limits, detection rates,
                        false boxes and beam errors. >= 95% end centred on the person within
                        3 deg after 8 s; the invariants hold at every step

    python3 fw/test_tracker.py [-n 300] [--seed 1]
"""
import argparse
import ctypes
import math
import os
import random
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))

HARNESS = r'''
#include "tracker.h"
static track_t t;
void tk_init(void) { track_init(&t); }
int tk_sound(int beam, int loud, int moving) { return track_sound(&t, beam, loud, moving, 1); }
void tk_nocam(int moving) { track_no_camera(&t, moving); }
int tk_frame(int n, const int *xy, int moving) {
    box_t b[BOX_MAX];
    if (n > BOX_MAX) n = BOX_MAX;
    for (int i = 0; i < n; i++) {
        b[i].score = 200; b[i].x0 = (uint8_t)xy[4 * i]; b[i].y0 = (uint8_t)xy[4 * i + 1];
        b[i].x1 = (uint8_t)xy[4 * i + 2]; b[i].y1 = (uint8_t)xy[4 * i + 3];
    }
    return track_frame(&t, b, n, moving);
}
int tk_state(void) { return t.state; }
int tk_pan(void) { return t.pan; }
int tk_swings(void) { return t.swings; }
unsigned tk_pulse(int pan) { return track_pulse_us(pan); }
'''

STATES = ['LISTEN', 'SLEW', 'LOOK', 'TRACK']
BLOCK_MS = 2048 / 48828.125 * 1000
FRAME_MS = 1000 / 15
HFOV = 50.0


def build(tmp):
    src = os.path.join(tmp, 'h.c')
    so = os.path.join(tmp, 'tk.so')
    with open(src, 'w') as f:
        f.write(HARNESS)
    subprocess.check_call(['gcc', '-O1', '-shared', '-fPIC', '-Wall', '-Wextra', '-Werror',
                           '-Wno-unused-function', '-I', HERE, src, '-o', so])
    lib = ctypes.CDLL(so)
    lib.tk_frame.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_int), ctypes.c_int]
    lib.tk_pulse.restype = ctypes.c_uint
    return lib


class Room:
    """The world around the firmware. people: list of functions t_ms -> angle in degrees, or
    None while they're out of the room. sounds: (t_ms, angle, loud)."""

    def __init__(self, lib, rng, people=(), sounds=(), step=20, p_det=0.9, p_false=0.02,
                 beam_err=0.15, camera=True):
        self.lib, self.rng = lib, rng
        self.people, self.sounds = list(people), sorted(sounds)
        self.step, self.p_det, self.p_false, self.beam_err = step, p_det, p_false, beam_err
        self.camera = camera
        self.cur = 1500                     # pulse width now, us
        self.t = 0.0
        self.log = []                       # (t, state, pan, cur)
        self.motor_swings = 0               # swings caused by a block heard while moving
        self.next = [20.0, BLOCK_MS, FRAME_MS]   # servo period, sound block, frame
        self.cur_at = {}                    # pulse width after each period
        lib.tk_init()

    def tgt(self):
        return max(600, min(2400, self.lib.tk_pulse(self.lib.tk_pan())))

    def moving(self):
        return self.cur != self.tgt()

    def cam_angle(self, cur=None):
        return ((self.cur if cur is None else cur) - 1500) * 0.09

    def run(self, until_ms):
        cur_at = self.cur_at
        while min(self.next) <= until_ms:
            next_period, next_block, next_frame = self.next
            t = min(self.next)
            self.t = t
            if t == next_period:
                g = self.tgt()
                if self.cur < g:
                    self.cur = min(g, self.cur + self.step)
                elif self.cur > g:
                    self.cur = max(g, self.cur - self.step)
                self.next[0] += 20.0
                cur_at[round(t)] = self.cur
            if t == next_block:
                self.block(t)
                self.next[1] += BLOCK_MS
            if t == next_frame:
                if self.camera:
                    self.frame(t, cur_at)
                self.next[2] += FRAME_MS
            self.log.append((t, STATES[self.lib.tk_state()], self.lib.tk_pan() / 10.0, self.cur))
            self.check()

    def check(self):
        pan = self.lib.tk_pan()
        assert -810 <= pan <= 810, pan
        assert 0 <= self.lib.tk_state() <= 3

    def block(self, t):
        mv = self.moving()
        loud, ang = False, self.rng.uniform(-90, 90)
        if mv and self.rng.random() < 0.8:
            loud = True                     # the motor
        else:
            for (ts, a, l) in self.sounds:
                if t - BLOCK_MS < ts <= t:
                    ang, loud = a, l
        beam = max(0, min(36, round((ang + 90) / 5)))
        if self.rng.random() < self.beam_err:
            beam = max(0, min(36, beam + self.rng.choice((-1, 1))))
        before = self.lib.tk_swings()
        if not self.camera:
            self.lib.tk_nocam(int(mv))
        self.lib.tk_sound(beam, int(loud), int(mv))
        if mv and self.lib.tk_swings() != before:
            self.motor_swings += 1

    def frame(self, t, cur_at):
        # captured over the last frame time: the pulse at its middle, blurred if it moved
        tc = t - FRAME_MS / 2
        keys = [k for k in cur_at if k <= tc]
        c0 = cur_at[max(keys)] if keys else 1500
        keys2 = [k for k in cur_at if k <= t - FRAME_MS]
        c1 = cur_at[max(keys2)] if keys2 else 1500
        blur = c0 != c1 or c0 != self.cur
        cam = self.cam_angle(c0)
        boxes = []
        for p in self.people:
            a = p(tc)
            if a is None:
                continue
            x = 80 + (a - cam) * 160 / HFOV + self.rng.gauss(0, 1.5)
            if not 8 <= x <= 152:
                continue
            if self.rng.random() < (0.3 if blur else self.p_det):
                boxes.append(x)
        if self.rng.random() < self.p_false:
            boxes.append(self.rng.uniform(10, 150))
        xy = []
        for x in boxes[:6]:
            x0 = max(0, min(159, int(round(x - 12))))
            xy += [x0, 30, min(160, x0 + 24), 110]
        arr = (ctypes.c_int * max(1, len(xy)))(*xy)
        self.lib.tk_frame(len(boxes[:6]), arr, int(self.moving()))

    def state(self):
        return STATES[self.lib.tk_state()]

    def pan(self):
        return self.lib.tk_pan() / 10.0


def still(a):
    return lambda t: a


def test_clap_then_center(lib, rng):
    r = Room(lib, rng, people=[still(40)], sounds=[(500, 40, True)])
    r.run(4500)
    assert r.state() == 'TRACK', r.state()
    assert abs(r.cam_angle() - 40) <= 3, r.cam_angle()
    t_lock = next(t for t, s, _, _ in r.log if s == 'TRACK')
    return f'locked at {t_lock / 1000:.2f} s, camera at {r.cam_angle():.1f} deg'


def test_walker(lib, rng):
    def walk(t):
        return -60 if t < 4000 else min(-10, -60 + 8 * (t - 4000) / 1000)
    r = Room(lib, rng, people=[walk], sounds=[(300, -60, True)])
    r.run(4000)
    assert r.state() == 'TRACK'
    worst = 0
    t0 = r.t
    while r.t < 13000:
        r.run(r.t + FRAME_MS)
        assert r.state() == 'TRACK', f'lost them at {r.t:.0f} ms'
        worst = max(worst, abs(r.cam_angle() - walk(r.t)))
    assert worst <= 6, worst
    assert abs(r.cam_angle() + 10) <= 3, r.cam_angle()
    return f'worst lag {worst:.1f} deg over {(r.t - t0) / 1000:.1f} s of walking'


def test_sound_nobody(lib, rng):
    r = Room(lib, rng, sounds=[(300, 70, True)], p_false=0)
    r.run(1500)
    assert r.state() in ('SLEW', 'LOOK')
    r.run(6000)
    assert r.state() == 'LISTEN', r.state()
    assert abs(r.pan() - 70) <= 5 and r.lib.tk_swings() == 1
    seen = [s for _, s, _, _ in r.log]
    assert 'LOOK' in seen and 'SLEW' in seen
    return 'swung, looked, gave up'


def test_motor_noise_ignored(lib, rng):
    total = 0
    for k in range(20):
        r = Room(lib, rng, people=[still(rng.uniform(-70, 70))],
                 sounds=[(200 + 900 * i, rng.uniform(-80, 80), True) for i in range(8)])
        r.run(8000)
        assert r.motor_swings == 0
        total += r.lib.tk_swings()
    return f'{total} swings in 20 noisy scenes, none from the motor'


def test_quiet_ignored(lib, rng):
    r = Room(lib, rng, people=[still(-50)], sounds=[(200 + 300 * i, -50, False) for i in range(15)])
    r.run(6000)
    assert r.lib.tk_swings() == 0 and r.pan() == 0 and r.state() == 'LISTEN'
    return 'never moved'


def test_track_ignores_sound(lib, rng):
    def leaves(t):
        return 20 if t < 6000 else None
    r = Room(lib, rng, people=[leaves], sounds=[(300, 20, True), (3000, -70, True), (12000, -40, True)],
             p_false=0)
    r.run(2900)
    assert r.state() == 'TRACK'
    r.run(5900)
    assert r.state() == 'TRACK' and abs(r.cam_angle() - 20) <= 3, 'the sound at -70 moved it'
    r.run(11900)
    assert r.state() == 'LISTEN', r.state()
    r.run(15000)
    assert r.lib.tk_swings() == 2 and abs(r.pan() + 40) <= 5, (r.lib.tk_swings(), r.pan())
    return 'held on, then let go and answered the next sound'


def test_near_sound_looks(lib, rng):
    r = Room(lib, rng, people=[still(2)], sounds=[(300, 0, True)])
    r.run(3000)
    assert r.lib.tk_swings() == 0
    assert r.state() == 'TRACK' and abs(r.cam_angle() - 2) <= 3
    return 'no swing, locked on'


def test_edge_clamp(lib, rng):
    r = Room(lib, rng, people=[still(88)], sounds=[(300, 88, True)])
    r.run(5000)
    assert r.pan() == 81.0, r.pan()
    assert r.state() == 'TRACK'
    return f'pan {r.pan()} deg, pulse {r.cur} us'


def test_no_camera(lib, rng):
    """SW1 down: no frames ever arrive, so the head simply turns to each loud sound."""
    r = Room(lib, rng, camera=False, sounds=[(300, 50, True), (2500, -40, True), (4700, 20, True)])
    pans = []
    for t in (2400, 4600, 7000):
        r.run(t)
        pans.append(r.pan())
        assert not r.moving() and r.state() == 'LISTEN', (t, r.state())
    assert pans == [50.0, -40.0, 20.0], pans
    assert r.motor_swings == 0
    return f'turned to {pans}'


def test_pulse_symmetry(lib, rng):
    for d in range(0, 811):
        assert lib.tk_pulse(d) - 1500 == 1500 - lib.tk_pulse(-d), d
    assert lib.tk_pulse(810) == 2400 and lib.tk_pulse(-810) == 600
    return '+-81 deg -> 2400 / 600 us, symmetric'


def test_random(lib, rng, n):
    ok = 0
    worst = []
    for k in range(n):
        a = rng.uniform(-75, 75)
        others = [(rng.uniform(0, 1500), rng.uniform(-90, 90), rng.random() < 0.3) for _ in range(rng.randrange(4))]
        talk = [(rng.uniform(100, 4000), a, True) for _ in range(3)]     # they say something, 3 times
        r = Room(lib, rng, people=[still(a)], sounds=talk + others,
                 step=rng.choice((10, 20, 40)), p_det=rng.uniform(0.75, 0.98),
                 p_false=rng.uniform(0, 0.05), beam_err=rng.uniform(0, 0.3))
        r.run(8000)
        assert r.motor_swings == 0
        if r.state() == 'TRACK' and abs(r.cam_angle() - a) <= 3:
            ok += 1
        else:
            worst.append((round(a, 1), r.state(), round(r.cam_angle(), 1)))
    if os.environ.get('TRK_VERBOSE'):
        print(worst)
    assert ok >= 0.95 * n, f'{ok}/{n} centred; misses {worst[:8]}'
    return f'{ok}/{n} centred within 3 deg in 8 s'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-n', type=int, default=300)
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        lib = build(tmp)
        tests = [test_clap_then_center, test_walker, test_sound_nobody, test_motor_noise_ignored,
                 test_quiet_ignored, test_track_ignores_sound, test_near_sound_looks, test_edge_clamp,
                 test_no_camera, test_pulse_symmetry]
        for i, t in enumerate(tests):
            print(f'{t.__name__[5:]:22s} {t(lib, random.Random(a.seed * 100 + i))}')
        print(f'{"random":22s} {test_random(lib, random.Random(a.seed), a.n)}')
    print('tracker: all passed')


if __name__ == '__main__':
    sys.exit(main())

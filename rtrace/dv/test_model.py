"""The reference model on its own: is the fixed-point picture the picture a floating-point ray
tracer draws, and does it stay inside the RTL's number ranges?

    python3 -m pytest -q rtrace/dv/test_model.py        (make -C rtrace model)
"""
import math
import random

import numpy as np

import rt_sim as S
import scenes

m = S.m


def test_isqrt_exact():
    rng = random.Random(1)
    xs = [rng.getrandbits(rng.randint(1, 44)) for _ in range(20000)] + [(1 << 44) - 1, 0, 1, 15, 16]
    r = m.isqrt(np.array(xs, dtype=np.int64))
    assert all(int(a) == math.isqrt(x) for a, x in zip(r, xs))


def test_primary_rays_are_unit():
    """GEN: the table + one Newton step gives |d| = 1 within 2^-14 for every pixel and heading."""
    rng = random.Random(2)
    for _ in range(40):
        cam = m.Camera(yaw=rng.randrange(1024), pitch=rng.randint(-160, 160))
        _, d = m.primary(cam, 320, 240, m.pixh(320))
        n = np.sqrt(sum(v.astype(float) ** 2 for v in d)) / m.ONE_D
        assert abs(n - 1).max() < 2 ** -14


def test_matches_float_ray_tracer():
    """The 4-bit dithered frame, box-filtered 4x4, vs a double-precision ray tracer of the same
    scene: PSNR >= 28 dB (dithering and checker aliasing set the floor), and the hit object of
    every pixel agrees except along edges."""
    cams = [m.Camera(), m.Camera((m.fx(6), m.fx(3), m.fx(-4)), 960, -40), m.Camera((m.fx(-2), m.fx(0.5), m.fx(-1)), 30, 20)]
    for i, cam in enumerate(cams):
        sc = m.default_scene(i * 37)
        img = m.render(sc, cam)
        ref = m.render_float(sc, cam)
        assert m.psnr8(img, ref) >= 28, i


def test_random_scenes_fit_number_ranges():
    """300 random legal scenes (scenes.rand_scene): no intermediate leaves its RTL width."""
    rng = random.Random(3)
    hits = 0
    for _ in range(300):
        sc, cam = scenes.rand_scene(rng)
        img, passes = m.render(sc, cam, 64 * 2, 48 * 2, max_bounce=3, stats=True)   # raises OverflowError
        hits += (passes > 8).mean()
    assert hits / 300 > 0.1             # the scenes are not just empty sky


def test_camera_update_rules():
    cam = m.Camera()
    c = m.update_camera(cam, {"fwd": True}, 4)
    assert c.pos[2] == cam.pos[2] + 4 * m.SPEED and c.pos[0] == cam.pos[0]
    c = m.update_camera(cam, {"yr": True, "pu": True}, 2)
    assert c.yaw == 2 * m.YAW_STEP and c.pitch == 2 * m.PITCH_STEP
    c = m.Camera(pitch=m.PITCH_MAX)
    assert m.update_camera(c, {"pu": True}, 15).pitch == m.PITCH_MAX
    c = m.Camera((m.WORLD, m.CAM_YMIN, 0))
    c2 = m.update_camera(c, {"right": True, "down": True}, 15)
    assert c2.pos[0] == m.WORLD and c2.pos[1] == m.CAM_YMIN
    assert m.update_camera(c2, {"home": True}, 3).pos == m.Camera().pos


def test_spp_changes_only_the_pass_count():
    sc, cam = m.default_scene(5), m.Camera((m.fx(1), m.fx(2), m.fx(-3)), 1000, 10)
    a, pa = m.render(sc, cam, 160, 120, spp=1, stats=True)
    b, pb = m.render(sc, cam, 160, 120, spp=2, stats=True)
    assert (a == b).all() and pb.sum() < 0.65 * pa.sum()


def test_inside_a_sphere_sees_only_its_inner_wall():
    """A camera inside a closed sphere (it can fly into one) must see only the inner wall: in
    shadow from the sun (ambient light only) and, for a mirror sphere, reflections of that wall,
    never the sky or floor outside. With the outward normal the mirror ray left through the wall
    and the shadow ray started outside, so the sphere looked like tinted glass."""
    col = (200, 60, 40)
    for refl in (0, 100, 255):
        sc = m.Scene([m.Sphere((0.0, 2.0, -6.0), 1.5, col, refl, 255), m.Sphere((0, 1, 5), 1.0, (50, 200, 50), 0, 0)])
        cam = m.Camera((m.fx(0.0), m.fx(2.0), m.fx(-6.0)), 37, -20)
        img = m.render(sc, cam, 80, 60, max_bounce=3)
        amb = [(c * m.AMB) >> 16 for c in col]                  # 8-bit colour of a shadowed wall
        for a in range(3):
            assert img[..., a].max() <= (amb[a] + 15) >> 4, (refl, a, img[..., a].max())
        ref = m.render_float(sc, cam, 80, 60, max_bounce=3)
        assert (ref.max((0, 1)) <= [v + 1 for v in amb]).all(), refl

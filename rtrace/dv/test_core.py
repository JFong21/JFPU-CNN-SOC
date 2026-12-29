"""Ray tracer core (rt_scene + rt_core) against the reference model, pixel for pixel.

    python3 -m pytest -q rtrace/dv/test_core.py         (make -C rtrace test)

Every frame is compared bit for bit with rt_model.render(), and the number of thread steps
the RTL did with the model's pass count; every pixel must be written exactly once.
"""
import random

import numpy as np
import pytest

import rt_sim as S
import scenes

m = S.m


def _frames(exe, cases, w, h, tag):
    """cases: (scene, camera, maxb, shad, spp). Render them all in one simulation."""
    L = []
    for i, (sc, cam, maxb, shad, _) in enumerate(cases):
        L += S.scene_lines(sc, cam) + ["S 0 0 0 0 %d %d" % (maxb, int(shad)), "R f%d.txt" % i]
    d, out = S.run(exe, L, tag)
    F = [o for o in out if o[0] == "F"]
    assert len(F) == len(cases)
    res = []
    for i, (sc, cam, maxb, shad, spp) in enumerate(cases):
        ref, ps = m.render(sc, cam, w, h, max_bounce=maxb, shadows=shad, stats=True, spp=spp)
        img = S.read_frame("%s/f%d.txt" % (d, i), w, h)
        clk, passes, nwr, ndup = map(int, F[i][1:])
        bad = (img != ref).any(-1)
        assert not bad.any(), "case %d: %d pixels differ, first at %s" % (i, bad.sum(), np.argwhere(bad)[0])
        assert nwr == w * h and ndup == 0, (i, nwr, ndup)
        assert passes == ps.sum(), (i, passes, ps.sum())
        assert passes <= clk <= passes + 43 * 64, (i, clk, passes)    # idle slots only while the last pixels drain
        res.append((clk, passes))
    return res


def test_default_frame_320x240():
    """The board's own scene and start camera, full size: also the frame time (60 fps needs
    under 1.67 M clocks at 100 MHz)."""
    exe = S.core_exe(320, 240)
    cases = [(m.default_scene(0), m.Camera(), 2, True, 2),
             (m.default_scene(300), m.Camera((m.fx(3), m.fx(2.5), m.fx(-1)), 950, -30), 3, True, 2)]
    res = _frames(exe, cases, 320, 240, "default")
    print("frame clocks", res)
    assert res[0][0] < 1_666_666


@pytest.mark.parametrize("seed,spp,n", [(101, 2, 120), (102, 2, 120), (103, 1, 80)])
def test_random_scenes(seed, spp, n):
    """Random scenes inside the limits: 0..8 spheres of any size and material, floor colours,
    sun direction, camera anywhere in the world box, 0..3 bounces, shadows on/off."""
    rng = random.Random(seed)
    cases = []
    for _ in range(n):
        sc, cam = scenes.rand_scene(rng)
        cases.append((sc, cam, rng.randint(0, 3), rng.random() < 0.8, spp))
    _frames(S.core_exe(80, 60, spp), cases, 80, 60, "rand%d" % seed)


def test_edge_scenes():
    """Hand-picked corners: camera inside a sphere, no spheres, one sphere, every surface a
    perfect mirror (3 bounces, weights run out), the sun grazing the floor, a sphere sunk into
    the floor, spheres touching the camera, the camera at the world's edge looking out."""
    S_ = m.Sphere
    cases = []
    inside = [S_((0.0, 1.6, -6.0), 3.0, (200, 50, 50), 100, 255), S_((0, 1, 5), 1.0, (50, 200, 50), 0, 0)]
    cases.append((m.Scene(inside), m.Camera(), 2, True, 2))
    cases.append((m.Scene([]), m.Camera(pitch=-100), 3, True, 2))
    cases.append((m.Scene([S_((0, 1, 0), 1.0, (255, 255, 255), 0, 255)]), m.Camera(), 1, True, 2))
    mirrors = [S_((-2 + 2 * i, 1.2, 2 + (i % 2)), 1.1, (255, 255, 255), 255, 255) for i in range(8)]
    cases.append((m.Scene(mirrors, plane=((0, 0, 0), (255, 255, 255), 255)), m.Camera(), 3, True, 2))
    cases.append((m.Scene(mirrors[:3], light=m.unit((1, 0.02, 0.1))), m.Camera(), 2, True, 2))
    cases.append((m.Scene([S_((0, -2.0, 3), 3.0, (30, 30, 200), 128, 128)]), m.Camera(), 2, True, 2))
    near = [S_((0.0, 1.6, -5.2), 0.75, (255, 128, 0), 200, 255), S_((0.6, 1.6, -6.0), 0.6, (0, 128, 255), 200, 255)]
    cases.append((m.Scene(near), m.Camera(), 2, True, 2))
    edge = m.Camera((m.WORLD, m.CAM_YMAX, -m.WORLD), 896, -160)
    cases.append((m.default_scene(77), edge, 2, True, 2))
    cases.append((m.Scene(m.DEFAULT_SPHERES[:7], n=7), m.Camera(yaw=512), 2, False, 2))
    _frames(S.core_exe(80, 60), cases, 80, 60, "edge")


def test_camera_keys_and_animation():
    """Frame setup: 120 random key sets with 0..15 vsyncs each (camera position, heading and
    pitch == rt_model.update_camera, including clamps and Home), animation on; frames rendered
    on the way == the model with the animated scene."""
    rng = random.Random(7)
    w, h = 80, 60
    cam = m.Camera()
    L = S.scene_lines(m.default_scene(0), cam)
    exp, renders = [], []
    for i in range(120):
        keys = {k: rng.random() < 0.35 for k in S.KEYS}
        keys["home"] = rng.random() < 0.03
        nv, ph = rng.randint(0, 15), rng.randrange(1024)
        if i % 40 < 12:                      # long pushes reach the world's edge and pitch limits
            keys.update(fwd=True, back=False, pu=(i < 40), pd=(i >= 40), up=True, down=False, home=False)
            nv = 15
        cam = m.update_camera(cam, keys, nv)
        exp.append(cam.copy())
        L.append("S %x %d %d 1 2 1" % (S.keymask(keys), nv, ph))
        if i % 20 == 19:
            L.append("R f%d.txt" % i)
            renders.append((i, ph))
    d, out = S.run(S.core_exe(w, h), L, "keys")
    K = [o for o in out if o[0] == "K"]
    assert len(K) == len(exp)
    for i, (e, k) in enumerate(zip(exp, K)):
        assert [int(v) for v in k[1:]] == e.pos + [e.yaw, e.pitch], i
    assert any(e.pitch == m.PITCH_MAX for e in exp) and any(e.pitch == -m.PITCH_MAX for e in exp)
    for i, ph in renders:
        ref = m.render(m.default_scene(ph), exp[i], w, h)
        img = S.read_frame("%s/f%d.txt" % (d, i), w, h)
        assert (img == ref).all(), i

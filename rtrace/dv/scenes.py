"""Random scenes and cameras inside the ray tracer's limits (rt_model's docstring):
spheres of radius 0.5..15.9 m with centres within +-60 m (x, z) and -8..40 m (y), the camera
inside the world box, the sun above the horizon."""
import math
import random

import rt_sim as S

m = S.m


def rand_sphere(rng, near=None):
    if near is None:
        c = (rng.uniform(-60, 60), rng.uniform(-8, 40), rng.uniform(-60, 60))
    else:
        c = tuple(near[i] + rng.uniform(-12, 12) for i in range(3))
        c = (max(-60, min(60, c[0])), max(-8, min(40, c[1])), max(-60, min(60, c[2])))
    r = rng.choice([rng.uniform(0.51, 2.0), rng.uniform(0.51, 6.0), rng.uniform(0.51, 15.8)])
    col = tuple(rng.randrange(256) for _ in range(3))
    refl = rng.choice([0, 0, rng.randrange(1, 256), 255, rng.randrange(256)])
    spec = rng.choice([0, rng.randrange(256), 255])
    return m.Sphere(c, r, col, refl, spec)


def rand_scene(rng):
    cam = m.Camera((m.fx(rng.uniform(-60, 60)), m.fx(rng.uniform(0.25, 30)), m.fx(rng.uniform(-60, 60))),
                   rng.randrange(1024), rng.randint(-160, 160))
    camm = [v / 4096 for v in cam.pos]
    n = rng.choice([0, 1, rng.randint(1, 8), 8, 8])
    sp = [rand_sphere(rng, camm if rng.random() < 0.7 else None) for _ in range(n)]
    th = rng.uniform(0.15, 1.4)
    ph = rng.uniform(0, 2 * math.pi)
    light = m.unit((math.cos(th) * math.cos(ph), math.sin(th), math.cos(th) * math.sin(ph)))
    plane = (tuple(rng.randrange(256) for _ in range(3)), tuple(rng.randrange(256) for _ in range(3)),
             rng.choice([0, rng.randrange(256), 255]))
    sc = m.Scene(sp, plane=plane, light=light)
    return sc, cam


def legal(sc, cam, w, h, maxb, shad):
    """Does the model stay inside the RTL's number ranges for this scene (checked by chk)?"""
    try:
        m.render(sc, cam, w, h, max_bounce=maxb, shadows=shad)
        return True
    except OverflowError:
        return False

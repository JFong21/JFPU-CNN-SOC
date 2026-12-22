#!/usr/bin/env python3
"""Does fusing the thermal and colour cameras find more people, with fewer false alarms?

    python3 -m sar.fusion_eval [--trials 30] [--seed 1] [--only cool_40] [--json out.json]

Runs the drone firmware's own judgement (fw/sarcore.h, compiled for the PC) on simulated
search legs, five ways from the same camera frames:

  colour      colour boxes only (the thermal camera unplugged)
  thermal     thermal tiles only (the colour camera unplugged, or night)
  fused (old) fw/sarcore.h before ground-matched fusion (BASE_REV): a colour box is 'W' if its
              centre's thermal tile, scaled by the fields of view, has body heat; heat is
              ignored in tiles a colour box covered; 3 colour or 4 thermal sightings to alert
  fused (new) this fw/sarcore.h: matched on the map, evidence points (see its top comment)

NOTHING HERE IS FROM REAL CAMERAS. The search legs, people, animals, sun-warmed rocks and
look-alike clutter are invented by this script, and so are the thermal frames: a ground
temperature map at 5 cm, people and objects drawn on it at a temperature, averaged over each
Lepton pixel's footprint, blurred a little, noise added, then sar/lepton.tile_stats (the spec of
rtl/thermal_stats.sv). The colour camera is not simulated as pictures at all, only as a
detector that fires with some probability per frame:

  - a person: the measured per-frame recall of the drone's int8 detector on real aerial photos
    (VisDrone test-dev through the firmware's decode, ml/zoom_eval.py, docs/learn/21), looked up
    by how many pixels tall the person is: 3 px 7%, 4.3 px 15%, 6 px 28%, 8.6 px 44%, 11.6 px
    55%, 16.6 px 63%. Straight down a standing person is ~0.7 m, a lying one ~1.2 m.
  - clutter: persistent look-alikes (a rock, a heap of clothes, a stump) at CLUTTER per hectare,
    each fooling the detector on some share of the frames it is in, plus one-off false boxes.
    The rates are assumptions, chosen so ~half the colour boxes are false per frame, close to
    the 50% zoom_eval measured on VisDrone; the clutter sweep shows how much they matter.

So the results say what the firmware's logic does with these inputs; how good the inputs are
is only as right as these models. Real flights are the test that counts.

A trial: a 300 m leg flown north at ALT m and SPEED m/s, four people in the colour camera's
strip, the thermal camera's frames every 115 ms (Lepton 8.7 Hz, each frame showing the ground
LAT_TH s before it lands), the colour camera's every 250 ms at zoom 2 (each a quarter of the
view, fw/zoom.h, the firmware's default; LAT_RGB s old). A person is found when an alert lands
within 5 m of them; an alert farther than 5 m from everyone is a false alarm.
"""
import argparse
import json
import math
import os
import random
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
from sar import geo as G      # noqa: E402
from sar import lepton as L   # noqa: E402

BASE_REV = '65736ab'          # main before ground-matched fusion: the "old" fusion
LAT0, LON0 = 374219983, -1220840000
PER_M = 1.0 / G.M_PER_E7_LAT  # 1e-7 degrees of latitude per metre
COS0 = math.cos(math.radians(LAT0 / 1e7))
HFOV_RGB, HFOV_TH = 50.0, 57.0
TH_PERIOD, RGB_PERIOD = 1 / 8.7, 0.25
LEG_M = 300.0
CELL = 0.05                   # ground temperature map, metres per cell
FOUND_M = 5.0

# per-frame recall of the colour detector by person height in pixels (ml/zoom_eval.py)
RECALL_PX = [(3.0, .07), (4.3, .15), (6.0, .28), (8.6, .44), (11.6, .55), (16.6, .63)]

# conditions: air and ground temperature (C), the body band the operator sets (31012 param2:
# a few degrees above the ground), sun-warmed objects (per ha, how much warmer than the ground),
# whether the colour camera can see
CONDITIONS = {
    'night':    dict(air=8.0, ground=6.0, ground_sd=1.2, band_lo=10.0, sun_n=4, sun_dt=(0.5, 3.0), light=False),
    'cool_day': dict(air=12.0, ground=14.0, ground_sd=2.0, band_lo=18.0, sun_n=6, sun_dt=(3.0, 12.0), light=True),
    'warm_day': dict(air=26.0, ground=33.0, ground_sd=3.0, band_lo=27.0, sun_n=8, sun_dt=(5.0, 18.0), light=True),
}
# scenarios: condition, altitude, speed, clutter per hectare, and alignment errors (thermal
# camera aimed off by MISALIGN degrees along the track; frame ages)
SCENARIOS = {
    'cool_40':        dict(cond='cool_day', alt=40.0, speed=5.0, clutter=6.0),
    'cool_30':        dict(cond='cool_day', alt=30.0, speed=5.0, clutter=6.0),
    'cool_40_clutter': dict(cond='cool_day', alt=40.0, speed=5.0, clutter=15.0),
    'cool_40_fast':   dict(cond='cool_day', alt=40.0, speed=10.0, clutter=6.0, misalign=2.0),
    # the same legs with no alignment error, and with the thermal camera 5 degrees off (3.5 m)
    'cool_40_fast_aligned': dict(cond='cool_day', alt=40.0, speed=10.0, clutter=6.0, lat_th=0.0, lat_rgb=0.0),
    'cool_40_fast_5deg': dict(cond='cool_day', alt=40.0, speed=10.0, clutter=6.0, misalign=5.0),
    # ... and calibrated: one leg flown first, the boresight the firmware measured set (31014)
    'cool_40_fast_5deg_cal': dict(cond='cool_day', alt=40.0, speed=10.0, clutter=6.0, misalign=5.0,
                                  calibrate=True),
    # people the colour detector can't see but who are warm: under a light canopy or in
    # camouflage (a third of them), and dusk, when the picture is still bright enough to count
    # as day but the detector finds no one
    'cool_40_canopy': dict(cond='cool_day', alt=40.0, speed=5.0, clutter=6.0, hidden=0.3),
    'dusk_40':        dict(cond='cool_day', alt=40.0, speed=5.0, clutter=6.0, hidden=1.0),
    'night_40':       dict(cond='night', alt=40.0, speed=5.0, clutter=6.0),
    'warm_40':        dict(cond='warm_day', alt=40.0, speed=5.0, clutter=6.0),
}
DEFAULTS = dict(misalign=0.0, lat_th=0.10, lat_rgb=0.15, zoom=2, people=4, calibrate=False, hidden=0.0)
MODES = ('colour', 'thermal', 'old', 'new')

HARNESS = r'''
#include <stdio.h>
#include "sarcore.h"
#include "zoom.h"
static sar_state_t st;
static sar_cfg_t cfg;
static th_tile_t tiles[TH_TILES];
static int have_th;
static unsigned th_at;
int main(void) {
    char op[4];
    sar_init(&st);
    while (scanf("%3s", op) == 1) {
        if (op[0] == 'C') {
            int a[10];
            for (int i = 0; i < 10; i++) if (scanf("%d", &a[i]) != 1) return 1;
            cfg.rgb.pitch_cd = cfg.th.pitch_cd = 9000;
            cfg.rgb.tan_half_q14 = a[0]; cfg.th.tan_half_q14 = a[1];
            cfg.warm_min = 2; cfg.warm_max = 60; cfg.fire_min = (uint16_t)a[2];
            cfg.gate_p_mm = 10000; cfg.gate_f_mm = 20000; cfg.confirm_f = 2;
            cfg.confirm_v = 3; cfg.gate_v_mm = 30000;
#ifdef SAR_FUSION
            cfg.pts_w = a[3]; cfg.pts_p = a[4]; cfg.pts_c = a[5]; cfg.pts_t = a[6]; cfg.need_pts = a[7];
            cfg.gate_w_mm = 3000; cfg.spot_ms = 600; cfg.spot_max = 8; cfg.cool_max = 40; cfg.see_alt_mm = 50000;
            cfg.th_du2 = a[8]; cfg.th_dv2 = a[9]; cfg.gate_cal_mm = 10000;
#else
            cfg.rgb_to_th_q14 = 14071; cfg.confirm_p = 3; cfg.confirm_t = 4;
#endif
            sar_init(&st);
            have_th = 0;
            printf("ok\n");
        } else if (op[0] == 'Z') {                 // thermal frame: pose, ms, 128 words
            geo_pose_t p; unsigned stamp, now;
            if (scanf("%d %d %d %d %u %u", &p.lat, &p.lon, &p.alt_mm, &p.hdg_cd, &stamp, &now) != 6) return 1;
            uint32_t w[128];
            for (int i = 0; i < 128; i++) { unsigned v; if (scanf("%x", &v) != 1) return 1; w[i] = v; }
            th_unpack(w, tiles);
            have_th = 1; th_at = now;
            sar_th_frame(&st, &cfg, &p, tiles, stamp, now);
            printf("N\n");
        } else if (op[0] == 'V') {                 // colour frame of zoom z's tile i
            geo_pose_t p; unsigned stamp, now; int n, z, ti;
            if (scanf("%d %d %d %d %d %d %u %u %d", &z, &ti, &p.lat, &p.lon, &p.alt_mm, &p.hdg_cd, &stamp,
                      &now, &n) != 9) return 1;
            box_t b[16];
            for (int i = 0; i < n; i++) {
                int s, x0, y0, x1, y1;
                if (scanf("%d %d %d %d %d", &s, &x0, &y0, &x1, &y1) != 5) return 1;
                b[i].score = s; b[i].x0 = x0; b[i].y0 = y0; b[i].x1 = x1; b[i].y1 = y1;
            }
            sar_view_t v;
            zoom_view(z, ti, &v);
#ifdef SAR_FUSION
            sar_rgb_frame(&st, &cfg, &p, b, n, stamp, now, &v);
#else
            // fw/sar.c before: the tiles go with a colour frame if they are under 600 ms old
            sar_rgb_frame(&st, &cfg, &p, b, n, have_th && now - th_at < 600 ? tiles : 0, stamp, now, &v);
#endif
            printf("N\n");
        } else if (op[0] == 'D') {                 // the colour camera can't see (fw/sar.c light_update)
            int d; if (scanf("%d", &d) != 1) return 1;
#ifdef SAR_FUSION
            st.dark = (uint8_t)d;
#endif
            printf("N\n");
        } else if (op[0] == 'J') {                 // the boresight the firmware measured
#ifdef SAR_FUSION
            int32_t du, dv; int n = sar_cal_get(&st, &cfg, &du, &dv);
            printf("J %d %d %d\n", n, du, dv);
#else
            printf("J 0 0 0\n");
#endif
        } else if (op[0] == 'L') {
            for (int i = 0; i < SAR_FINDS; i++)
                if (st.f[i].id && st.f[i].alerted)
                    printf("a %u %c %d %d\n", st.f[i].id, st.f[i].alerted == 2 ? 'H' : st.f[i].kind,
                           st.f[i].lat, st.f[i].lon);
            printf("end\n");
        }
        fflush(stdout);
    }
    return 0;
}
'''


class Firmware:
    """fw/sarcore.h from a folder, compiled with HARNESS and driven over a pipe. Alerts are
    collected as they happen: a find may be pushed out of the 16-entry table later."""

    def __init__(self, fw_dir, pts):
        self.dir = tempfile.mkdtemp(prefix='fusion_eval_')
        src, exe = os.path.join(self.dir, 'h.c'), os.path.join(self.dir, 'h')
        open(src, 'w').write(HARNESS)
        subprocess.run(['gcc', '-O2', '-w', '-I', fw_dir, src, '-o', exe], check=True)
        self.p = subprocess.Popen([exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        self.pts = pts

    def cmd(self, line, until):
        self.p.stdin.write(line + '\n')
        self.p.stdin.flush()
        out = []
        while True:
            ln = self.p.stdout.readline()
            if not ln:
                raise RuntimeError(f'harness exited after: {line[:60]}')
            ln = ln.rstrip('\n')
            out.append(ln)
            if ln.startswith(until):
                return out

    def run(self, ops, dark, cal=(0, 0), fire_min=999):
        self.cmd(f'C {G.tan_half_q14(HFOV_RGB)} {G.tan_half_q14(HFOV_TH)} {fire_min} ' +
                 ' '.join(map(str, self.pts)) + f' {cal[0]} {cal[1]}', 'ok')
        self.cmd(f'D {int(dark)}', 'N')
        seen = {}
        for i, op in enumerate(ops):
            self.cmd(op, 'N')
            # list after every frame: the table holds 16 finds and may drop an old one
            if i % 8 == 7 or i == len(ops) - 1:
                for ln in self.cmd('L', 'end')[:-1]:
                    _, fid, kind, lat, lon = ln.split()
                    # a day-time candidate ('H') may become an alert later: keep the alert
                    if int(fid) not in seen or (seen[int(fid)][0] == 'H' and kind != 'H'):
                        seen[int(fid)] = (kind, int(lat), int(lon))
        self.cal = tuple(map(int, self.cmd('J', 'J')[-1].split()[1:]))
        return list(seen.values())

    def close(self):
        self.p.stdin.close()
        self.p.wait()


def base_fw_dir():
    """fw/ as it was at BASE_REV (git archive), or None if the history isn't there"""
    d = tempfile.mkdtemp(prefix='fusion_base_')
    r = subprocess.run(f'git -C {ROOT} archive {BASE_REV} fw | tar -x -C {d}', shell=True,
                       capture_output=True)
    return os.path.join(d, 'fw') if r.returncode == 0 else None


# ---------------------------------------------------------------------------- the world
def p_detect(px):
    """per-frame recall of the colour detector for a person px pixels tall"""
    if px <= RECALL_PX[0][0]:
        return RECALL_PX[0][1] * px / RECALL_PX[0][0]
    for (a, pa), (b, pb) in zip(RECALL_PX, RECALL_PX[1:]):
        if px <= b:
            return pa + (pb - pa) * (math.log(px) - math.log(a)) / (math.log(b) - math.log(a))
    return RECALL_PX[-1][1]


class World:
    """One search leg's ground: people, animals, sun-warmed objects, clutter, and the
    temperature map the thermal camera sees. Positions in metres: east (x), north (y) from the
    leg's start; the drone flies north along x = 0."""

    def __init__(self, rng, sc):
        c = CONDITIONS[sc['cond']]
        self.sc, self.c, self.rng = sc, c, rng
        alt = sc['alt']
        half_rgb = alt * math.tan(math.radians(HFOV_RGB / 2))
        self.half_x = alt * math.tan(math.radians(HFOV_TH / 2)) + 3
        self.y0, self.y1 = -self.half_x - 5, LEG_M + self.half_x + 5
        area_ha = 2 * self.half_x * (self.y1 - self.y0) / 1e4
        nr = lambda lam: int(np.random.default_rng(rng.randrange(2**31)).poisson(lam))   # noqa: E731
        air = c['air']
        # people: in the colour camera's strip, along the leg, 30 m apart at least
        self.people = []
        while len(self.people) < sc['people']:
            x, y = rng.uniform(-0.8, 0.8) * half_rgb, rng.uniform(30, LEG_M - 30)
            if all(abs(y - q['y']) > 30 or abs(x - q['x']) > 10 for q in self.people):
                lying = rng.random() < 0.3
                k = rng.uniform(0.4, 0.7)          # clothing: how much of the body's heat shows
                self.people.append(dict(x=x, y=y, lying=lying, w=1.7 if lying else 0.45,
                                        h=0.5 if lying else 0.3, t=air + k * (35 - air),
                                        head=air + 0.85 * (35 - air), size=1.2 if lying else 0.7))
        # animals (deer, dogs): warm, sometimes boxed by the detector
        self.animals = [dict(x=rng.uniform(-self.half_x, self.half_x), y=rng.uniform(self.y0, self.y1),
                             w=rng.choice([1.3, 0.8]), h=rng.choice([0.45, 0.3]),
                             t=air + 0.6 * (38 - air)) for _ in range(nr(1.0 * area_ha))]
        # sun-warmed (or at night heat-holding) rocks, logs, car bonnets
        self.sun = [dict(x=rng.uniform(-self.half_x, self.half_x), y=rng.uniform(self.y0, self.y1),
                         w=rng.uniform(0.4, 3.0), h=rng.uniform(0.4, 3.0),
                         t=c['ground'] + rng.uniform(*c['sun_dt'])) for _ in range(nr(c['sun_n'] * area_ha))]
        # look-alike clutter for the colour detector; in daylight a fifth of it is dark rock
        # that is also warm
        self.clutter = []
        for _ in range(nr(sc['clutter'] * area_ha)):
            q = dict(x=rng.uniform(-self.half_x, self.half_x), y=rng.uniform(self.y0, self.y1),
                     p=rng.uniform(0.05, 0.4))
            if c['light'] and rng.random() < 0.2:
                s = rng.uniform(0.4, 0.9)
                self.sun.append(dict(x=q['x'], y=q['y'], w=s, h=s, t=c['ground'] + rng.uniform(*c['sun_dt'])))
            self.clutter.append(q)
        self.rand_fp = 0.05 if c['light'] else 0.02   # one-off false boxes per colour frame
        self.np_rng = np.random.default_rng(rng.randrange(2**31))
        self.paint_seed = rng.randrange(2**31)
        # hidden from the colour detector (its own generator: the other scenarios' worlds stay
        # the same)
        hr = random.Random(self.paint_seed)
        for p in self.people:
            p['hidden'] = sc['hidden'] > 0 and hr.random() < sc['hidden']
        self._paint()

    def _paint(self):
        c, rng = self.c, np.random.default_rng(self.paint_seed)
        nx = int(round(2 * self.half_x / CELL))
        ny = int(round((self.y1 - self.y0) / CELL))
        # the ground: smooth variation (grass, soil, shade) at a few metres
        coarse = rng.normal(c['ground'], c['ground_sd'], size=(ny // 40 + 2, nx // 40 + 2))
        g = np.kron(coarse, np.ones((40, 40), dtype=np.float32))[:ny, :nx].astype(np.float32)
        from scipy.ndimage import uniform_filter
        g = uniform_filter(g, size=41, mode='nearest')

        def rect(o, t):
            x0 = int((o['x'] - o['w'] / 2 + self.half_x) / CELL)
            x1 = int((o['x'] + o['w'] / 2 + self.half_x) / CELL) + 1
            y0 = int((o['y'] - o['h'] / 2 - self.y0) / CELL)
            y1 = int((o['y'] + o['h'] / 2 - self.y0) / CELL) + 1
            g[max(0, y0):max(0, y1), max(0, x0):max(0, x1)] = t
        for o in self.sun:
            rect(o, o['t'])
        for o in self.animals:
            rect(o, o['t'])
        for p in self.people:
            rect(p, p['t'])
            hx = p['x'] + (0.7 if p['lying'] else 0.0)
            rect(dict(x=hx, y=p['y'], w=0.2, h=0.22), p['head'])
        self.S = np.zeros((ny + 1, nx + 1))
        self.S[1:, 1:] = g.astype(np.float64).cumsum(0).cumsum(1)
        self.nx, self.ny = nx, ny

    def thermal(self, dy):
        """The Lepton's frame (120 x 160 TLinear) with the drone at north dy, straight down,
        heading north; the camera aimed MISALIGN degrees forward of where the firmware thinks"""
        alt = self.sc['alt']
        f = 160 / math.tan(math.radians(HFOV_TH / 2))           # half pixels per unit ray
        off = alt * math.tan(math.radians(self.sc['misalign']))
        xe = (np.arange(161) * 2 - 160) / f * alt                # east of each pixel column edge
        ye = dy + off + (120 - np.arange(121) * 2) / f * alt     # north of each row edge
        ix = np.clip(((xe + self.half_x) / CELL).round().astype(int), 0, self.nx)
        iy = np.clip(((ye - self.y0) / CELL).round().astype(int), 0, self.ny)
        a, b = iy[1:], iy[:-1]                                   # row y spans iy[y+1]..iy[y]
        l_, r_ = ix[:-1], ix[1:]
        S = self.S
        tot = S[b][:, r_] - S[a][:, r_] - S[b][:, l_] + S[a][:, l_]
        area = np.maximum((b - a)[:, None] * (r_ - l_)[None, :], 1)
        img = tot / area
        from scipy.ndimage import gaussian_filter
        img = gaussian_filter(img, 0.6) + self.np_rng.normal(0, 0.08, size=img.shape)
        return np.clip(np.round((img + 273.15) * 100), 0, 65535).astype(np.uint16)

    def colour_boxes(self, dy, z, ti, rng):
        """The detector's boxes for zoom z's tile ti with the drone at north dy: tile pixels,
        score 0..255; and which of them are real people (for the per-frame precision)"""
        alt = self.sc['alt']
        k = 80 / (alt * math.tan(math.radians(HFOV_RGB / 2)))   # whole-view pixels per metre
        col, row = ti % z, ti // z
        if row & 1:
            col = z - 1 - col
        ox, oy, tw, th = col * 160 // z, row * 120 // z, 160 // z, 120 // z
        boxes, real = [], []

        def add(x, y, size_m, is_person):
            u, v = 80 + x * k, 60 - (y - dy) * k
            if not (ox <= u < ox + tw and oy <= v < oy + th):
                return
            tx, ty = (u - ox) * z + rng.gauss(0, 0.7), (v - oy) * z + rng.gauss(0, 0.7)
            hw = max(2, round(size_m * k * z / 2))
            x0, y0 = int(round(tx)) - hw // 2 - 1, int(round(ty)) - hw
            x1, y1 = x0 + hw + 2, y0 + 2 * hw
            if x0 < 0 or y0 < 0 or x1 > 159 or y1 > 119:
                return                                           # the decode never makes these
            boxes.append((rng.randint(40, 230), x0, y0, x1, y1))
            real.append(is_person)
        if self.c['light']:
            for p in self.people:
                if not p['hidden'] and rng.random() < p_detect(p['size'] * k * z):
                    add(p['x'], p['y'], p['size'], True)
            for q in self.clutter:
                if rng.random() < q['p']:
                    add(q['x'], q['y'], 0.7, False)
            for a in self.animals:
                if rng.random() < 0.1:
                    add(a['x'], a['y'], 0.8, False)
        for _ in range(int(self.np_rng.poisson(self.rand_fp))):
            add(rng.uniform(-40, 40) / k, dy + rng.uniform(-60, 60) / k, 0.7, False)
        return boxes[:8], real[:8]                               # the decode keeps 8


def trial_ops(world, rng):
    """The frames of one leg, in time order, as harness lines: (thermal ops, colour ops, merged),
    and the colour detector's per-frame truth counts"""
    sc = world.sc
    v, z = sc['speed'], sc['zoom']
    band = (L.c_to_tl(world.c['band_lo']), L.c_to_tl(40.0))
    t_end = LEG_M / v
    events = [(t, 'Z') for t in np.arange(0.05, t_end, TH_PERIOD)]
    events += [(t, 'V') for t in np.arange(0.0, t_end, RGB_PERIOD)]
    events.sort()
    th_ops, rgb_ops, both = [], [], []
    nreal = nfalse = 0
    ti = 0
    for t, kind in events:
        ms = int(t * 1000)
        dy = v * t
        pose = f'{LAT0 + round(dy * PER_M)} {LON0} {round(sc["alt"] * 1000)} 0'
        if kind == 'Z':
            fr = world.thermal(v * (t - sc['lat_th']))
            w = L.tile_stats(fr, band[0], band[1], L.c_to_tl(100.0))
            op = f'Z {pose} {0x80000000 | len(th_ops)} {ms} ' + ' '.join(f'{x:x}' for x in w)
            th_ops.append(op)
        else:
            boxes, real = world.colour_boxes(v * (t - sc['lat_rgb']), z, ti, rng)
            nreal += sum(real)
            nfalse += len(real) - sum(real)
            op = f'V {z} {ti} {pose} {len(rgb_ops) + 1} {ms} {len(boxes)} ' + \
                 ' '.join(' '.join(map(str, b)) for b in boxes)
            rgb_ops.append(op)
            ti = (ti + 1) % (z * z)
        both.append(op)
    return th_ops, rgb_ops, both, (nreal, nfalse)


def score(world, alerts):
    """people found (an alert within FOUND_M), false alarms (alerts farther from everyone),
    and the kinds of the alerts that found people. Day-time heat candidates ('H', fw/sarcore.h)
    aren't alerts: they are scored apart, as (people only they found, candidates far from
    everyone)."""
    found, false, kinds = set(), 0, []
    cands = [a for a in alerts if a[0] == 'H']
    alerts = [a for a in alerts if a[0] != 'H']
    for kind, lat, lon in alerts:
        y = (lat - LAT0) / PER_M
        x = (lon - LON0) / PER_M * COS0
        d = [math.hypot(x - p['x'], y - p['y']) for p in world.people]
        i = int(np.argmin(d))
        if d[i] <= FOUND_M:
            if i not in found:
                kinds.append(kind)
            found.add(i)
        else:
            false += 1
    cfound, cfalse = set(), 0
    for _, lat, lon in cands:
        y = (lat - LAT0) / PER_M
        x = (lon - LON0) / PER_M * COS0
        d = [math.hypot(x - p['x'], y - p['y']) for p in world.people]
        i = int(np.argmin(d))
        if d[i] <= FOUND_M:
            cfound.add(i)
        else:
            cfalse += 1
    return len(found), false, kinds, (len(cfound - found), cfalse)


def evaluate(names, trials, seed, log=print):
    new_pts = (6, 4, 2, 3, 12)
    fws = {'colour': Firmware(os.path.join(ROOT, 'fw'), new_pts),
           'thermal': Firmware(os.path.join(ROOT, 'fw'), new_pts),
           'new': Firmware(os.path.join(ROOT, 'fw'), new_pts)}
    bd = base_fw_dir()
    if bd:
        fws['old'] = Firmware(bd, new_pts)
    else:
        log(f'(no git history for {BASE_REV}: the old fusion is skipped)')
    results = {}
    for name in names:
        sc = dict(DEFAULTS, **SCENARIOS[name])
        # the world's seed leaves out the alignment errors: those scenarios fly the same legs
        rng = random.Random(f"{seed}:{sc['cond']}:{sc['alt']}:{sc['speed']}:{sc['clutter']}")
        r = {m: dict(found=0, false=0, kinds={}, cand_found=0, cand_false=0) for m in fws}
        people = 0
        nreal = nfalse = 0
        cal = (0, 0)
        if sc['calibrate'] and 'new' in fws:
            # a calibration leg of its own (another world), then the measured boresight is set
            crng = random.Random(f'{seed}:cal')
            w = World(crng, sc)
            fws['new'].run(trial_ops(w, crng)[2], not w.c['light'])
            n, du, dv = fws['new'].cal
            cal = (du, dv)
            log(f'{name}: calibration leg: {n} box-to-spot pairs, boresight set to du {du} dv {dv} half pixels')
        for _ in range(trials):
            w = World(rng, sc)
            th, rgb, both, (a, b) = trial_ops(w, rng)
            nreal += a
            nfalse += b
            people += len(w.people)
            for m, fw in fws.items():
                ops = {'colour': rgb, 'thermal': th}.get(m, both)
                # dark: thermal alone may alert (night, or the colour camera unplugged)
                dark = m == 'thermal' or not w.c['light']
                f, fa, kinds, (cf, cfa) = score(w, fw.run(ops, dark, cal if m == 'new' else (0, 0)))
                r[m]['found'] += f
                r[m]['false'] += fa
                r[m]['cand_found'] += cf
                r[m]['cand_false'] += cfa
                for k in kinds:
                    r[m]['kinds'][k] = r[m]['kinds'].get(k, 0) + 1
        km = trials * LEG_M / 1000
        res = dict(scenario=sc, people=people, km=km, boresight=cal,
                   colour_precision=nreal / max(1, nreal + nfalse),
                   modes={m: dict(recall=r[m]['found'] / people, false_per_km=r[m]['false'] / km,
                                  found=r[m]['found'], false=r[m]['false'], kinds=r[m]['kinds'],
                                  cand_found=r[m]['cand_found'], cand_false_per_km=r[m]['cand_false'] / km)
                          for m in fws})
        results[name] = res
        log(f'{name}: {people} people over {km:.1f} km; colour boxes that are people (per frame) '
            f'{res["colour_precision"]:.0%}')
        for m in MODES:
            if m in res['modes']:
                x = res['modes'][m]
                log(f'  {m:8s} found {x["found"]:3d}/{people} ({x["recall"]:4.0%})  false alarms '
                    f'{x["false"]:3d} ({x["false_per_km"]:.1f}/km)  kinds {x["kinds"]}' +
                    (f'  + H candidates: {x["cand_found"]} more people, {x["cand_false_per_km"]:.0f}/km elsewhere'
                     if x['cand_found'] or x['cand_false_per_km'] else ''))
    for fw in fws.values():
        fw.close()
    return results


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--trials', type=int, default=30)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--only', nargs='*', default=list(SCENARIOS))
    ap.add_argument('--json')
    a = ap.parse_args(argv)
    res = evaluate(a.only, a.trials, a.seed)
    if a.json:
        json.dump(res, open(a.json, 'w'), indent=1)


if __name__ == '__main__':
    main()

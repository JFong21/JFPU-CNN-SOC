#!/usr/bin/env python3
"""The search drone's firmware logic, compiled for the PC: fw/geo.h, fw/mavlink.h and
fw/sarcore.h against the Python models and pymavlink.

1. geo: 30,000 random poses/pixels, the C answer equal to sar/geo.py geo_int bit for bit, and
   within 0.25 m + 0.1 % of the ground distance of the floating-point answer; hand-checked
   cases (straight down at the centre, 90-degree headings, a pixel over the horizon, the
   ground-range limit, 80 degrees latitude).
2. MAVLink: frames the C code sends decoded by pymavlink (if installed) and by
   sar/mavlink_lite.py; frames pymavlink / mavlink_lite make (truncated payloads, signed frames,
   noise between frames, a bad CRC, an unknown message, MAVLink 1) parsed by the C code;
   mav_f2i against round() on 20,000 floats.
3. sarcore: a drone flying a search line over people and a fire: each person and the fire is
   one find, alerted once after its confirmation, within a few metres of the truth;
   warm confirmation; heat-only people at night; heat under a colour box joins its find;
   the table filling up; the alert text.
   fusion: geo_unproject against geo_project; the two cameras matched on the map across 4 m
   of flight; cool, warm and stale thermal votes; one vote per frame.
4. voice (fw/voice.h): the rotor notch plan and lag mask equal to voice/model/vdmodel.py's
   for 4,000 RPM sets; each beam's ground point against floating point; ESC_STATUS and
   ESC_TELEMETRY_1_TO_4 parsed (pymavlink makes the latter); heard voices becoming one
   'V' find, alerted once after 3 sightings.

    python3 fw/test_sar.py [--seed 1] [-n 30000]
"""
import argparse
import math
import os
import random
import re
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
from sar import geo as G            # noqa: E402
from sar import mavlink_lite as ML  # noqa: E402

HARNESS = r'''
#include <stdio.h>
#include <string.h>
#define MAV_PUTC(c) printf("%02x", (unsigned)(c))
#include "mavlink.h"
#include "sarcore.h"
#include "zoom.h"
static sar_state_t st;
static sar_cfg_t cfg;
static mav_rx_t rx;
static th_tile_t tiles[TH_TILES];
static void news(void) {
    printf("N %d", st.n_new);
    for (int i = 0; i < st.n_new; i++) { char t[52]; sar_alert_text(&st.f[st.new_idx[i]], t); printf(" |%s", t); }
    printf("\n");
    st.n_new = 0;
}
int main(void) {
    char op[4];
    sar_init(&st);
    while (scanf("%3s", op) == 1) {
        if (op[0] == 'G') {
            geo_pose_t p; geo_cam_t c; int u2, v2; int32_t lat = 0, lon = 0;
            if (scanf("%d %d %d %d %d %d %d %d", &p.lat, &p.lon, &p.alt_mm, &p.hdg_cd, &c.pitch_cd,
                      &c.tan_half_q14, &u2, &v2) != 8) return 1;
            int ok = geo_project(&p, &c, u2, v2, &lat, &lon);
            printf("%d %d %d\n", ok, lat, lon);
        } else if (op[0] == 'F') {
            unsigned b; if (scanf("%x", &b) != 1) return 1;
            uint8_t p[4] = {b, b >> 8, b >> 16, b >> 24};
            printf("%d\n", mav_f2i(p));
        } else if (op[0] == 'H') { mav_heartbeat(); printf("\n");
        } else if (op[0] == 'A') {
            unsigned c, r, s, k; if (scanf("%u %u %u %u", &c, &r, &s, &k) != 4) return 1;
            mav_ack(c, r, s, k); printf("\n");
        } else if (op[0] == 'T') {
            char t[64]; if (scanf("%63s", t) != 1) return 1;
            for (char *q = t; *q; q++) if (*q == '_') *q = ' ';
            mav_text(2, t); printf("\n");
        } else if (op[0] == 'R') {
            int n; if (scanf("%d", &n) != 1) return 1;
            for (int i = 0; i < n; i++) {
                unsigned b; if (scanf("%2x", &b) != 1) return 1;
                if (mav_rx_byte(&rx, (uint8_t)b)) {
                    printf("M %u %u %u %u", rx.msgid, rx.sysid, rx.compid, rx.len);
                    for (int j = 0; j < rx.len; j++) printf(" %02x", rx.pay[j]);
                    printf("\n");
                }
            }
            printf("E %u %u\n", rx.n_ok, rx.n_bad);
        } else if (op[0] == 'C') {          // config
            int a[24];
            for (int i = 0; i < 24; i++) if (scanf("%d", &a[i]) != 1) return 1;
            cfg.rgb.pitch_cd = a[0]; cfg.rgb.tan_half_q14 = a[1];
            cfg.th.pitch_cd = a[0]; cfg.th.tan_half_q14 = a[2];
            cfg.warm_min = a[3]; cfg.warm_max = a[4]; cfg.fire_min = a[5]; cfg.confirm_f = a[6];
            cfg.gate_p_mm = a[7]; cfg.gate_f_mm = a[8]; cfg.confirm_v = a[9]; cfg.gate_v_mm = a[10];
            cfg.pts_w = a[11]; cfg.pts_p = a[12]; cfg.pts_c = a[13]; cfg.pts_t = a[14]; cfg.need_pts = a[15];
            cfg.gate_w_mm = a[16]; cfg.spot_ms = a[17]; cfg.spot_max = a[18]; cfg.cool_max = a[19];
            cfg.see_alt_mm = a[20]; cfg.th_du2 = a[21]; cfg.th_dv2 = a[22]; cfg.gate_cal_mm = a[23];
            sar_init(&st);
            printf("ok\n");
        } else if (op[0] == 'B' || op[0] == 'W') {     // colour frame (the thermal frames given so far vote)
            geo_pose_t p; unsigned stamp, now; int n;
            if (scanf("%d %d %d %d %u %u %d", &p.lat, &p.lon, &p.alt_mm, &p.hdg_cd, &stamp, &now, &n) != 7) return 1;
            box_t b[16];
            for (int i = 0; i < n; i++) {
                int s, x0, y0, x1, y1;
                if (scanf("%d %d %d %d %d", &s, &x0, &y0, &x1, &y1) != 5) return 1;
                b[i].score = s; b[i].x0 = x0; b[i].y0 = y0; b[i].x1 = x1; b[i].y1 = y1;
            }
            sar_rgb_frame(&st, &cfg, &p, b, n, stamp, now, 0);
            news();
        } else if (op[0] == 'V') {                     // colour frame of zoom z's tile i
            geo_pose_t p; unsigned stamp, now; int n, z, ti;
            if (scanf("%d %d %d %d %d %d %u %u %d", &z, &ti, &p.lat, &p.lon, &p.alt_mm, &p.hdg_cd, &stamp, &now,
                      &n) != 9) return 1;
            box_t b[16];
            for (int i = 0; i < n; i++) {
                int s, x0, y0, x1, y1;
                if (scanf("%d %d %d %d %d", &s, &x0, &y0, &x1, &y1) != 5) return 1;
                b[i].score = s; b[i].x0 = x0; b[i].y0 = y0; b[i].x1 = x1; b[i].y1 = y1;
            }
            sar_view_t v;
            zoom_view(z, ti, &v);
            sar_rgb_frame(&st, &cfg, &p, b, n, stamp, now, &v);
            news();
        } else if (op[0] == 'D') {                     // day (0) or night (1): fw/sar.c light_update
            int d; if (scanf("%d", &d) != 1) return 1;
            st.dark = (uint8_t)d;
            printf("ok\n");
        } else if (op[0] == 'J') {                     // the boresight measurement
            int32_t du, dv; int n = sar_cal_get(&st, &cfg, &du, &dv);
            printf("J %d %d %d\n", n, du, dv);
        } else if (op[0] == 'Q') {                     // geo_unproject
            geo_pose_t p; geo_cam_t c; int32_t lat, lon, u2 = 0, v2 = 0;
            if (scanf("%d %d %d %d %d %d %d %d", &p.lat, &p.lon, &p.alt_mm, &p.hdg_cd, &c.pitch_cd,
                      &c.tan_half_q14, &lat, &lon) != 8) return 1;
            int ok = geo_unproject(&p, &c, lat, lon, &u2, &v2);
            printf("%d %d %d\n", ok, u2, v2);
        } else if (op[0] == 'K') {                     // zoom z's tile i: view and window registers
            int z, ti; if (scanf("%d %d", &z, &ti) != 2) return 1;
            sar_view_t v; uint8_t rg[6][2];
            zoom_view(z, ti, &v);
            zoom_window(z, ti, rg);
            printf("K %d %d %d %d", (int)v.z, (int)v.ox, (int)v.oy, v.first);
            for (int k = 0; k < 6; k++) printf(" %02x=%02x", rg[k][0], rg[k][1]);
            printf("\n");
        } else if (op[0] == 'Z') {                     // thermal frame: 128 words
            geo_pose_t p; unsigned stamp, now;
            if (scanf("%d %d %d %d %u %u", &p.lat, &p.lon, &p.alt_mm, &p.hdg_cd, &stamp, &now) != 6) return 1;
            uint32_t w[128];
            for (int i = 0; i < 128; i++) { unsigned v; if (scanf("%x", &v) != 1) return 1; w[i] = v; }
            th_unpack(w, tiles);
            sar_th_frame(&st, &cfg, &p, tiles, stamp, now);
            news();
        } else if (op[0] == 'P') {                     // voice: the rotor notch plan
            int32_t r[4]; vd_plan_t pl;
            if (scanf("%d %d %d %d", &r[0], &r[1], &r[2], &r[3]) != 4) return 1;
            vd_plan(r, &pl);
            printf("P %u", pl.en);
            for (int k = 0; k < VD_NNOTCH; k++) printf(" %d", pl.c[k]);
            for (int w = 0; w < 4; w++) printf(" %u", pl.lm[w]);
            printf("\n");
        } else if (op[0] == 'Y') {                     // voice: where beam b points on the ground
            geo_pose_t p; int b; int32_t lat = 0, lon = 0;
            if (scanf("%d %d %d %d %d", &b, &p.lat, &p.lon, &p.alt_mm, &p.hdg_cd) != 5) return 1;
            int ok = vd_ground(&p, b, &lat, &lon);
            printf("%d %d %d\n", ok, lat, lon);
        } else if (op[0] == 'U') {                     // voice: a heard voice -> sighting
            geo_pose_t p; int b, cnt; unsigned stamp, now;
            if (scanf("%d %d %d %d %d %d %u %u", &b, &cnt, &p.lat, &p.lon, &p.alt_mm, &p.hdg_cd, &stamp, &now) != 8)
                return 1;
            sar_voice(&st, &cfg, &p, b, cnt, stamp, now);
            news();
        } else if (op[0] == 'L') {                     // list finds
            for (int i = 0; i < SAR_FINDS; i++)
                if (st.f[i].id) printf("f %u %c %d %d %u %u %u %d\n", st.f[i].id, st.f[i].kind, st.f[i].lat,
                                       st.f[i].lon, st.f[i].hits, st.f[i].conf, st.f[i].alerted, st.f[i].temp_c);
            printf("end %u %u %u %u\n", st.n_hits, st.n_nofix, st.n_w, st.n_c);
        }
        fflush(stdout);
    }
    return 0;
}
'''


class Fw:
    def __init__(self):
        self.dir = tempfile.mkdtemp(prefix='test_sar_')
        src = os.path.join(self.dir, 'h.c')
        exe = os.path.join(self.dir, 'h')
        open(src, 'w').write(HARNESS)
        subprocess.run(['gcc', '-O2', '-Wall', '-Wextra', '-Wno-unused-function', '-I', HERE, src, '-o', exe],
                       check=True)
        self.p = subprocess.Popen([exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)

    def cmd(self, line, until=None):
        self.p.stdin.write(line + '\n')
        self.p.stdin.flush()
        out = []
        while True:
            l = self.p.stdout.readline()
            if not l:
                raise RuntimeError(f'harness exited (code {self.p.poll()}) after: {line[:60]}')
            l = l.rstrip('\n')
            out.append(l)
            if until is None or l.startswith(until):
                return out


# ---------------------------------------------------------------------------- geo
def test_geo(fw, rng, n):
    worst = 0.0
    nofix = 0
    for i in range(n):
        lat = rng.randint(-79_9000000, 79_9000000)
        lon = rng.randint(-179_0000000, 179_0000000)
        alt = rng.choice([rng.randint(1, 3000), rng.randint(1000, 150000), rng.randint(-100, 400000)])
        hdg = rng.randint(0, 35999)
        pitch = rng.choice([9000, rng.randint(0, 9000), rng.randint(3000, 9000)])
        hfov = rng.uniform(20, 95)
        tq = G.tan_half_q14(hfov)
        u2, v2 = rng.randint(0, 320), rng.randint(0, 240)
        c = fw.cmd(f'G {lat} {lon} {alt} {hdg} {pitch} {tq} {u2} {v2}')[0].split()
        ok, clat, clon = int(c[0]), int(c[1]), int(c[2])
        m = G.geo_int(lat, lon, alt, hdg, pitch, tq, u2, v2)
        if m is None:
            assert not ok, f'case {i}: C fixed a point the model rejects'
            nofix += 1
            continue
        assert ok and (clat, clon) == m, f'case {i}: C {clat},{clon} model {m}'
        # accuracy against floating point (same tan(hfov/2) the integer one got)
        h = math.degrees(math.atan(tq / 16384)) * 2
        f = G.geo_float(lat / 1e7, lon / 1e7, alt / 1000, hdg / 100, pitch / 100, h, u2, v2)
        assert f is not None
        o = G.offset_float(alt / 1000, hdg / 100, pitch / 100, h, u2, v2)
        rng_m = math.hypot(*o)
        err = G.dist_m(clat / 1e7, clon / 1e7, f[0], f[1])
        tol = 0.25 + 0.001 * rng_m + 0.002 * alt / 1000
        assert err <= tol, f'case {i}: {err:.3f} m off (range {rng_m:.1f} m, alt {alt / 1000} m)'
        worst = max(worst, err / tol)
    # hand cases: straight down at the centre is right below the drone
    assert fw.cmd('G 374219983 -1220840000 50000 0 9000 7640 160 120')[0] == '1 374219983 -1220840000'
    # straight down, heading east, the right edge of a 50-degree camera: south of the drone by
    # 50 m * tan 25 = 23.3 m (the camera's right is south when facing east)
    ok, la, lo = map(int, fw.cmd('G 0 0 50000 9000 9000 7640 320 120')[0].split())
    assert ok and lo == 0 and abs(la * G.M_PER_E7_LAT + 23.315) < 0.05, (la, lo)
    # the top edge, facing north, camera 22 degrees below the horizon with a 50-degree (wide)
    # view: the vertical half-view is atan(0.75 tan 25) = 19.3 degrees, so the ray is 2.7
    # degrees below the horizon -> about 1 km away, more than 10 heights: no fix
    assert fw.cmd('G 0 0 50000 0 2200 7640 160 0')[0].startswith('0 ')
    # ...while 30 degrees down puts it 10.7 degrees down, 264 m out: a fix
    ok, la, lo = map(int, fw.cmd('G 0 0 50000 0 3000 7640 160 0')[0].split())
    assert ok and lo == 0 and abs(la * G.M_PER_E7_LAT - 264) < 3, (ok, la * G.M_PER_E7_LAT)
    # looking at the horizon: no fix; above 80 degrees: no fix; on the ground: no fix
    assert fw.cmd('G 0 0 50000 0 0 7640 160 120')[0].startswith('0 ')
    assert fw.cmd('G 800000001 0 50000 0 9000 7640 160 120')[0].startswith('0 ')
    assert fw.cmd('G 0 0 0 0 9000 7640 160 120')[0].startswith('0 ')
    print(f'geo: {n} cases bit-exact ({nofix} without a fix), worst error {worst:.2f} of tolerance')


# ---------------------------------------------------------------------------- MAVLink
def hexbytes(s):
    return bytes.fromhex(s.strip())


def test_mavlink(fw, rng):
    try:
        from pymavlink.dialects.v20 import common as pm
    except ImportError:
        pm = None
        print('mavlink: pymavlink not installed, checking against mavlink_lite only')
    # what the firmware sends
    sent = [hexbytes(fw.cmd('H')[0]), hexbytes(fw.cmd('A 31010 2 255 190')[0]),
            hexbytes(fw.cmd('T SAR_W3_37.4219983_-122.0840000_87%')[0])]
    got = ML.Parser().feed(b''.join(sent))
    assert [g[0] for g in got] == ['HEARTBEAT', 'COMMAND_ACK', 'STATUSTEXT'], got
    assert got[0][1]['type'] == 30 and got[0][1]['autopilot'] == 8 and got[0][3] == 100
    assert got[1][1]['command'] == 31010 and got[1][1]['result'] == 2 and got[1][1]['target_system'] == 255
    assert got[2][1]['text'] == 'SAR W3 37.4219983 -122.0840000 87%' and got[2][1]['severity'] == 2
    assert [b[4] for b in sent] == [0, 1, 2], 'sequence numbers'
    if pm:
        m = pm.MAVLink(None)
        m.robust_parsing = True
        msgs = m.parse_buffer(b''.join(sent))
        assert [x.get_type() for x in msgs] == ['HEARTBEAT', 'COMMAND_ACK', 'STATUSTEXT'], msgs
        assert msgs[2].text == 'SAR W3 37.4219983 -122.0840000 87%'
        assert msgs[1].command == 31010 and msgs[1].result == 2
    # what the flight controller / ground station sends
    frames = []
    want = []
    for i in range(300):
        kind = rng.choice(['gpi', 'hb', 'cmd', 'text'])
        if kind == 'gpi':
            f = dict(time_boot_ms=rng.randrange(1 << 32), lat=rng.randint(-900000000, 900000000),
                     lon=rng.randint(-1800000000, 1800000000), alt=rng.randint(-1 << 31, (1 << 31) - 1),
                     relative_alt=rng.choice([0, rng.randint(-50000, 400000)]), vx=rng.randint(-32768, 32767),
                     vy=0, vz=rng.randint(-32768, 32767), hdg=rng.choice([0, 65535, rng.randint(0, 35999)]))
            mid = 33
        elif kind == 'hb':
            f = dict(custom_mode=rng.randrange(1 << 32), type=2, autopilot=rng.choice([3, 12]),
                     base_mode=rng.randrange(256), system_status=4, mavlink_version=3)
            mid = 0
        elif kind == 'cmd':
            f = dict(param1=rng.choice([0.0, 1.0, -1.5, 90.0]), param2=rng.uniform(-100, 100), param3=0.0,
                     param4=0.0, param5=0.0, param6=0.0, param7=rng.uniform(-1e6, 1e6),
                     command=rng.choice([211, 31010, 31011, 31012, 400]), target_system=rng.choice([0, 1]),
                     target_component=rng.choice([0, 100]), confirmation=0)
            mid = 76
        else:
            f = dict(severity=6, text='hello'.encode(), id=0, chunk_seq=0)
            mid = 253
        sysid, compid = rng.choice([(1, 1), (255, 190), (1, 100)])
        if pm and rng.random() < 0.5:
            m = pm.MAVLink(None, srcSystem=sysid, srcComponent=compid)
            msg = {0: pm.MAVLink_heartbeat_message, 33: pm.MAVLink_global_position_int_message,
                   76: pm.MAVLink_command_long_message, 253: pm.MAVLink_statustext_message}[mid]
            names = ML.MSGS[mid][3]
            args = [f[n] for n in msg.fieldnames] if mid != 253 else [6, b'hello', 0, 0]
            fr = bytes(msg(*args).pack(m))
        else:
            fr = ML.encode(mid, f, seq=i, sysid=sysid, compid=compid, truncate=rng.random() < 0.7)
        noise = bytes(rng.randrange(256) for _ in range(rng.choice([0, 0, 3, 20])))
        noise = noise.replace(b'\xfd', b'\x00')
        if rng.random() < 0.08:          # a signed frame: 13 extra bytes, flag 1
            body = fr[1:2] + bytes([fr[2] | 1]) + fr[3:-2]      # header + payload, flag set
            crc = ML.crc_x25(bytes([ML.MSGS[mid][1]]), ML.crc_x25(body))
            fr = b'\xfd' + body + struct.pack('<H', crc) + bytes(13)
        frames.append(noise + fr)
        pay = struct.pack(ML.MSGS[mid][2], *[f[n] for n in ML.MSGS[mid][3]]) if mid != 253 else None
        want.append((mid, sysid, compid, pay))
    # a corrupted frame, an unknown message, a MAVLink 1 frame: all skipped
    bad = bytearray(ML.encode(33, {'lat': 5}))
    bad[12] ^= 1
    unknown = bytes([0xFD, 2, 0, 0, 0, 1, 1, 0x99, 0x99, 0, 1, 2, 0x33, 0x44])
    v1 = bytes([0xFE, 9, 0, 1, 1, 0]) + bytes(9) + b'\x12\x34'
    stream = b''.join(frames[:150]) + bytes(bad) + unknown + v1 + b''.join(frames[150:])
    out = fw.cmd(f'R {len(stream)} ' + stream.hex(), until='E ')
    msgs = [l.split() for l in out if l.startswith('M ')]
    assert len(msgs) == len(want), f'{len(msgs)} messages, want {len(want)}'
    for (mid, sysid, compid, pay), m in zip(want, msgs):
        assert (int(m[1]), int(m[2]), int(m[3])) == (mid, sysid, compid), (m[:4], mid)
        if pay is not None:
            assert bytes(int(x, 16) for x in m[5:]) == pay, f'payload of {mid}'
    e = out[-1].split()
    assert int(e[1]) == len(want) and int(e[2]) == 1, out[-1]
    # floats
    for i in range(20000):
        x = rng.choice([rng.uniform(-100, 100), rng.uniform(-1e9, 1e9), rng.randint(-200, 200) + 0.5,
                        rng.randint(-100, 100) * 1.0, rng.uniform(-1, 1) * 1e-3])
        b = struct.unpack('<I', struct.pack('<f', x))[0]
        xf = struct.unpack('<f', struct.pack('<I', b))[0]
        got = int(fw.cmd(f'F {b:x}')[0])
        ref = int(math.copysign(math.floor(abs(xf) + 0.5), xf))
        ref = max(-(1 << 30), min(1 << 30, ref))
        assert got == ref, f'{xf!r}: {got} want {ref}'
    for b, ref in ((0x7FC00000, 0), (0x7F800000, 0), (0x00000001, 0)):
        assert int(fw.cmd(f'F {b:x}')[0]) == ref
    print(f'mavlink: {len(want)} frames parsed exactly, bad/unknown/v1 skipped, 20000 floats ok'
          + (', pymavlink agrees' if pm else ''))


# ---------------------------------------------------------------------------- sarcore
CFG = dict(pitch=9000, rgb_tq=G.tan_half_q14(50), th_tq=G.tan_half_q14(57),
           warm_min=2, warm_max=60, fire_min=1, cf=2, gp=10000, gf=20000, cv=3, gv=30000,
           pw=6, pp=4, pc=2, pt=3, need=12, gw=3000, sms=600, smax=8, cool=40, see=50000, du=0, dv=0, gcal=10000)
CFG_KEYS = ('pitch', 'rgb_tq', 'th_tq', 'warm_min', 'warm_max', 'fire_min', 'cf', 'gp', 'gf', 'cv', 'gv',
            'pw', 'pp', 'pc', 'pt', 'need', 'gw', 'sms', 'smax', 'cool', 'see', 'du', 'dv', 'gcal')


def cfg_line(c):
    return 'C ' + ' '.join(str(c[k]) for k in CFG_KEYS)


def pix_of(lat0, lon0, alt_m, hdg_deg, hfov, tlat, tlon):
    """Where a ground point shows in a straight-down camera (half pixels), or None."""
    n = (tlat - lat0) * G.M_PER_E7_LAT
    e = (tlon - lon0) * G.M_PER_E7_LAT * math.cos(math.radians(lat0 / 1e7))
    h = math.radians(hdg_deg)
    fwd = n * math.cos(h) + e * math.sin(h)
    right = -n * math.sin(h) + e * math.cos(h)
    f = 160 / math.tan(math.radians(hfov / 2))            # half pixels
    u2, v2 = 160 + right / alt_m * f, 120 - fwd / alt_m * f
    if 4 <= u2 <= 316 and 4 <= v2 <= 236:
        return u2, v2
    return None


def tiles_words(hot=(), warm=()):
    """A tile table: hot = [(tile, x, y, tl, nfire)], warm = [(tile, x, y, tl, nband)]."""
    w = []
    for t in range(64):
        mx, x, y, band, fire = 27315 + 1500, 0, 0, 0, 0
        for (tt, xx, yy, v, nf) in hot:
            if tt == t:
                mx, x, y, fire = v, xx, yy, nf
        for (tt, xx, yy, v, nb) in warm:
            if tt == t:
                band = nb
                if v > mx and not fire:
                    mx, x, y = v, xx, yy
        w += [mx | x << 16 | y << 21, band | fire << 16]
    return ' '.join(f'{v:x}' for v in w)


def finds(fw):
    out = fw.cmd('L', until='end')
    return [l.split()[1:] for l in out if l.startswith('f ')]   # id kind lat lon hits conf alerted temp


def test_sarcore(fw, rng):
    fw.cmd(cfg_line(CFG))
    lat0, lon0 = 374219983, -1220840000
    alt = 40.0
    # three people (7, 30 and 50 m up the leg, up to 13 m off it) and a fire beside a straight
    # search leg flown north at 40 m, 5 frames/s at 5 m/s
    people = [(lat0 + 600, lon0 + 150), (lat0 + 2700, lon0 - 1200), (lat0 + 4500, lon0 + 1500)]
    fire = (lat0 + 2500, lon0 + 50)
    alerts = []
    stamp = 1
    for k in range(0, 60):
        dlat = round(k * 1.0 / G.M_PER_E7_LAT)              # 1 m per frame
        la, lo = lat0 + dlat, lon0
        hdg = 0
        boxes = []
        for (pla, plo) in people:
            px = pix_of(la, lo, alt, hdg, 50, pla, plo)
            if px is None or rng.random() < 0.15:          # missed now and then
                continue
            u2, v2 = px
            jitter = rng.randint(-2, 2)
            x0 = int((u2 + jitter) / 2) - 2
            y0 = int(v2 / 2) - 3
            boxes.append((rng.randint(150, 250), max(0, x0), max(0, y0), min(159, x0 + 4), min(119, y0 + 6)))
        line = f'B {la} {lo} {int(alt * 1000)} {hdg * 100} {stamp} {k * 200} {len(boxes)} ' + \
               ' '.join(' '.join(map(str, b)) for b in boxes)
        out = fw.cmd(line, until='N ')
        stamp += 1
        alerts += [a for a in out[-1].split('|')[1:]]
        # a thermal frame with the fire and the people's body heat (a few pixels each)
        px = pix_of(la, lo, alt, hdg, 57, *fire)
        hot, warm = [], []
        for (pla, plo) in people:
            q = pix_of(la, lo, alt, hdg, 57, pla, plo)
            if q:
                x, y = int(q[0] / 2), int(q[1] / 2)
                warm.append(((y // 15) * 8 + x // 20, x % 20, y % 15, 27315 + 3100, 4))
        if px:
            x, y = int(px[0] / 2), int(px[1] / 2)
            # 130 C: hot embers; a Lepton in high gain saturates at about 140 C, so a fire reads
            # 130-140 C however hot it really is
            hot.append(((y // 15) * 8 + x // 20, x % 20, y % 15, 27315 + 13000, 3))
        out = fw.cmd(f'Z {la} {lo} {int(alt * 1000)} {hdg * 100} {0x80000000 | stamp} {k * 200 + 100} ' +
                     tiles_words(hot=hot, warm=warm), until='N ')
        stamp += 1
        alerts += [a for a in out[-1].split('|')[1:]]
    kinds = sorted(a.split()[1][0] for a in alerts)
    assert kinds == ['F', 'W', 'W', 'W'], alerts
    fs = finds(fw)
    for a in alerts:
        p = a.split()
        lat, lon = float(p[2]), float(p[3])
        if p[1][0] == 'F':
            truth = [fire]
        else:
            truth = people
        d = min(G.dist_m(lat, lon, t[0] / 1e7, t[1] / 1e7) for t in truth)
        assert d < 3.0, f'{a}: {d:.1f} m from the nearest truth'
        if p[1][0] == 'F':
            assert p[4] == '130C', a
    assert len([f for f in fs if f[1] in 'PW']) == 3, fs
    # the text format, end to end
    for a in alerts:
        assert re.fullmatch(r'SAR [PWTF]\d+ -?\d+\.\d{7} -?\d+\.\d{7} (\d+%|-?\d+C)', a.strip()), a
    print(f'sarcore: search leg -> {len(alerts)} alerts, each within 3 m: ' + '; '.join(a.strip() for a in alerts))

    # warm confirmation: a colour box over a tile with body heat is 'W'
    fw.cmd(cfg_line(CFG))
    t = (60 // 15) * 8 + 80 // 20                       # the tile at the picture's centre
    fw.cmd(f'Z {lat0} {lon0} 30000 0 {0x80000001} 0 ' + tiles_words(warm=[(t, 1, 1, 27315 + 3300, 8)]), until='N ')
    # (the thermal frame alone already counts as one sighting, so the alert comes a frame early)
    news = []
    for k in range(3):
        news.append(fw.cmd(f'W {lat0} {lon0} 30000 0 {k + 1} {k * 200} 1 200 78 58 82 62', until='N ')[-1])
    assert news[0] == 'N 0' and news[1].startswith('N 1 |SAR W1 ') and news[2] == 'N 0', news
    # heat alone (night, no boxes) needs 4 frames; a warm tile under a colour box isn't counted again
    fw.cmd(cfg_line(CFG))
    for k in range(3):
        out = fw.cmd(f'Z {lat0} {lon0} 30000 0 {0x80000000 | k} {k * 100} ' +
                     tiles_words(warm=[(9, 5, 5, 27315 + 3200, 6)]), until='N ')
        assert out[-1] == 'N 0', out
    out = fw.cmd(f'Z {lat0} {lon0} 30000 0 {0x80000003} 300 ' + tiles_words(warm=[(9, 5, 5, 27315 + 3200, 6)]),
                 until='N ')
    assert out[-1].startswith('N 1 |SAR T1 ') and out[-1].endswith('32C'), out
    # a big warm area (a sunny roof) is not a person
    fw.cmd(cfg_line(CFG))
    for k in range(6):
        out = fw.cmd(f'Z {lat0} {lon0} 30000 0 {0x80000000 | k} {k * 100} ' +
                     tiles_words(warm=[(20, 5, 5, 27315 + 3500, 200)]), until='N ')
        assert out[-1] == 'N 0', out
    fw.cmd(cfg_line(CFG))
    fw.cmd(f'B {lat0} {lon0} 30000 0 1 0 1 200 78 58 82 62', until='N ')    # a box at the centre
    t = (60 // 15) * 8 + 80 // 20
    out = fw.cmd(f'Z {lat0} {lon0} 30000 0 {0x80000001} 50 ' + tiles_words(warm=[(t, 1, 1, 27315 + 3300, 8)]),
                 until='N ')
    fs = finds(fw)
    assert [f[1] for f in fs] == ['W'], f'heat under a colour box should join its find: {fs}'
    # one frame counts a find once, however many hits land on it
    fw.cmd(cfg_line(CFG))
    for k in range(2):
        out = fw.cmd(f'B {lat0} {lon0} 30000 0 {k + 1} {k * 200} 3 200 78 58 82 62 190 79 58 83 62 180 77 59 81 63',
                     until='N ')
        assert out[-1] == 'N 0', out
    out = fw.cmd(f'B {lat0} {lon0} 30000 0 3 400 1 200 78 58 82 62', until='N ')
    assert out[-1].startswith('N 1'), out
    # no position fix past the horizon: counted, no find
    fw.cmd(cfg_line(dict(CFG, pitch=500)))
    fw.cmd(f'B {lat0} {lon0} 30000 0 1 0 1 200 78 0 82 4', until='N ')
    out = fw.cmd('L', until='end')
    assert out[-1] == 'end 0 1 0 0', out
    # the table: 16 slots; the 17th find pushes out the oldest unconfirmed one, never an alerted one
    fw.cmd(cfg_line(dict(CFG, need=8)))
    st = 1
    for k in range(3):                                   # find 1, alerted
        fw.cmd(f'B {lat0} {lon0} 30000 0 {st} {st} 1 200 78 58 82 62', until='N ')
        st += 1
    for j in range(16):                                  # 16 more, 50 m apart, seen once each
        fw.cmd(f'B {lat0 + (j + 1) * 4500} {lon0} 30000 0 {st} {st} 1 200 78 58 82 62', until='N ')
        st += 1
    fs = finds(fw)
    ids = sorted(int(f[0]) for f in fs)
    assert len(fs) == 16 and 1 in ids and 2 not in ids, ids
    print('sarcore: warm, heat-only, roof, double count, horizon and table-full cases ok')


# ---------------------------------------------------------------------------- fusion
def box_at(la, lo, alt, hdg, tlat, tlon, score=200):
    """A colour box (4 x 6 px) on a ground point, or None if it is out of the picture"""
    px = pix_of(la, lo, alt, hdg, 50, tlat, tlon)
    if px is None:
        return None
    x0, y0 = int(px[0] / 2) - 2, int(px[1] / 2) - 3
    return f'{score} {max(0, x0)} {max(0, y0)} {min(159, x0 + 4)} {min(119, y0 + 6)}'


def spot_at(la, lo, alt, hdg, tlat, tlon, n=4):
    """A warm-spot tile entry (body heat, n pixels) on a ground point, or None"""
    px = pix_of(la, lo, alt, hdg, 57, tlat, tlon)
    if px is None:
        return None
    x, y = int(px[0] / 2), int(px[1] / 2)
    return ((y // 15) * 8 + x // 20, x % 20, y % 15, 27315 + 3100, n)


def test_fusion(fw, rng, n=3000):
    """The two cameras matched on the map (fw/sarcore.h sar_th_vote): geo_unproject undoes
    geo_project; a warm spot seen from where the drone was for its frame matches a colour box
    seen 0.4 s and 4 m later; a colour box on cool, empty ground counts little; on warm ground,
    too high, or with no recent thermal frame thermal has no vote; a spot 6 m away isn't the
    same person; heat and colour sightings add up on one find."""
    lat0, lon0 = 374219983, -1220840000
    # geo_unproject(geo_project(pixel)) is the pixel again, any tilt and heading
    worst = 0
    for _ in range(n):
        alt = rng.randint(5000, 120000)
        hdg = rng.randrange(36000)
        pitch = rng.choice([9000, rng.randint(3000, 9000)])
        tq = rng.choice([G.tan_half_q14(50), G.tan_half_q14(57)])
        la = lat0 + rng.randint(-10**6, 10**6) * rng.choice([1, 100])
        u2, v2 = rng.randint(0, 319), rng.randint(0, 239)
        ok, tlat, tlon = map(int, fw.cmd(f'G {la} {lon0} {alt} {hdg} {pitch} {tq} {u2} {v2}')[-1].split())
        if not ok:
            continue
        ok, uu, vv = map(int, fw.cmd(f'Q {la} {lon0} {alt} {hdg} {pitch} {tq} {tlat} {tlon}')[-1].split())
        # ~1 mm of rounding in the ground point is a fraction of a pixel, unless the ray is
        # nearly level (GEO_MAX_RANGE 10: a pixel there spans metres, the rounding too)
        if ok:
            worst = max(worst, abs(uu - u2), abs(vv - v2))
        else:
            assert u2 in (0, 319) or v2 in (0, 239), (u2, v2)        # only at the very edge
    assert worst <= 2, worst
    for q in (f'Q {lat0} {lon0} 40000 0 9000 {G.tan_half_q14(57)} {lat0 + 40000} {lon0}',   # 445 m away
              f'Q {lat0} {lon0} 40000 0 4500 {G.tan_half_q14(57)} {lat0 - 900} {lon0}'):    # behind a forward tilt
        assert fw.cmd(q)[-1].startswith('0 '), q

    alt, mm = 40.0, 40000
    per = round(1.0 / G.M_PER_E7_LAT)                   # 1e-7 degrees per metre north
    person = (lat0 + 5 * per, lon0 + 400)

    def run(cfgd, frames, thermal, gap_ms=400, speed=10.0, alt_m=alt, spot_m=0.0, tiles_band=None):
        """thermal frame at t, colour frame at t + gap_ms (drone flying north at speed);
        returns the news lines of the colour frames, and the L listing"""
        fw.cmd(cfg_line(cfgd))
        out = []
        for k in range(frames):
            t = k * 1000
            la = lat0 + round(speed * t / 1000 * per)
            if thermal:
                sp = spot_at(la, lon0, alt_m, 0, person[0] + round(spot_m * per), person[1])
                warm = [sp] if sp else []
                w = tiles_words(warm=warm)
                if tiles_band is not None:                # the whole picture at this band count
                    w = ' '.join(f'{(int(x, 16) & ~0x1FF) | tiles_band:x}' if i & 1 else x
                                 for i, x in enumerate(w.split()))
                z = fw.cmd(f'Z {la} {lon0} {round(alt_m * 1000)} 0 {0x80000000 | k} {t} {w}', until='N ')[-1]
            la2 = lat0 + round(speed * (t + gap_ms) / 1000 * per)
            b = box_at(la2, lon0, alt_m, 0, *person)
            c = fw.cmd(f'B {la2} {lon0} {round(alt_m * 1000)} 0 {k + 1} {t + gap_ms} 1 {b}', until='N ')[-1]
            out.append(c if not thermal or z == 'N 0' else z)   # the frame's alert, either camera's
        return out, fw.cmd('L', until='end')

    # seen by both, 0.4 s (4 m of flight) apart: matched, and confirmed in the 2nd second
    # (3 heat-only + 6 + 3 = 12)
    out, l = run(CFG, 2, True)
    assert out[0] == 'N 0' and out[1].startswith('N 1 |SAR W'), out
    assert l[-1].split()[3:] == ['2', '0'], l                         # 2 matched, 0 cold
    # the same with the colour frame first: the spot comes 0.4 s after the box
    fw.cmd(cfg_line(CFG))
    la = lat0
    fw.cmd(f'B {la} {lon0} {mm} 0 1 0 1 {box_at(la, lon0, alt, 0, *person)}', until='N ')
    la = lat0 + 4 * per
    sp = spot_at(la, lon0, alt, 0, *person)
    fw.cmd(f'Z {la} {lon0} {mm} 0 {0x80000001} 400 {tiles_words(warm=[sp])}', until='N ')
    fs = finds(fw)
    assert [f[1] for f in fs] == ['W'], fs
    # a spot 6 m from the box is someone (something) else: the box is on cool ground, 'C'
    out, l = run(CFG, 6, True, spot_m=6.0, speed=2.0)
    assert l[-1].split()[3:] == ['0', '6'], l
    # cool, empty ground: 2 points a frame, the alert on the 6th colour frame, not the 3rd
    out, l = run(CFG, 6, True, spot_m=500.0, speed=2.0)
    assert out[:5] == ['N 0'] * 5 and out[5].startswith('N 1 |SAR P'), out
    # warm ground everywhere (a sunny day: 200 body-band pixels in every tile): thermal has no
    # vote, 3 colour frames as without it
    out, l = run(CFG, 3, True, tiles_band=200, speed=2.0)
    assert out[2].startswith('N 1 |SAR P') and l[-1].split()[3:] == ['0', '0'], (out, l)
    # too high for the Lepton to see a person (60 m > 50 m): no vote either
    out, l = run(CFG, 3, True, spot_m=500.0, alt_m=60.0, speed=2.0)
    assert out[2].startswith('N 1 |SAR P') and l[-1].split()[3:] == ['0', '0'], (out, l)
    # the thermal frame 0.7 s old (> spot_ms): no vote
    out, l = run(CFG, 3, True, gap_ms=700, spot_m=500.0, speed=2.0)
    assert out[2].startswith('N 1 |SAR P') and l[-1].split()[3:] == ['0', '0'], (out, l)
    # no thermal camera at all: as before, 3 sightings
    out, l = run(CFG, 3, False, speed=2.0)
    assert out[:2] == ['N 0'] * 2 and out[2].startswith('N 1 |SAR P'), out
    # one frame's strongest sighting counts: a cold box and a warm one on the same find -> 6
    fw.cmd(cfg_line(CFG))
    sp = spot_at(lat0, lon0, alt, 0, *person)
    fw.cmd(f'Z {lat0} {lon0} {mm} 0 {0x80000001} 0 {tiles_words(warm=[sp])}', until='N ')
    far = (person[0] + 7 * per, person[1])            # same find (10 m gate), cool ground
    fw.cmd(f'B {lat0} {lon0} {mm} 0 1 100 2 {box_at(lat0, lon0, alt, 0, *far)} '
           f'{box_at(lat0, lon0, alt, 0, *person)}', until='N ')
    out = fw.cmd('L', until='end')
    assert len([x for x in out if x.startswith('f ')]) == 1 and out[-1].split()[3:] == ['1', '1'], out
    # by day heat alone never alerts: with an alert's worth of points (4 frames) it is an 'H'
    # candidate, once (fw/sar.c sends it as a notice, not spoken)
    fw.cmd(cfg_line(CFG))
    fw.cmd('D 0')
    sp = spot_at(lat0, lon0, alt, 0, *person)
    for k in range(8):
        out = fw.cmd(f'Z {lat0} {lon0} {mm} 0 {0x80000000 | k} {k * 100} {tiles_words(warm=[sp])}', until='N ')
        if k == 3:
            assert out[-1].startswith('N 1 |SAR H1 ') and out[-1].endswith('C'), out
        else:
            assert out[-1] == 'N 0', out
    fs = finds(fw)
    assert [(f[1], f[6]) for f in fs] == [('T', '2')], fs                # heat only, a candidate
    # ... and a colour box landing on the warm spot makes it an alert: the heat counts now
    out = fw.cmd(f'B {lat0} {lon0} {mm} 0 1 800 1 {box_at(lat0, lon0, alt, 0, *person)}', until='N ')
    assert out[-1].startswith('N 1 |SAR W1 '), out
    for k in range(8, 10):
        out = fw.cmd(f'Z {lat0} {lon0} {mm} 0 {0x80000000 | k} {k * 100} {tiles_words(warm=[sp])}', until='N ')
        assert out[-1] == 'N 0', out                                  # alerted once
    # by day a colour box 7 m off (in the 10 m gate, not on the spot) doesn't unlock the heat:
    # no alert, only the candidate
    fw.cmd(cfg_line(CFG))
    fw.cmd('D 0')
    off = (person[0] + 7 * per, person[1])
    out = fw.cmd(f'B {lat0} {lon0} {mm} 0 1 0 1 {box_at(lat0, lon0, alt, 0, *off)}', until='N ')   # starts a find
    news = []
    for k in range(8):
        out = fw.cmd(f'Z {lat0} {lon0} {mm} 0 {0x80000000 | k} {k * 100 + 50} {tiles_words(warm=[sp])}', until='N ')
        news += out[-1].split(' |')[1:]
    assert len(news) == 1 and news[0].startswith('SAR H'), news
    fs = finds(fw)
    assert len(fs) == 1 and fs[0][1] == 'W' and fs[0][6] == '2', fs     # both saw it, no alert
    # by day heat-only finds are the first out of a full table: 16 warm rocks seen after a
    # colour box (unconfirmed) push each other out, never the colour find
    fw.cmd(cfg_line(CFG))
    fw.cmd('D 0')
    fw.cmd(f'B {lat0} {lon0} {mm} 0 1 0 1 {box_at(lat0, lon0, alt, 0, *person)}', until='N ')
    for j in range(20):
        la = lat0 + (j + 1) * 50 * per                                 # 50 m apart, seen once each
        r = spot_at(la, lon0, alt, 0, la, lon0)
        fw.cmd(f'Z {la} {lon0} {mm} 0 {0x80000000 | j} {100 + j * 100} {tiles_words(warm=[r])}', until='N ')
    fs = finds(fw)
    assert len(fs) == 16 and '1' in [f[0] for f in fs], fs
    # by day a thermal frame with no vote (9 warm spots: warm ground) makes no sightings at all
    fw.cmd(cfg_line(CFG))
    fw.cmd('D 0')
    spots9 = [sp] + [(t, 5, 5, 27315 + 3100, 4) for t in (0, 7, 56, 63, 2, 5, 58, 61)]
    for k in range(6):
        out = fw.cmd(f'Z {lat0} {lon0} {mm} 0 {0x80000000 | k} {k * 100} {tiles_words(warm=spots9)}', until='N ')
        assert out[-1] == 'N 0', out
    assert finds(fw) == [], finds(fw)
    # a thermal frame with 9 warm spots (> spot_max 8: a hot day) has no vote
    fw.cmd(cfg_line(CFG))
    spots = [sp] + [(t, 5, 5, 27315 + 3100, 4) for t in (0, 7, 56, 63, 2, 5, 58, 61)]
    fw.cmd(f'Z {lat0} {lon0} {mm} 0 {0x80000001} 0 {tiles_words(warm=spots)}', until='N ')
    fw.cmd(f'B {lat0} {lon0} {mm} 0 1 100 1 {box_at(lat0, lon0, alt, 0, *person)}', until='N ')
    out = fw.cmd('L', until='end')
    assert out[-1].split()[3:] == ['0', '0'], out
    # boresight: the thermal camera aimed 5 degrees forward shows everything 26 half pixels low
    # (tan 5 / tan 28.5 * 160): 3.5 m off at 40 m, outside the 3 m gate, so no match and the
    # box is on 'cool' ground. The firmware measures the offset from box-to-spot pairs within
    # 10 m; set, the same frames match.
    def misaimed(dv_set):
        fw.cmd(cfg_line(dict(CFG, dv=dv_set)))
        for k in range(6):
            la = lat0 + k * per
            q = pix_of(la, lon0, alt, 0, 57, *person)
            x, y = int(q[0] / 2), int((q[1] + 26) / 2)
            w = tiles_words(warm=[((y // 15) * 8 + x // 20, x % 20, y % 15, 27315 + 3100, 4)])
            fw.cmd(f'Z {la} {lon0} {mm} 0 {0x80000000 | k} {k * 200} {w}', until='N ')
            fw.cmd(f'B {la} {lon0} {mm} 0 {k + 1} {k * 200 + 100} 1 {box_at(la, lon0, alt, 0, *person)}', until='N ')
        return fw.cmd('L', until='end')[-1].split()[3:], fw.cmd('J')[-1].split()
    m, j = misaimed(0)
    assert m == ['0', '6'] and j[1] == '6' and abs(int(j[2])) <= 2 and abs(int(j[3]) - 26) <= 3, (m, j)
    m, j2 = misaimed(int(j[3]))
    assert m == ['6', '0'] and abs(int(j2[3]) - int(j[3])) <= 3, (m, j2)
    print(f'fusion: unproject within {worst} half pixels of {n} projections; matched across 4 m of flight; '
          'cool ground 6 frames, warm ground / too high / stale / no thermal 3; one vote per frame; '
          'by day heat alone is an H candidate until a colour box lands on its spot, and leaves a full table first; a crowded thermal frame has no vote; '
          f'a 5-degree boresight error measured as dv {j[3]} and corrected')


# ---------------------------------------------------------------------------- zoom scan
def zoom_tile_of(z, col, row):
    """fw/zoom.h's serpentine: the tile index of a column and row"""
    return row * z + (z - 1 - col if row & 1 else col)


def test_zoom(fw, rng, n=600):
    """fw/zoom.h's windows tile the sensor exactly, the sweep only steps to a neighbour, and a
    person seen in a zoomed tile is geotagged where they really are, closer than at zoom 1."""
    for z in (1, 2, 4):
        seen = set()
        prev = None
        for i in range(z * z):
            k = fw.cmd(f'K {z} {i}')[-1].split()
            vz, ox, oy, first = map(int, k[1:5])
            rg = {int(a, 16): int(b, 16) for a, b in (t.split('=') for t in k[5:])}
            hs, he = rg[0x17] << 3 | rg[0x32] & 7, rg[0x18] << 3 | rg[0x32] >> 3 & 7
            vs, ve = rg[0x19] << 2 | rg[0x03] & 3, rg[0x1A] << 2 | rg[0x03] >> 2 & 3
            assert rg[0x32] & 0xC0 == 0x80 and rg[0x03] & 0xF0 == 0, rg
            x, y, w, h = (hs - 158) % 784, vs - 10, (he - hs) % 784, ve - vs
            assert (w, h) == (640 // z + 8, 480 // z + 4), (z, i, w, h)    # the tile and the margin
            assert (ox, oy) == (x // 4, y // 4) and vz == z and first == (i == 0), (z, i, ox, oy, x, y)
            seen.add((x, y))
            if prev:
                assert abs(x - prev[0]) + abs(y - prev[1]) in (640 // z, 480 // z), f'zoom {z}: tile {i} jumps'
            prev = (x, y)
        assert seen == {(c * 640 // z, r * 480 // z) for c in range(z) for r in range(z)}, (z, seen)
    # geotags: a random person under the drone, seen whole (zoom 1) and in its zoomed tile
    lat0, lon0 = 374219983, -1220840000
    err = {1: [], 2: [], 4: []}
    for _ in range(n):
        fw.cmd(cfg_line(dict(CFG, need=4)))
        alt, hdg = rng.uniform(20, 60), rng.randrange(360)
        half = alt * math.tan(math.radians(25)) * 0.9
        de, dn = rng.uniform(-half, half), rng.uniform(-half * 0.75, half * 0.75)
        tlat = lat0 + round(dn / G.M_PER_E7_LAT)
        tlon = lon0 + round(de / (G.M_PER_E7_LAT * math.cos(math.radians(lat0 / 1e7))))
        px = pix_of(lat0, lon0, alt, hdg, 50, tlat, tlon)
        if px is None:
            continue
        u, v = px[0] / 2, px[1] / 2                      # whole-view pixels
        for z in (1, 2, 4):
            tw, th = 160 // z, 120 // z
            col, row = min(int(u // tw), z - 1), min(int(v // th), z - 1)
            i = zoom_tile_of(z, col, row)
            tx, ty = (u - col * tw) * z, (v - row * th) * z
            bx, by = 2 * z, 4 * z                         # a person 4 x 8 whole-view pixels
            x0, y0, x1, y1 = round(tx) - bx, round(ty) - by, round(tx) + bx, round(ty) + by
            if x0 < 0 or y0 < 0 or x1 > 159 or y1 > 119:
                continue                                  # cut by the tile's edge: centre moved
            out = fw.cmd(f'V {z} {i} {lat0} {lon0} {round(alt * 1000)} {hdg * 100} {z} 0 1 200 {x0} {y0} {x1} {y1}',
                         until='N ')[-1]
            assert out.startswith('N 1 |SAR P'), (z, i, out)
            p = out.split('|')[1].split()
            err[z].append(G.dist_m(float(p[2]), float(p[3]), tlat / 1e7, tlon / 1e7))
            fw.cmd(cfg_line(dict(CFG, need=4)))
    for z in (1, 2, 4):
        e = sorted(err[z])
        assert len(e) > n // 3, (z, len(e))
        assert e[-1] < 0.12 * 60 / 40 + 0.2, (z, e[-1])       # half a whole-view pixel at 60 m, and change
    m = {z: sum(err[z]) / len(err[z]) for z in err}
    # zoom 2 and 4 are both limited by geo_project's half-pixel input (6 cm at 40 m), far
    # finer than GPS; what matters is that they are no worse than the whole view
    assert m[2] < m[1] and m[4] < m[1], m
    print('zoom: windows tile the sensor, the sweep steps to neighbours; geotag error (mean, max): ' +
          ', '.join(f'zoom {z} {m[z]:.2f} m {max(err[z]):.2f} m' for z in (1, 2, 4)))


# ---------------------------------------------------------------------------- voice
def test_voice(fw, rng):
    sys.path.insert(0, os.path.join(ROOT, 'voice', 'model'))
    import vdmodel as V
    # the notch plan and lag mask, bit for bit
    for i in range(4000):
        base = rng.choice([0, rng.randint(1, 600), rng.randint(2000, 9000), rng.randint(9000, 65535),
                           rng.randint(60000, 2**31 - 1), -rng.randint(1, 2**31)])   # bad reports
        rpm = [max(-2**31, min(2**31 - 1, int(base * (1 + rng.uniform(-0.03, 0.03))))) if rng.random() < 0.9 else 0
               for _ in range(4)]
        if rng.random() < 0.2:
            rpm = [base] * 4
        en, cs, _ = V.plan_notches(rpm)
        lm = V.plan_lagmask(rpm)
        got = [int(x) for x in fw.cmd('P ' + ' '.join(map(str, rpm)))[0].split()[1:]]
        want = [en] + cs + [(lm >> (32 * w)) & 0xFFFFFFFF for w in range(4)]
        assert got == want, f'{rpm}: {got} != {want}'
    # hover: the 16 notches land on the blade-pass harmonics within a fraction of a hertz
    en, cs, fs = V.plan_notches([5400, 5300, 5500, 5450])
    assert en == 0xFFFF
    for c, f16 in zip(cs, fs):
        f = math.acos(c / 2 / 16384) * V.FS / (2 * math.pi)
        assert abs(f - f16 / 16) < 1.0, (f, f16 / 16)
    # each beam's ground point: straight below, or 40 degrees out along the beam's bearing
    lat0, lon0 = 374219983, -1220840000
    for i in range(400):
        b, alt, hdg = rng.randrange(9), rng.randint(2000, 120000), rng.randrange(36000)
        ok, lat, lon = map(int, fw.cmd(f'Y {b} {lat0} {lon0} {alt} {hdg}')[0].split())
        assert ok
        d = alt / 1000 * (math.tan(math.radians(40)) if b else 0)
        brg = math.radians(hdg / 100 + 45 * (b - 1))
        n, e = d * math.cos(brg), d * math.sin(brg)
        wlat = lat0 + n / G.M_PER_E7_LAT
        wlon = lon0 + e / (G.M_PER_E7_LAT * math.cos(math.radians(lat0 / 1e7)))
        err = G.dist_m(lat / 1e7, lon / 1e7, wlat / 1e7, wlon / 1e7)
        assert err < 0.05 + 0.002 * alt / 1000, (b, alt, hdg, err)
    assert fw.cmd(f'Y 3 {lat0} {lon0} 0 0')[0].split()[0] == '0'          # on the ground: no fix
    # ESC_STATUS (PX4) and ESC_TELEMETRY_1_TO_4 (ArduPilot) parse, full length, right fields
    frames = [ML.encode(291, dict(time_usec=123456789, rpm0=5400, rpm1=-5300, rpm2=5500, rpm3=0,
                                  index=0), sysid=1, compid=1),
              ML.encode(11030, dict(rpm0=5400, rpm1=5300, rpm2=5500, rpm3=5450, temperature3=41),
                        sysid=1, compid=1, truncate=False)]
    try:
        from pymavlink.dialects.v20 import ardupilotmega as am
        m = am.MAVLink(None, srcSystem=1, srcComponent=1)
        frames.append(bytes(am.MAVLink_esc_telemetry_1_to_4_message(
            [1, 2, 3, 4], [1600] * 4, [0] * 4, [0] * 4, [6000, 6100, 6200, 6300], [9] * 4).pack(m)))
    except ImportError:
        pass
    st = b''.join(frames)
    out = [l.split() for l in fw.cmd(f'R {len(st)} ' + st.hex(), until='E ') if l.startswith('M ')]
    assert [(int(x[1]), int(x[4])) for x in out] == [(291, 57), (11030, 44)] + [(11030, 44)] * (len(frames) - 2), out
    pay = [bytes(int(v, 16) for v in x[5:]) for x in out]
    assert struct.unpack_from('<4i', pay[0], 8) == (5400, -5300, 5500, 0) and pay[0][56] == 0
    assert struct.unpack_from('<4H', pay[1], 24) == (5400, 5300, 5500, 5450) and pay[1][43] == 41
    if len(pay) > 2:
        assert struct.unpack_from('<4H', pay[2], 24) == (6000, 6100, 6200, 6300)
    # sightings: a person shouting 25 m east of a drone 30 m up heading north is in beam 3
    # (90 degrees right, 40 degrees off: 25 m out); three sightings -> one 'V' alert
    fw.cmd(cfg_line(CFG))
    out = []
    for k in range(3):
        out += [l for l in fw.cmd(f'U 3 {10 + k} {lat0} {lon0} 30000 0 {k + 1} {1000 * k}')]
    news = [l for l in out if '|' in l]
    assert len(news) == 1 and out[-1].startswith('N 1 |SAR V1 '), out
    t = news[0].split('|')[1].split()
    assert t[4] == '75%', t                    # the last sighting's count, 12/16
    tl, tn = round(float(t[2]) * 1e7), round(float(t[3]) * 1e7)
    east = (tn - lon0) * G.M_PER_E7_LAT * math.cos(math.radians(lat0 / 1e7))
    assert abs(east - 30 * math.tan(math.radians(40))) < 0.5 and abs(tl - lat0) < 50, (east, tl)
    # a fourth from the next beam round, inside the 30 m gate: the same find, no new alert
    assert fw.cmd(f'U 4 8 {lat0} {lon0} 30000 0 4 4000')[-1] == 'N 0'
    # beam 99 / no altitude: no sighting
    assert fw.cmd(f'U 99 8 {lat0} {lon0} 30000 0 5 5000')[-1] == 'N 0'
    assert fw.cmd(f'U 1 8 {lat0} {lon0} 0 0 6 6000')[-1] == 'N 0'
    # one find, four sightings
    f = finds(fw)
    assert [x[1] for x in f] == ['V'] and int(f[0][4]) == 4, f
    # 100 m up, neighbouring beams meet the ground 64 m apart: the gate grows with altitude, so
    # a voice whose best beam hops between them is still one find (and one alert)
    fw.cmd(cfg_line(CFG))
    out = []
    for k in range(4):
        out += fw.cmd(f'U {1 + k % 2} 10 {lat0} {lon0} 100000 0 {k + 1} {1000 * k}')
    assert sum('|' in l for l in out) == 1, out
    f = finds(fw)
    assert [x[1] for x in f] == ['V'] and int(f[0][4]) == 4, f
    print('voice: notch plan and lag mask match the model (4000 RPM sets); beams geotag to '
          '<5 cm + 0.2 %; ESC messages parse; voices make one V find and alert once')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('-n', type=int, default=30000)
    a = ap.parse_args()
    rng = random.Random(a.seed)
    fw = Fw()
    test_geo(fw, rng, a.n)
    test_mavlink(fw, rng)
    test_sarcore(fw, rng)
    test_fusion(fw, rng)
    test_zoom(fw, rng)
    test_voice(fw, rng)
    print('all ok')


if __name__ == '__main__':
    main()

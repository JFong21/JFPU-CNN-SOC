"""The search-and-rescue payload on the detector SoC: the real fw/sar.c on the RV32I core,
rtl/sar_io.sv reading a model FLIR Lepton, and cocotb playing the flight controller on the
MAVLink serial pins (make -C dv sar_soc).

  test_sar_payload   one boot (the golden self-test first), then:
     - the payload says hello: a HEARTBEAT as a camera (type 30) from component 100
     - the flight controller's position (20 m up, heading east) and heartbeat go in; the
       thermal camera sees a fire and a warm person on cold ground. The fire must come out
       first as "SAR F1 <lat> <lon> 382C" after 2 frames, the person as "SAR T2 ... <t>C" after
       4, at exactly the place sar/geo.py's integer model puts the hottest pixel of each
       tile (the tile stats are sar/lepton.py's, which test_sar_io checks against the RTL)
     - the release: refused without the safety switch, refused with the drone disarmed,
       armed when everything holds; release -> ACK, "SAR DROP <lat> <lon>", the servo pulse
       goes 1000 -> 2000 us and closes by itself; a second release is refused (not armed);
       a broadcast release is ignored, and another drone's position doesn't move ours
     - strobe and siren on and off; thresholds changed by command land in the registers
     - an unknown command to the payload is UNSUPPORTED, one broadcast is ignored, one for
       another system too
  test_bench_detect  SW13 (bench mode, no camera): the golden frame from the frame RAM runs
                     through the detector as if the camera had sent it. A daylight picture: the
                     thermal scene's warm person is never an alert by heat alone (fw/sarcore.h's
                     day rule), only one 'H' candidate notice. Then, with the thermal camera given no vote (its scene is
                     another place), the people in the frame come out as P finds after 3 frames
  test_zoom_camera   SW12: a model OV7670 (dv/tb/ov7670_model.sv) whose world has the golden
                     frame's people, 2x enlarged, in its upper-left quarter, 40 m up. The firmware's
                     default 2x zoom sweeps the four 320x240 windows in serpentine order with
                     DECIM on; the people come out as finds exactly where fw/sarcore.h, run on
                     the PC with the boxes the integer model gives for each window, puts them.
                     Then zoom 4 by command: sixteen 160x120 windows, DECIM off; zoom 3 is DENIED
  test_voice         the flight controller reports the motors' RPM (ESC_STATUS): the firmware
                     sets the voice detector's notches and lag mask exactly as
                     voice/model/vdmodel.py plans them; then the mic ring hears the rotors and a
                     person calling for help 40 degrees off straight down (+MIC, played twice as
                     fast as real time into rtl/sar_io.sv's voice detector): one "SAR V1 <lat>
                     <lon> <n>%" alert, at the ground point of the beam the bit-exact model
                     hears the voice in (fw/voice.h's vd_ground, run on the PC)
  test_link_flood    (make -C dv sar_link, also with fw/hex/sar_poll.hex) the flight controller
                     sends back to back at the line rate (1 Mbaud here) - positions, heartbeats,
                     motor RPM (each costs the firmware ~2 ms of notch planning) and commands
                     that each want an ACK (half also a 66-byte STATUSTEXT) - while SW11|SW13 run the
                     detector on bench frames back to back. The interrupt-driven firmware must
                     take every byte (its "SAR link" statistics: received = sent, nothing lost,
                     no FIFO overrun) and answer every command; the polled one is only
                     measured. Both write their numbers to $LINK_JSON (guide 25)
"""
import os
import sys

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge, Timer, Lock

from fcov import cov

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, 'ml'))
from sar import lepton as L          # noqa: E402
from sar import geo as G             # noqa: E402
from sar import mavlink_lite as ML   # noqa: E402

MAV_DIV = 100                        # 1 Mbaud at 100 MHz (the bench's MAV_BAUD)
FLOOD_MS = int(os.environ.get('FLOOD_MS', '40'))   # test_link_flood: how long the line is saturated
SW_SIM, SW_BENCH, SW_CAM, SW_FAST = 1 << 15, 1 << 13, 1 << 12, 1 << 11
GREY = 114                           # the world's background
ZOOM_ALT = 40000                     # mm, test_zoom_camera's altitude
LAT0, LON0, ALT_MM, HDG_CD = 374219983, -1220840000, 20000, 9000
TH_PITCH, TH_TQ = 9000, 8896
FIRE_PX, PERSON_PX = (50, 37, 3), (128, 97, 2)     # each inside one tile


def scene():
    import numpy as np
    g = np.random.default_rng(21)
    return L.scene(g, people=[PERSON_PX], fires=[FIRE_PX], bg_c=12.0)


def world():
    """640x480 RGB888 for the model OV7670: grey, with the aerial golden frame's picture 2x
    enlarged (each pixel 2x2) in the upper-left quarter, so 2x zoom's tile 0 shows it exactly.
    (Upper left: from ZOOM_ALT that is 20 m from the thermal scene's warm person, too far for
    the two to merge into one find.)"""
    import numpy as np
    g = np.load(os.path.join(ROOT, 'golden', 'det_aerial_golden.npz'))['frame'].astype(np.int64)   # 3,120,160 = px >> 1
    w = np.full((480, 640, 3), GREY, np.int64)
    rgb = np.transpose(g, (1, 2, 0)) << 1
    w[:240, :320] = rgb.repeat(2, 0).repeat(2, 1)
    return w


def rgb565(w):
    return (w[..., 0] >> 3) << 11 | (w[..., 1] >> 2) << 5 | (w[..., 2] >> 3)


def cam_frame(w565, x, y, z):
    """what rtl/cam_dvp.sv writes to the frame RAM for zoom z's window at (x, y): int8 [3][120][160]"""
    import numpy as np
    win = w565[y:y + 480 // z, x:x + 640 // z]
    if z == 2:
        win = win[::2, ::2]
    elif z == 1:
        win = w565[::4, ::4]                          # QVGA (the model's 2x shrink), then DECIM
    r5, g6, b5 = win >> 11 & 31, win >> 5 & 63, win & 31
    return np.stack(((r5 << 2) | (r5 >> 3), (g6 << 1) | (g6 >> 5), (b5 << 2) | (b5 >> 3))).astype(np.int8)


def zoom_expected(z, sweeps):
    """The P alerts fw/sar.c must send: each tile's frame through the integer model and the
    firmware's decode, then fw/sarcore.h (compiled for the PC by fw/test_sar.py) with the same
    tiles in the same order -> [(lat, lon)]"""
    import importlib.util
    import det_export as dx
    import det_netdef as nd
    spec = importlib.util.spec_from_file_location('fw_test_sar', os.path.join(ROOT, 'fw', 'test_sar.py'))
    ts = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ts)
    import json
    q = dx.load_q(os.path.join(ROOT, 'ml', 'build', 'det_aerial_qparams.npz'))
    meta = json.load(open(os.path.join(ROOT, 'mem', 'det_aerial', 'meta.json')))
    t = nd.box_tables(meta['s_out'], meta['box_conf'])
    w565 = rgb565(world())
    boxes = []
    for i in range(z * z):
        r, c = i // z, i % z
        c = z - 1 - c if r & 1 else c
        boxes.append(nd.decode_int(dx.run_int(q, cam_frame(w565, c * 640 // z, r * 480 // z, z))[-1], t))
    fw = ts.Fw()
    fw.cmd(ts.cfg_line(ts.CFG))
    alerts, stamp = [], 1
    for _ in range(sweeps):
        for i in range(z * z):
            b = boxes[i]
            out = fw.cmd(f'V {z} {i} {LAT0} {LON0} {ZOOM_ALT} {HDG_CD} {stamp} {stamp * 100} {len(b)} ' +
                         ' '.join(' '.join(map(str, x)) for x in b), until='N ')[-1]
            stamp += 1
            alerts += [a.split() for a in out.split('|')[1:]]
    return [(float(a[2]), float(a[3])) for a in alerts], boxes


VOICE_RPM = [5400, 5300, 5500, 5450]


def voice_gen(out):
    """test_voice's mic samples (mic.hex) and what the model hears in them (voice.json): a
    person 40 degrees off straight down calling long "heeelp"s over the rotors. The first seed
    whose every speech frame points the same beam (so the alert's place is exact)."""
    import json
    sys.path[:0] = [os.path.join(ROOT, 'voice', 'model'), os.path.join(ROOT, 'beamformer', 'model')]
    import vdmodel as V
    import drone_scene as S
    en, cs, _ = V.plan_notches(VOICE_RPM)
    lm = V.plan_lagmask(VOICE_RPM)
    for seed in range(40, 80):
        sc = S.scene(2.0, voice_db=98, az=135, off=40, seed=seed, rotor_db=88, voice_start=0.15,
                     f0=(240, 320), dur=(0.6, 0.9), gap=(0.05, 0.12))
        m = V.run(sc['mic'], sched={0: (en, cs)}, cfg_at={0: (V.THR_DEF, V.RHO_DEF, V.K_DEF, V.RISE_DEF, lm)})
        heard = [i for i, f in enumerate(m['frames']) if f['det'] and f['sp']]
        beams = {m['frames'][i]['best'] for i in heard}
        if len(heard) >= 40 and len(beams) == 1:
            break
    else:
        raise RuntimeError('no scene with one direction')
    with open(os.path.join(out, 'mic.hex'), 'w') as fh:
        for row in sc['mic']:
            fh.write(' '.join('%04x' % (int(v) & 0xFFFF) for v in row) + '\n')
    json.dump(dict(seed=seed, beam=beams.pop(), heard=heard, en=en, cs=cs, lm=lm,
                   frames=len(m['frames'])), open(os.path.join(out, 'voice.json'), 'w'))


def gen(out):
    """dv/Makefile: python3 tests/test_sar_soc.py --gen DIR. One frame; the stream loops, so
    the camera shows it again and again (each loop is a new frame to the receiver)."""
    os.makedirs(out, exist_ok=True)
    voice_gen(out)
    with open(os.path.join(out, 'world.hex'), 'w') as fh:
        fh.write(''.join(f'{v:04x}\n' for v in rgb565(world()).ravel()))
    pk, sync = L.frame_packets(scene(), n_discard=2, repeats=1)
    L.stream_hex(pk, os.path.join(out, 'lep.hex'))
    with open(os.path.join(out, 'lep_sync.txt'), 'w') as fh:
        fh.write(''.join(f'{x}\n' for x in sync))


def expected_finds():
    """The two alerts the firmware must send for scene(), worked out independently."""
    f = scene()
    words = L.tile_stats(f, L.c_to_tl(27.0), L.c_to_tl(40.0), L.c_to_tl(100.0))
    out = []
    for t in range(64):
        mx, xy = words[2 * t] & 0xFFFF, words[2 * t]
        x, y = (xy >> 16) & 31, (xy >> 21) & 15
        band, fire = words[2 * t + 1] & 0x1FF, words[2 * t + 1] >> 16
        if fire >= 1:
            kind = 'F'
        elif 2 <= band <= 60:
            kind = 'T'
        else:
            continue
        u2, v2 = 2 * ((t & 7) * 20 + x) + 1, 2 * ((t >> 3) * 15 + y) + 1
        if kind == 'T' and not (L.c_to_tl(0) <= mx and (mx - 27315) // 100 <= 45):
            u2, v2 = 2 * ((t & 7) * 20) + 20, 2 * ((t >> 3) * 15) + 15
        ll = G.geo_int(LAT0, LON0, ALT_MM, HDG_CD, TH_PITCH, TH_TQ, u2, v2)
        out.append((kind, t, ll, int(G.tdiv(mx - 27315, 100))))
    return out


def deg(v):
    s = '-' if v < 0 else ''
    v = abs(v)
    return f'{s}{v // 10000000}.{v % 10000000:07d}'


class Fc:
    """The flight controller's end of the serial line, and a listener on the payload's."""

    def __init__(self, dut):
        self.dut = dut
        self.lock = Lock()
        self.parser = ML.Parser()
        self.got = []                      # (name, fields, sysid, compid, time ns)
        self.raw = 0
        self.seq = 0
        self.sent = 0                      # bytes put on the line
        dut.mav_rxd.value = 1
        cocotb.start_soon(self._listen())

    async def _listen(self):
        d = self.dut
        while True:
            await RisingEdge(d.clk)
            if d.mav_txd.value != 0:
                continue
            await ClockCycles(d.clk, MAV_DIV // 2)
            v = 0
            for i in range(8):
                await ClockCycles(d.clk, MAV_DIV)
                v |= int(d.mav_txd.value) << i
            await ClockCycles(d.clk, MAV_DIV)
            assert d.mav_txd.value == 1, 'stop bit'
            self.raw += 1
            t = cocotb.utils.get_sim_time('ns')
            for m in self.parser.feed(bytes([v])):
                self.got.append(m + (t,))

    async def send(self, msg_id, fields, compid=1, sysid=1):
        fr = ML.encode(msg_id, fields, seq=self.seq, sysid=sysid, compid=compid)
        self.seq += 1
        async with self.lock:
            self.sent += len(fr)
            for b in fr:
                for bit in [0] + [(b >> i) & 1 for i in range(8)] + [1]:
                    self.dut.mav_rxd.value = bit
                    await ClockCycles(self.dut.clk, MAV_DIV)

    async def heartbeat(self, armed):
        await self.send(0, dict(custom_mode=0, type=2, autopilot=3, base_mode=0x80 if armed else 0,
                                system_status=4 if armed else 3, mavlink_version=3))

    async def position(self, alt_mm=ALT_MM):
        await self.send(33, dict(time_boot_ms=1, lat=LAT0, lon=LON0, alt=alt_mm + 30000,
                                 relative_alt=alt_mm, hdg=HDG_CD))

    async def command(self, cmd, params=(), target=(1, 100), sysid=255, compid=190):
        p = list(params) + [0.0] * (7 - len(params))
        f = {f'param{i + 1}': float(v) for i, v in enumerate(p)}
        f.update(command=cmd, target_system=target[0], target_component=target[1])
        await self.send(76, f, compid=compid, sysid=sysid)

    def named(self, name, since=0):
        return [g for g in self.got[since:] if g[0] == name]

    async def wait(self, pred, ms, since=0, what=''):
        for _ in range(ms * 10):
            hit = [g for g in self.got[since:] if pred(g)]
            if hit:
                return hit[0]
            await Timer(100, 'us')
        raise AssertionError(f'no {what} within {ms} ms; got {[(g[0], g[1].get("text", g[1].get("command"))) for g in self.got[since:]]}')

    async def ack(self, cmd, since, ms=20):
        g = await self.wait(lambda g: g[0] == 'COMMAND_ACK' and g[1]['command'] == cmd, ms, since, f'ACK {cmd}')
        assert g[1]['target_system'] == 255 and g[1]['target_component'] == 190, g
        return g[1]['result']


async def boot(dut, sw):
    dut.mic_go.value = 0
    dut.mav_clr.value = 0
    dut.rst_n.value = 0
    dut.sw.value = sw
    dut.drop_safe.value = 0
    fc = Fc(dut)
    for _ in range(5):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    # the golden self-test first (SW15 ends it with a SCRATCH write)
    for _ in range(4000):
        await Timer(50, 'us')
        if int(dut.scratch.value) != 0:
            break
    assert int(dut.scratch.value) == 1, f'self-test: SCRATCH {int(dut.scratch.value):#x}'
    return fc


async def keep_flying(fc, armed, stop):
    """Position every 2 ms (the firmware's freshness limit is 1.5 s; this is just quick)."""
    while not stop[0]:
        await fc.position()
        if armed[0] is not None:
            await fc.heartbeat(armed[0])
        await Timer(2, 'ms')


def pwm_us(dut):
    return int(dut.pwm_width.value) // 100


async def pwm_after(dut, n=2):
    n0 = int(dut.pwm_n.value)
    while int(dut.pwm_n.value) < n0 + n:
        await Timer(100, 'us')
    return pwm_us(dut)


def sar_reg(dut, name):
    return int(getattr(dut, 'sar_' + name).value)        # the bench's taps into rtl/sar_io.sv


@cocotb.test()
async def test_sar_payload(dut):
    c = cov()
    want = expected_finds()
    assert [w[0] for w in want] == ['F', 'T'], want
    fc = await boot(dut, SW_SIM)
    # hello: the first heartbeat goes out at once
    hb = await fc.wait(lambda g: g[0] == 'HEARTBEAT', 20, what='heartbeat')
    assert hb[1]['type'] == 30 and hb[1]['autopilot'] == 8 and hb[3] == 100, hb
    c.hit('sar_soc:heartbeat')

    armed, stop = [False], [False]
    cocotb.start_soon(keep_flying(fc, armed, stop))
    # finds: the fire after 2 thermal frames, the person after 4
    texts = []
    for _ in range(600):
        await Timer(1, 'ms')
        texts = [g[1]['text'] for g in fc.named('STATUSTEXT') if g[1]['text'].startswith('SAR ') and
                 g[1]['text'][4] in 'FT']
        if len(texts) >= 2:
            break
    exp = [f'SAR {k}{i + 1} {deg(ll[0])} {deg(ll[1])} {t}C' for i, (k, _, ll, t) in enumerate(want)]
    assert texts == exp, f'{texts} != {exp}'
    sev = [g[1]['severity'] for g in fc.named('STATUSTEXT') if g[1]['text'] in exp]
    assert sev == [2, 2], sev
    assert want[0][3] == 382                     # a saturated Lepton pixel: 655.35 K
    # the 7-seg: thermal frames (upper 4 digits) and 2 alerts
    for _ in range(150):                         # the display refreshes every 100 ms
        seg = int(dut.seg7.value)
        if seg & 0xFFFF == 0x0002:
            break
        await Timer(1, 'ms')
    assert seg & 0xFFFF == 0x0002 and seg >> 16 >= 4, f'{seg:#x}'
    leds = int(dut.leds.value)
    assert leds & 0x8005 == 0x8005, f'LEDs {leds:#x}: self-test, position, thermal'
    c.hit('sar_soc:finds')
    cocotb.log.info('finds: ' + ' | '.join(texts))

    # the release: the safety switch off -> refused
    n = len(fc.got)
    await fc.command(31010, (1,))
    assert await fc.ack(31010, n) == 2
    assert any('safety switch' in g[1]['text'] for g in fc.named('STATUSTEXT', n))
    # switch on, drone disarmed -> refused
    dut.drop_safe.value = 1
    await Timer(1, 'ms')
    n = len(fc.got)
    await fc.command(31010, (1,))
    assert await fc.ack(31010, n) == 2
    assert sar_reg(dut, 'drop_state') == 0
    # armed and flying at 20 m -> armed
    armed[0] = True
    await Timer(5, 'ms')
    n = len(fc.got)
    await fc.command(31010, (1,))
    assert await fc.ack(31010, n) == 0
    assert sar_reg(dut, 'drop_state') == 1
    for _ in range(300):                         # LEDs refresh every 100 ms
        if int(dut.leds.value) & 0x32 == 0x32:
            break
        await Timer(1, 'ms')
    assert int(dut.leds.value) & 0x32 == 0x32, f'LEDs {int(dut.leds.value):#x}: drone armed, release armed, switch'
    assert await pwm_after(dut) == 1000, 'hook still closed while armed'
    c.hit('sar_soc:arm')
    # a broadcast release is ignored, and another drone's position (forwarded by the autopilot)
    # must not move ours: the drop report still says where we are
    n = len(fc.got)
    await fc.command(211, (1, 0), target=(1, 0))
    await fc.command(211, (1, 0), target=(0, 0))
    await Timer(3, 'ms')
    assert not fc.named('COMMAND_ACK', n) and pwm_us(dut) == 1000
    await fc.send(33, dict(time_boot_ms=1, lat=LAT0 + 100000, lon=LON0, alt=50000, relative_alt=20000, hdg=0),
                  compid=1, sysid=2)
    await fc.send(0, dict(type=2, autopilot=3, base_mode=0, system_status=3, mavlink_version=3), compid=1, sysid=2)
    # release
    n = len(fc.got)
    await fc.command(211, (1, 0))
    assert await fc.ack(211, n) == 0
    t = await fc.wait(lambda g: g[0] == 'STATUSTEXT' and g[1]['text'].startswith('SAR DROP'), 20, n, 'drop text')
    assert t[1]['text'] == f'SAR DROP {deg(LAT0)} {deg(LON0)}', t
    assert await pwm_after(dut) == 2000, 'hook did not open'
    # open for 1.5 s / 100 = 15 ms, then it closes by itself and stays closed
    widths = []
    for _ in range(12):
        widths.append(await pwm_after(dut, 1))
    assert widths[-1] == 1000 and 2000 in widths, widths
    c.hit('sar_soc:drop')
    n = len(fc.got)
    await fc.command(211, (1, 0))
    assert await fc.ack(211, n) == 2
    assert any('not armed' in g[1]['text'] for g in fc.named('STATUSTEXT', n))
    # a release that never armed here is refused even with the switch on: done above. Arm, then
    # climb out of the 2-30 m window: release refused and the arming dropped
    n = len(fc.got)
    await fc.command(31010, (1,))
    assert await fc.ack(31010, n) == 0
    stop[0] = True
    await Timer(3, 'ms')
    await fc.position(alt_mm=45000)
    n = len(fc.got)
    await fc.command(211, (1, 0))
    assert await fc.ack(211, n) == 2
    assert await pwm_after(dut) == 1000
    assert sar_reg(dut, 'drop_state') == 0, 'still armed after a refused release'
    c.hit('sar_soc:drop_refused')

    # strobe and siren
    s0, h0 = int(dut.strobe_rises.value), int(dut.siren_edges.value)
    n = len(fc.got)
    await fc.command(31011, (3,))
    assert await fc.ack(31011, n) == 0
    await Timer(25, 'ms')                        # 2.5 s of beacon pattern at 100x
    s1, h1 = int(dut.strobe_rises.value), int(dut.siren_edges.value)
    assert s1 - s0 >= 3 and h1 - h0 > 100, (s1 - s0, h1 - h0)
    n = len(fc.got)
    await fc.command(31011, (0,))
    assert await fc.ack(31011, n) == 0
    await Timer(1, 'ms')
    s2, h2 = int(dut.strobe_rises.value), int(dut.siren_edges.value)
    await Timer(15, 'ms')
    assert (int(dut.strobe_rises.value), int(dut.siren_edges.value)) == (s2, h2), 'beacon still going'
    assert dut.strobe.value == 0 and dut.siren.value == 0
    c.hit('sar_soc:beacon')

    # thresholds: body band from 30 C, fire from 120 C
    n = len(fc.got)
    await fc.command(31012, (0, 30, 120))
    assert await fc.ack(31012, n) == 0
    assert sar_reg(dut, 'band_lo') == L.c_to_tl(30.0) and sar_reg(dut, 'band_hi') == L.c_to_tl(40.0)
    assert sar_reg(dut, 'fire_thr') == L.c_to_tl(120.0)
    c.hit('sar_soc:config')

    # commands that aren't ours
    n = len(fc.got)
    await fc.command(400, (1,))                        # ARM_DISARM to the camera: unsupported
    assert await fc.ack(400, n) == 3
    n = len(fc.got)
    await fc.command(400, (1,), target=(0, 0))         # a broadcast: not for the payload
    await fc.command(31011, (1,), target=(2, 0))       # another drone's
    await fc.command(31011, (1,), target=(1, 1))       # the autopilot's
    await Timer(10, 'ms')
    assert not fc.named('COMMAND_ACK', n), fc.named('COMMAND_ACK', n)
    assert int(dut.strobe.value) == 0
    c.hit('sar_soc:not_ours')
    c.save()


async def thermal_no_vote(fc):
    """The model Lepton's scene is somewhere else than the colour pictures (a fire and one warm
    person on cold ground): its cold ground would vote against every colour person
    (fw/sarcore.h, 'C': 2 points a frame instead of 4). A body band from -20 C puts the whole
    thermal picture in it, as on a hot day: no tile is cool ground and there are no warm
    spots, so the thermal camera has no vote and colour finds come as without it."""
    # While the firmware sets the camera up (~100 ms of SCCB writes) it doesn't read MAVLink, and
    # the flight controller's positions fill its 1 KB receive ring: a command sent then can be
    # dropped with the overflow (counted as lost). Like a ground station, send again until ACKed.
    for _ in range(5):
        n = len(fc.got)
        await fc.command(31012, (0, -20))
        try:
            assert await fc.ack(31012, n, ms=100) == 0
            return
        except AssertionError as e:
            if 'no ACK' not in str(e):
                raise
    raise AssertionError('31012 never ACKed')


@cocotb.test()
async def test_bench_detect(dut):
    c = cov()
    fc = await boot(dut, SW_SIM | SW_BENCH)
    armed, stop = [False], [False]
    cocotb.start_soon(keep_flying(fc, armed, stop))
    # by day (the bench frame is a daylight picture: fw/sar.c light_update) heat alone never
    # alerts: the warm person test_sar_payload sees as "SAR T2" after 4 thermal frames comes
    # here only as an 'H' candidate, a NOTICE (severity 5) the GCS maps but doesn't read out
    for _ in range(1200):
        await Timer(1, 'ms')
        if int(dut.seg7.value) >> 16 >= 0x9:             # 9 thermal frames (BCD)
            break
    assert int(dut.seg7.value) >> 16 >= 0x6, f'{int(dut.seg7.value):#x}'
    heat = [g[1]['text'] for g in fc.named('STATUSTEXT') if g[1]['text'][:5] == 'SAR T']
    assert not heat, heat
    cand = [g[1] for g in fc.named('STATUSTEXT') if g[1]['text'][:5] == 'SAR H']
    assert len(cand) == 1 and cand[0]['severity'] == 5 and cand[0]['text'].endswith('C'), cand
    c.hit('sar_soc:day_no_heat_alone')
    await thermal_no_vote(fc)
    texts = []
    for _ in range(80):
        await Timer(50, 'ms')
        texts = [g[1]['text'] for g in fc.named('STATUSTEXT') if g[1]['text'].startswith('SAR P') or
                 g[1]['text'].startswith('SAR W')]
        if texts:
            break
    assert texts, f'no person find in bench mode; got {[g[1] for g in fc.named("STATUSTEXT")]}'
    cocotb.log.info('bench: ' + ' | '.join(texts))
    c.hit('sar_soc:bench')
    c.save()




async def windows_seen(dut, n):
    """the model camera's next n frames: (vga, x, y, w, h, DECIM) at each frame's start"""
    out = []
    f = int(dut.cam_frames.value)
    while len(out) < n:
        await Timer(200, 'us')
        g = int(dut.cam_frames.value)
        if g != f:
            f = g
            out.append((int(dut.cam_vga.value), int(dut.cam_x.value), int(dut.cam_y.value),
                        int(dut.cam_w.value), int(dut.cam_h.value), int(dut.cam_ctrl.value) >> 2 & 1))
    return out


def sweep_order(z):
    out = []
    for i in range(z * z):
        r, c = i // z, i % z
        c = z - 1 - c if r & 1 else c
        out.append((c * 640 // z, r * 480 // z))
    return out


def dedup(seq):
    return [x for k, x in enumerate(seq) if k == 0 or x != seq[k - 1]]


# (before test_zoom_camera: its camera frames overwrite the image memory, so a reboot after
# it fails the golden self-test, which infers on that memory)
@cocotb.test()
async def test_voice(dut):
    import json
    c = cov()
    import importlib.util
    spec = importlib.util.spec_from_file_location('fw_test_sar', os.path.join(ROOT, 'fw', 'test_sar.py'))
    ts = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ts)
    with open(os.environ['VOICE_JSON']) as f:
        want = json.load(f)
    assert want['beam'] == 4, want['beam']   # the scene's voice: azimuth 135, 40 degrees off: beam 1 + 135 / 45
    fc = await boot(dut, SW_SIM)
    armed, stop = [True], [False]
    cocotb.start_soon(keep_flying(fc, armed, stop))

    async def esc():
        while not stop[0]:
            await fc.send(291, dict(time_usec=1, rpm0=VOICE_RPM[0], rpm1=-VOICE_RPM[1], rpm2=VOICE_RPM[2],
                                    rpm3=VOICE_RPM[3], index=0))
            await Timer(5, 'ms')
    cocotb.start_soon(esc())
    # the notches and lag mask, as planned (rpm1 is negative: a motor turning the other way)
    for _ in range(100):
        await Timer(1, 'ms')
        if int(dut.vd_en.value) == want['en']:
            break
    assert int(dut.vd_en.value) == want['en'], f"NOTCH_EN {int(dut.vd_en.value):#x}"
    for k in range(16):
        assert (int(dut.vd_nc.value) >> (18 * k)) & 0x3FFFF == want['cs'][k] & 0x3FFFF, f'notch {k}'
    assert int(dut.vd_lmask.value) == want['lm'], 'lag mask'
    c.hit('sar_soc:voice_plan')
    # play the scene; the alert comes after three sightings 250 ms apart
    dut.mic_go.value = 1
    n0 = len(fc.got)
    g = await fc.wait(lambda g: g[0] == 'STATUSTEXT' and g[1]['text'].startswith('SAR V'), 1100, n0, 'voice alert')
    t = g[1]['text'].split()
    fw = ts.Fw()
    ok, lat, lon = map(int, fw.cmd(f"Y {want['beam']} {LAT0} {LON0} {ALT_MM} {HDG_CD}")[0].split())
    # (find ids count across kinds: the thermal scene's fire and heat finds come first)
    assert ok and t[1][0] == 'V' and t[2] == deg(lat) and t[3] == deg(lon), (t, deg(lat), deg(lon), want['beam'])
    assert t[4].endswith('%') and 18 <= int(t[4][:-1]) <= 100, t
    assert g[1]['severity'] == 2
    played = int(dut.mic_n.value)
    dut._log.info(f"voice alert {g[1]['text']!r} after {played} mic samples ({played / 48828:.2f} s of sound); "
                  f"beam {want['beam']}, seed {want['seed']}")
    stop[0] = True
    c.hit('sar_soc:voice_alert')
    c.save()


@cocotb.test()
async def test_zoom_camera(dut):
    c = cov()
    want, boxes = zoom_expected(2, 3)
    assert want and len(boxes[0]) >= 2 and not any(boxes[i] for i in (1, 2, 3)), boxes
    fc = await boot(dut, SW_SIM | SW_CAM)
    stop = [False]

    async def fly():
        while not stop[0]:
            await fc.heartbeat(False)                     # the firmware takes positions from its autopilot
            await fc.position(ZOOM_ALT)
            await Timer(2, 'ms')
    cocotb.start_soon(fly())
    # the default 2x zoom: 320x240 windows of the VGA sensor, DECIM on, in serpentine order
    for _ in range(200):                                  # the probe, QVGA, then VGA and a window
        await Timer(1, 'ms')
        if int(dut.cam_writes.value) >= 30:
            break
    assert int(dut.cam_writes.value) >= 30, f'SCCB writes seen: {int(dut.cam_writes.value)}'
    await windows_seen(dut, 1)                            # the frame the writes landed in
    await thermal_no_vote(fc)
    seen = await windows_seen(dut, 12)
    vga = [s for s in seen if s[0]]
    assert vga and all(s[3:] == (328, 244, 1) for s in vga), seen    # the tile and the margin
    order = dedup([s[1:3] for s in vga])
    sw = sweep_order(2)
    k = sw.index(order[0])
    assert len(order) >= 3 and order == [sw[(k + j) % 4] for j in range(len(order))], order
    c.hit('sar_soc:zoom2_sweep')
    # the people in the upper-left window come out as finds where sarcore.h puts them
    texts = []
    for _ in range(120):
        await Timer(5, 'ms')
        texts = [g[1]['text'] for g in fc.named('STATUSTEXT') if g[1]['text'][:5] in ('SAR P', 'SAR W')]
        if len(texts) >= len(want):
            break
    assert len(texts) == len(want), f'{texts} vs {want}'
    for t in texts:
        p = t.split()
        d = min(G.dist_m(float(p[2]), float(p[3]), la, lo) for la, lo in want)
        assert d < 0.05, f'{t}: {d:.2f} m from the PC model'
    cocotb.log.info('zoom 2 finds: ' + ' | '.join(texts))
    c.hit('sar_soc:zoom2_finds')
    # zoom 4 by command: sixteen 160x120 windows, DECIM off
    n = len(fc.got)
    await fc.command(31012, (0, 0, 0, 4))
    assert await fc.ack(31012, n) == 0
    seen = []
    for _ in range(12):                                   # until a whole sweep, ~5 frames a tile
        seen += await windows_seen(dut, 10)
        if len(set(s[1:3] for s in seen if s[0] and s[3:5] == (168, 124))) >= 16:
            break
    z4 = [s for s in seen if s[0] and s[3:5] == (168, 124)]
    assert z4 and all(s[5] == 0 for s in z4[1:]), seen
    order = dedup([s[1:3] for s in z4[1:]])
    sw = sweep_order(4)
    k = sw.index(order[0])
    assert order == [sw[(k + j) % 16] for j in range(len(order))] and len(order) >= 16, order
    c.hit('sar_soc:zoom4_sweep')
    # anything but 1, 2 or 4 is refused, and the zoom stays
    n = len(fc.got)
    await fc.command(31012, (0, 0, 0, 3))
    assert await fc.ack(31012, n) == 2
    seen = await windows_seen(dut, 8)
    # still zoom 4: no other window size, DECIM off (a frame can start between the six window
    # writes, half moved; the firmware never captures that one, it ARMs after the last write)
    z4 = [s for s in seen if s[0] and s[3:5] == (168, 124)]
    assert len(z4) >= 5 and all(s[5] == 0 for s in seen), seen
    assert not any(s[3:5] in ((328, 244), (640, 480)) for s in seen), seen
    stop[0] = True
    c.save()


if __name__ == '__main__':
    gen(sys.argv[sys.argv.index('--gen') + 1])


def link_stats(text):
    """'SAR link rx 1234 lost 0 ovr 0 txw 0ms' -> dict"""
    t = text.split()
    assert t[:3] == ['SAR', 'link', 'rx'] and t[4] == 'lost' and t[6] == 'ovr' and t[8] == 'txw', text
    return dict(rx=int(t[3]), lost=int(t[5]), ovr=int(t[7]), txw_ms=int(t[9][:-2]))


@cocotb.test()
async def test_link_flood(dut):
    import json
    c = cov()
    poll = os.environ.get('SAR_POLL') == '1'
    fc = await boot(dut, SW_SIM | SW_BENCH | SW_FAST)
    # the first heartbeat comes after the first bench frame, in the main loop: the counters
    # are reset by then, and from here on every byte the bench sends is counted
    await fc.wait(lambda g: g[0] == 'HEARTBEAT', 200, what='heartbeat')
    dut.mav_clr.value = 1
    await RisingEdge(dut.clk)
    dut.mav_clr.value = 0
    t0 = cocotb.utils.get_sim_time('ns')
    n0, sent0 = len(fc.got), fc.sent
    a0 = int(dut.accel_layers.value)
    cmds = 0
    # back to back: nothing between frames but the stop bit
    while cocotb.utils.get_sim_time('ns') - t0 < FLOOD_MS * 1e6:
        await fc.position()
        await fc.heartbeat(True)
        await fc.send(291, dict(time_usec=1, rpm0=VOICE_RPM[0], rpm1=VOICE_RPM[1], rpm2=VOICE_RPM[2],
                                rpm3=VOICE_RPM[3], index=0))
        await fc.command(31011, (0,))                  # beacon off: an ACK back
        await fc.command(31013)                        # an ACK and a 66-byte STATUSTEXT back
        cmds += 2
    flood_ms = (cocotb.utils.get_sim_time('ns') - t0) / 1e6
    flood = fc.sent - sent0
    layers = int(dut.accel_layers.value) - a0
    peak, wait_max, irqs = int(dut.mav_peak.value), int(dut.mav_wait_max.value), int(dut.mav_irqs.value)
    wait_pc = int(dut.mav_wait_pc.value)
    isr = int(dut.isr_cycles.value)
    flood_cyc = flood_ms * 1e5
    # everything answered, then the totals
    await Timer(30, 'ms')
    acks = len(fc.named('COMMAND_ACK', n0))
    n1 = len(fc.got)
    await fc.command(31013)
    g = await fc.wait(lambda g: g[0] == 'STATUSTEXT' and g[1]['text'].startswith('SAR link'), 30, n1, 'link stats')
    st = link_stats(g[1]['text'])
    res = dict(firmware='sar_poll' if poll else 'sar', baud=1000000, flood_ms=round(flood_ms, 2),
               bytes_sent=flood, commands=cmds, acks=acks, accel_layers=layers, fifo_peak=peak,
               head_wait_max_us=wait_max / 100, head_wait_pc=f'{wait_pc:#x}', irq_edges=irqs,
               isr_cpu_pct=round(100 * isr / flood_cyc, 2), isr_cycles_per_irq=round(isr / irqs, 1) if irqs else 0, **st)
    dut._log.info('link flood: ' + json.dumps(res))
    if os.environ.get('LINK_JSON'):
        with open(os.environ['LINK_JSON'], 'w') as f:
            json.dump(res, f, indent=1)
    assert layers >= 2 * 8, f'the detector ran only {layers} layers during the flood'
    if not poll:
        # every byte the bench ever sent (boot() sends none, so all came after the firmware
        # zeroed its counters), the stats command's own included
        want_rx = fc.sent
        assert st['lost'] == 0 and st['ovr'] == 0, st
        assert st['rx'] == want_rx, (st, want_rx)
        assert acks == cmds, f'{acks} ACKs for {cmds} commands'
        assert peak < 64, peak
        c.hit('sar_soc:link_flood')
    c.save()

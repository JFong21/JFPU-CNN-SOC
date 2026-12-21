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
                     through the detector as if the camera had sent it; with a position, the
                     people in it come out as P finds after 3 frames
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
SW_SIM, SW_BENCH = 1 << 15, 1 << 13
LAT0, LON0, ALT_MM, HDG_CD = 374219983, -1220840000, 20000, 9000
TH_PITCH, TH_TQ = 9000, 8896
FIRE_PX, PERSON_PX = (50, 37, 3), (128, 97, 2)     # each inside one tile


def scene():
    import numpy as np
    g = np.random.default_rng(21)
    return L.scene(g, people=[PERSON_PX], fires=[FIRE_PX], bg_c=12.0)


def gen(out):
    """dv/Makefile: python3 tests/test_sar_soc.py --gen DIR. One frame; the stream loops, so
    the camera shows it again and again (each loop is a new frame to the receiver)."""
    os.makedirs(out, exist_ok=True)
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


@cocotb.test()
async def test_bench_detect(dut):
    c = cov()
    fc = await boot(dut, SW_SIM | SW_BENCH)
    armed, stop = [False], [False]
    cocotb.start_soon(keep_flying(fc, armed, stop))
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


if __name__ == '__main__':
    gen(sys.argv[sys.argv.index('--gen') + 1])

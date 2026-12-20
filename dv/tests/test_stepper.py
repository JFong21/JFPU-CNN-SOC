"""rtl/stepper_ctl.sv: the 360-degree pan drive's STEP/DIR pulses, speed profile, limits and
homing, against a model motor in dv/tb/stepper_tb.sv that moves one step per STEP rise.

  test_move       out and back: arrives exactly, the motor agrees with pos, the speed peaks
                  at vmax and the move takes about the trapezoid's time (d/v + v/a)
  test_reverse    the target jumps behind us mid-move: brake, turn round, arrive; and to
                  just ahead, inside the stopping distance: overshoot, come back, arrive
                  (no dead stop from speed)
  test_crawl      slow settings where the braking test wants to stop short (speeds under
                  one step per update): it keeps crawling and arrives (AI review find)
  test_limits     targets outside lim_lo/lim_hi stop at the limit; a limit moved inside
                  the current position never steps further out
  test_homing     from a random place, searching down and up: steps at vhome to the edge
                  of the switch's arc, pos = 0 there; the switch already closed; no switch
                  within home_max steps -> home_fail
  test_set_pos    set_pos works only when stopped; en low stops at once and stays put
  test_random     random targets, speeds and ramps changed at random times

Every test also checks the tb's protocol monitors: DIR setup before STEP, STEP high and low
times, speed steps of at most acc per update and never above vmax.
The build uses a 1 MHz clock, 1 kHz updates, 5-clock pulses and 8 clocks of DIR setup.
"""
import cocotb
import cocotb.utils
from cocotb.triggers import RisingEdge, FallingEdge, Timer, ReadOnly, with_timeout

from common import seed

CLK_HZ, UPD_HZ, STEP_W = 1_000_000, 1_000, 5
VCAP = CLK_HZ // (2 * STEP_W)
CLK_NS = 10          # the tb clock is 10 ns per cycle in sim time; 1 "second" = CLK_HZ clocks


def sv(x):
    x = int(x)
    return x - (1 << 32) if x & 0x80000000 else x


async def clocks(dut, n):
    await Timer(n * CLK_NS, units='ns')


async def setup(dut, vmax=20000, acc=200, lo=-100000, hi=100000):
    d = dut
    d.rst_n.value = 0
    d.en.value = 0
    d.tgt.value = 0
    d.vmax.value = vmax
    d.acc.value = acc
    d.lim_lo.value = lo
    d.lim_hi.value = hi
    d.vhome.value = 2000
    d.home_max.value = 100000
    d.home_go.value = 0
    d.home_dir.value = 0
    d.home_w.value = 0
    d.set_pos.value = 0
    d.set_val.value = 0
    d.shaft_set.value = 0
    d.shaft_load.value = 0
    d.home_at.value = -(1 << 30)
    d.track_on.value = 0
    await clocks(dut, 5)
    d.rst_n.value = 1
    await RisingEdge(d.clk)
    d.shaft_load.value = 1
    await RisingEdge(d.clk)
    d.shaft_load.value = 0
    d.track_on.value = 1
    d.en.value = 1
    await RisingEdge(d.clk)


async def pulse(dut, sig):
    await RisingEdge(dut.clk)
    sig.value = 1
    await RisingEdge(dut.clk)
    sig.value = 0
    await RisingEdge(dut.clk)


async def settle(dut, limit_s=2.0):
    """Wait until stopped (checked every 1000 clocks); returns the time taken in seconds."""
    t = 0
    await clocks(dut, 3 * UPD_HZ)       # let the next update start the move
    t += 3 * UPD_HZ
    while True:
        await ReadOnly()
        if not int(dut.moving.value):
            break
        await clocks(dut, 1000)
        t += 1000
        assert t < limit_s * CLK_HZ, f'still moving after {limit_s} s, pos {sv(dut.pos.value)}'
    await clocks(dut, 50)                  # the last pulse's low time
    return t / CLK_HZ


def check_monitors(dut):
    errs = {n: int(getattr(dut, n).value) for n in
            ('e_setup', 'e_high', 'e_low', 'e_track', 'e_dv', 'e_vmax')}
    assert not any(errs.values()), errs


async def go(dut, tgt, **kw):
    await RisingEdge(dut.clk)
    dut.tgt.value = tgt
    t = await settle(dut, **kw)
    await ReadOnly()
    pos, shaft = sv(dut.pos.value), sv(dut.shaft.value)
    check_monitors(dut)
    await RisingEdge(dut.clk)               # out of the read-only phase
    return t, pos, shaft


def trapezoid(d, v, a_per_upd):
    a = a_per_upd * UPD_HZ
    if d * a < v * v:                       # never reaches v: triangle
        return 2 * (d / a) ** 0.5
    return d / v + v / a


@cocotb.test()
async def test_move(dut):
    await setup(dut, vmax=20000, acc=200)
    for tgt, start in ((3000, 0), (-2500, 3000), (-2499, -2500), (40, -2499)):
        await RisingEdge(dut.clk)
        dut.shaft_load.value = 1
        dut.shaft_set.value = start
        await RisingEdge(dut.clk)
        dut.shaft_load.value = 0
        t, pos, shaft = await go(dut, tgt)
        assert pos == tgt and shaft == tgt, (tgt, pos, shaft)
        ideal = trapezoid(abs(tgt - start), 20000, 200)
        dut._log.info(f'{start} -> {tgt}: {t * 1e3:.0f} ms (ideal {ideal * 1e3:.0f}), '
                      f'peak {int(dut.vpeak.value)} steps/s')
        assert t <= ideal * 1.15 + 0.005, (t, ideal)
        if abs(tgt - start) > 2000:
            assert int(dut.vpeak.value) == 20000


@cocotb.test()
async def test_reverse(dut):
    await setup(dut, vmax=30000, acc=300)
    dut.tgt.value = 20000
    await clocks(dut, 150_000)              # well up to speed
    await ReadOnly()
    assert int(dut.vel.value) > 20000
    p0 = sv(dut.pos.value)
    await RisingEdge(dut.clk)
    dut.tgt.value = -1000
    t, pos, shaft = await go(dut, -1000)
    assert pos == -1000 and shaft == -1000
    # it overshot p0 by about the braking distance v^2/2a = 30000^2 / 600000 = 1500
    dut._log.info(f'reversed at {p0}, took {t * 1e3:.0f} ms')
    # now just ahead of us at full speed: no stop from 30000 steps/s
    dut.tgt.value = 20000
    await clocks(dut, 150_000)
    await ReadOnly()
    p0 = sv(dut.pos.value)
    await RisingEdge(dut.clk)
    dut.tgt.value = p0 + 10
    vmax_seen = 0
    for _ in range(3000):
        await clocks(dut, 100)
        await ReadOnly()
        v = int(dut.vel.value)
        if v == 0 and not int(dut.moving.value):
            break
        vmax_seen = v
    assert vmax_seen <= 2 * 300, f'stopped dead from {vmax_seen} steps/s'
    await RisingEdge(dut.clk)
    t, pos, shaft = await go(dut, p0 + 10)
    assert pos == p0 + 10 and shaft == p0 + 10


@cocotb.test()
async def test_crawl(dut):
    await setup(dut)
    for vmax, acc, tgt in ((9600, 600, 1), (9600, 600, 11), (600, 1500, 88), (900, 999, -50)):
        await RisingEdge(dut.clk)
        dut.vmax.value = vmax
        dut.acc.value = acc
        start = sv(dut.pos.value)
        t, pos, shaft = await go(dut, start + tgt, limit_s=1.0)
        assert pos == start + tgt and shaft == pos, (vmax, acc, tgt, pos)


@cocotb.test()
async def test_limits(dut):
    await setup(dut, vmax=20000, acc=500, lo=-1500, hi=2000)
    t, pos, _ = await go(dut, 9999)
    assert pos == 2000
    t, pos, _ = await go(dut, -9999)
    assert pos == -1500
    # move the upper limit below where we are going, mid-move
    dut.tgt.value = 1800
    await clocks(dut, 120_000)
    await ReadOnly()
    p = sv(dut.pos.value)
    assert int(dut.moving.value) and p > 0, p
    await RisingEdge(dut.clk)
    dut.lim_hi.value = p - 100
    mx = p
    for _ in range(200):
        await clocks(dut, 1000)
        await ReadOnly()
        mx = max(mx, sv(dut.pos.value))
        if not int(dut.moving.value):
            break
    # no step beyond where it was when the limit moved; it ends on the new limit
    await clocks(dut, 50)
    await ReadOnly()
    assert mx <= p + 1, (mx, p)
    assert sv(dut.pos.value) == p - 100, (sv(dut.pos.value), p)
    check_monitors(dut)


async def home(dut, shaft, home_at, home_max=100000, up=0, w=0):
    await RisingEdge(dut.clk)
    dut.track_on.value = 0
    dut.tgt.value = 0                       # else it drives back to the old target after homing
    dut.shaft_set.value = shaft
    dut.shaft_load.value = 1
    dut.home_at.value = home_at
    dut.home_max.value = home_max
    dut.home_dir.value = up
    dut.home_w.value = w
    await RisingEdge(dut.clk)
    dut.shaft_load.value = 0
    n0 = int(dut.n_steps.value)
    await pulse(dut, dut.home_go)
    await ReadOnly()
    t = 0
    if int(dut.homing.value):
        t0 = cocotb.utils.get_sim_time('ns')
        await with_timeout(FallingEdge(dut.homing), 5 * CLK_HZ * CLK_NS, 'ns')
        t = (cocotb.utils.get_sim_time('ns') - t0) / CLK_NS / CLK_HZ
    await ReadOnly()
    n = int(dut.n_steps.value) - n0         # the steps homing took (it may set off again after)
    await RisingEdge(dut.clk)
    await settle(dut, limit_s=1.0)          # back to tgt = 0
    await RisingEdge(dut.clk)
    return t, n


@cocotb.test()
async def test_homing(dut):
    r = seed()
    await setup(dut)
    for i in range(4):
        up, w = i & 1, r.randrange(0, 40)
        at = r.randrange(-3000, -600)
        start = r.randrange(at - 2500, at - w - 1) if up else r.randrange(at + w + 1, at + 2500)
        t, n = await home(dut, start, at, up=up, w=w)
        assert int(dut.homed.value) and not int(dut.home_fail.value)
        assert sv(dut.pos.value) == 0       # it stays there: tgt was 0
        edge = at - w if up else at + w     # the first switch position it reaches
        assert sv(dut.shaft.value) == edge, (sv(dut.shaft.value), edge)
        assert n == abs(start - edge)
        dut._log.info(f'homed {"up" if up else "down"} from {start} to the switch at {at}+-{w}: '
                      f'{n} steps, {t * 1e3:.0f} ms')
        # from now on the motor and pos differ by exactly `edge`
        t2, pos, shaft = await go(dut, 1234)
        assert pos == 1234 and shaft == 1234 + edge
    # the switch already closed: done at once, no steps
    t, n = await home(dut, -50, 0, up=1, w=60)
    assert n == 0 and int(dut.homed.value) and sv(dut.pos.value) == 0
    # no switch
    t, n = await home(dut, 0, -(1 << 30), home_max=700, up=r.randrange(2))
    assert n == 700 and int(dut.home_fail.value) and not int(dut.homed.value)
    assert sv(dut.pos.value) == 0           # pos still counts: it went back to tgt = 0
    check_monitors(dut)


@cocotb.test()
async def test_set_pos(dut):
    await setup(dut)
    await RisingEdge(dut.clk)
    dut.track_on.value = 0
    dut.set_val.value = 500
    await pulse(dut, dut.set_pos)
    await ReadOnly()
    assert sv(dut.pos.value) == 500
    await RisingEdge(dut.clk)
    dut.tgt.value = 5000
    await clocks(dut, 50_000)
    dut.set_val.value = -7
    await pulse(dut, dut.set_pos)          # ignored while moving
    await ReadOnly()
    p = sv(dut.pos.value)
    assert p > 500 and int(dut.moving.value)
    await RisingEdge(dut.clk)
    dut.en.value = 0                        # stops at once
    await clocks(dut, 20)
    await ReadOnly()
    p = sv(dut.pos.value)
    assert not int(dut.moving.value) and int(dut.vel.value) == 0
    await clocks(dut, 20_000)
    await ReadOnly()
    assert sv(dut.pos.value) == p
    await RisingEdge(dut.clk)
    dut.en.value = 1
    t, pos, _ = await go(dut, 5000)
    assert pos == 5000
    check_monitors(dut)


@cocotb.test()
async def test_random(dut):
    r = seed()
    await setup(dut, lo=-30000, hi=30000)
    for i in range(25):
        vmax = r.choice([500, 3000, 20000, 60000, 200000])
        acc = r.choice([1, 20, 300, 5000])
        await RisingEdge(dut.clk)
        dut.vmax.value = vmax
        dut.acc.value = acc
        tgt = r.randrange(-31000, 31000)
        dut.tgt.value = tgt
        if r.random() < 0.5:
            # change the target (and maybe the speed) mid-move
            await clocks(dut, r.randrange(1000, 80_000))
            await RisingEdge(dut.clk)
            tgt = r.randrange(-31000, 31000)
            dut.tgt.value = tgt
            if r.random() < 0.3:
                vmax = r.choice([2000, 20000])
                dut.vmax.value = vmax
        d = abs(tgt - sv(dut.pos.value))
        lim = 3 * trapezoid(d + 5000, min(vmax, VCAP), acc) + 1
        t, pos, shaft = await go(dut, tgt, limit_s=lim)
        want = max(-30000, min(30000, tgt))
        assert pos == want and shaft == want, (i, tgt, pos, shaft)

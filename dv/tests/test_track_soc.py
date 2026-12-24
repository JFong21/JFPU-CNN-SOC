"""The whole sound-tracking loop on the detector SoC: the real fw/detect.c on the RV32I core,
rtl/snd_track.sv hearing a simulated room through its PDM pins, and the servo pin.

  test_turns_to_sound   SW3 up (tracking), SW12..8 = threshold. A noise source at +40 deg:
                        the firmware must hear it, swing, and the servo pin's pulses must
                        settle at track_pulse_us(400) = 1945 us; the 7-seg shows the pulse
                        width and, with no camera, a listening state (0, or 2 for a moment
                        each block: the source is now in front). Then SW3 down: the servo
                        drives home to 1500 us and only then stops pulsing.

  test_ring_turns_round (make -C dv track_soc_ring: the circular array and the stepper)
                        the camera was left 300 steps (11 deg) right of the home switch.
                        SW3 up: the firmware homes (+100 deg finds nothing and comes back,
                        -187 deg finds the switch, back off, the last approach from the - side),
                        then a noise source at +140 deg, behind and to the right, turns it there:
                        the motor ends at track_steps(1400) = 3733 steps past the switch's
                        - edge, the 7-seg shows 140 (degrees); SW3 down: back to the front, then
                        the driver is switched off (EN high)

dv/Makefile (make -C dv track_soc) builds track_soc_tb with 256-sample sound blocks and a
3 ms servo period so it runs in a minute; the room's PDM file loops. The ring build also runs
the stepper 40x faster than real time (its clock parameter says 2.5 MHz).
"""
import os
import sys

import cocotb
import numpy as np
from cocotb.triggers import RisingEdge, Timer

from fcov import cov

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'beamformer', 'model'))
import bfmodel as M          # noqa: E402
import acoustics as A        # noqa: E402

RING = os.environ.get('SND_RING', '0') == '1' or '--ring' in sys.argv
if RING:
    M.geometry('ring').__enter__()
FPB = M.CIC_R * M.FIR_DEC
SOURCE_DEG = 140 if RING else 40
THRESH_LOG2 = 16


def room():
    """A steady noise source at SOURCE_DEG, 16 blocks of 256 samples (it loops in the bench)."""
    return A.scene([(A.noise_band(500, 4000, seed=11), SOURCE_DEG)], n=FPB * 256 * 16, seed=5)


def pulse_us(pan):
    return 1500 + ((pan * 1138 + 512) >> 10)


def check_room():
    pdm = os.environ['TRACK_PDM']
    bits = room()
    packed = (bits.astype(np.int64) << np.arange(M.NMIC)).sum(axis=1)
    with open(pdm) as f:
        assert [int(l, 16) for l in f if l.strip()] == list(packed), 'stale PDM file'
    # the model: every block of this room is loud and points at +40
    ref = M.run_chain(bits, block_log2=8)
    angs = {M.beam_angles()[d] for d in ref['doa'][1:]}
    assert angs == {SOURCE_DEG}, angs
    pows = [int(ref['powers'][k][d]) for k, d in enumerate(ref['doa'])]
    assert min(pows[1:]) >= 1 << THRESH_LOG2, pows


async def boot(dut, shaft0=0):
    dut.rst_n.value = 0
    dut.shaft0.value = shaft0
    dut.sw.value = 1 << 3 | THRESH_LOG2 << 8
    for _ in range(5):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    for _ in range(2000):
        await Timer(50, 'us')
        if dut.phy_rst_n.value == 1:
            break
    assert dut.phy_rst_n.value == 1, 'firmware never finished booting'
    assert dut.leds.value.integer & 0xC000 == 0x8000, 'golden self-test failed'


@cocotb.test(skip=RING)
async def test_turns_to_sound(dut):
    c = cov()
    check_room()
    want = pulse_us(10 * SOURCE_DEG)
    assert want == 1945
    await boot(dut)
    # the servo starts at 1500 us, then swings to the sound and stays there
    widths = []
    for _ in range(400):
        await Timer(1, 'ms')
        w = int(dut.last_width.value) // 100
        widths.append(w)
        if w == want and len(widths) > 3 and widths[-3:] == [want] * 3:
            break
    assert widths[-1] == want, f'servo pulses {sorted(set(widths))}, want {want}'
    # 0 = no pulse measured yet (last_width before the first one ends). The faster firmware
    # can start the swing before the first 1 ms sample sees a whole 1500 us pulse
    seen = [w for w in widths if w]
    assert 1500 in seen or seen[0] > 1500, widths[:5]
    steps = sorted(set(widths))
    assert len(steps) > 5, f'no slew: {steps}'      # it moved in steps, not one jump
    await Timer(30, 'ms')            # the motor's echo (TRK_MUTE blocks) dies away
    assert int(dut.last_width.value) // 100 == want
    seg = int(dut.seg7.value)
    assert seg >> 28 in (0, 2), f'state {seg >> 28:x}, want LISTEN or LOOK (no camera)'
    assert seg & 0xFFFF == int('%04d' % want, 16), f'7-seg {seg:#x}'
    assert (seg >> 20) & 0xF == (10 * SOURCE_DEG + 900) // 200
    c.hit('track_soc:swing')
    # the loud room keeps going from the same place: it stays put
    await Timer(20, 'ms')
    assert int(dut.last_width.value) // 100 == want
    # SW3 down: home to 1500 us first (445 us at 20 us per 3 ms period: ~70 ms), then no pulses
    dut.sw.value = THRESH_LOG2 << 8
    for _ in range(60):
        n = int(dut.n_pulse.value)
        await Timer(4, 'ms')                      # longer than a 3 ms servo period
        if int(dut.n_pulse.value) == n:
            break
    await Timer(10, 'ms')
    n = int(dut.n_pulse.value)
    await Timer(10, 'ms')
    assert int(dut.n_pulse.value) == n, 'still pulsing with tracking off'
    assert int(dut.last_width.value) // 100 == 1500, f'stopped at {int(dut.last_width.value) // 100} us, not home'
    c.hit('track_soc:off')
    c.save()



@cocotb.test(skip=not RING)
async def test_ring_turns_round(dut):
    c = cov()
    check_room()
    want = (1400 * 8 + 1) // 3
    assert want == 3733
    await boot(dut, shaft0=300)
    assert int(dut.n_steps.value) == 0 or int(dut.stp_en_n.value) == 0
    # homing, then the swing: wait for the motor to come to rest at the sound
    seen_home = False
    last, still = None, 0
    for _ in range(600):
        await Timer(1, 'ms')
        sh = dut.shaft.value.signed_integer
        seen_home |= bool(int(dut.stp_homed.value))
        still = still + 1 if sh == last else 0
        last = sh
        if seen_home and still >= 10 and sh != 300 and abs(sh) > 1000:
            break
    assert seen_home, 'never homed'
    front = -10                                  # the switch's - edge (the tb's HOME_W = 10)
    assert dut.shaft.value.signed_integer == front + want, f'shaft {dut.shaft.value.signed_integer}, want {front + want}'
    assert dut.stp_pos.value.signed_integer == want
    c.hit('track_soc:ring_home')
    await Timer(30, 'ms')
    assert dut.shaft.value.signed_integer == front + want, 'moved again'
    seg = int(dut.seg7.value)
    assert seg >> 28 in (0, 2), f'state {seg >> 28:x}'
    assert seg & 0xFFFF == 0x0140, f'7-seg {seg:#x}'
    assert (seg >> 20) & 0xF == (1400 + 1800) // 400
    c.hit('track_soc:ring_swing')
    # SW3 down: back to the front, then the driver off
    dut.sw.value = THRESH_LOG2 << 8
    for _ in range(200):
        await Timer(1, 'ms')
        if int(dut.stp_en_n.value):
            break
    assert int(dut.stp_en_n.value) == 1, 'driver still on'
    assert dut.shaft.value.signed_integer == front, f'parked at {dut.shaft.value.signed_integer}'
    c.hit('track_soc:ring_off')
    c.save()


if __name__ == '__main__':
    # dv/Makefile: python3 tests/test_track_soc.py [--ring] --pdm build/track/pdm.hex
    out = sys.argv[sys.argv.index('--pdm') + 1]
    os.makedirs(os.path.dirname(out), exist_ok=True)
    bits = room()
    packed = (bits.astype(np.int64) << np.arange(M.NMIC)).sum(axis=1)
    with open(out, 'w') as f:
        f.write('\n'.join('%02x' % v for v in packed) + '\n')

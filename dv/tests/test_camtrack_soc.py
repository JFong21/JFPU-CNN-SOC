"""Sound tracking and the smart camera together on the detector SoC (make -C dv camtrack_soc):
the real fw/detect.c with SW1 (camera) and SW3 (tracking) up, the mics hearing a room, and the
servo turning a model OV7670 across a panorama (dv/tb/camtrack_soc_tb.sv), so the picture the
detector gets depends on where the firmware pointed the camera. Until this test the two halves
ran on the SoC separately (track_soc: sound -> servo with no camera; cam_soc: camera -> boxes
with no servo) and together only on the PC (fw/test_tracker.py's simulated room).

The panorama is grey with the golden frame's two people in it, 40 degrees right of the front;
a noise source sounds from +40 degrees the whole time.

  test_sound_then_track
    1. SW1 up: the camera starts (LED10) facing the front, where there is nobody: no boxes.
    2. SW3 up: the sound swings the servo to +40 degrees (1945 us); once it stops and the frames
       settle, the detector finds the two people, the tracker locks the one nearest the middle
       and turns the camera until that person is within TRK_DEAD (6) pixels of the centre.
       The overlay's rectangles are exactly the integer model's boxes for the picture the camera
       took at that pan, the locked one magenta and the other green; the 7-seg says TRACK.
    3. The people walk right (the scene moves 16 frame pixels): the camera follows, and the
       same person is centred again, still magenta.
    4. SW3 down: the first boxes the overlay shows after it (a frame taken before the camera had
       swung far) are lit and all green, and no later frame brings the magenta back; the servo
       goes home (1500 us) and stops pulsing.
"""
import os
import sys

import cocotb
import numpy as np
from cocotb.triggers import RisingEdge, Timer

from fcov import cov
import test_cam_soc as CS

TB_DIR = os.path.dirname(__file__)
ROOT = os.path.abspath(os.path.join(TB_DIR, '..', '..'))

SW_CAM, SW_TRACK = 1 << 1, 1 << 3
THRESH_LOG2 = 16                     # as test_track_soc: the room is louder than 2^16 every block
LED_CAM = 1 << 10
COL_BOX, COL_TRACK = 0x0F0, 0xF0F
RECT_EN = 1 << 12
WORLD_W = 1408                       # camtrack_soc_tb's WORLD_W: 352 frame columns
PANO_W = WORLD_W // 4
PEOPLE_AT = 128                      # the golden frame's left edge in the panorama, frame columns:
                                     # straight ahead at +40 degrees (pan_px 512 = 4 * 128)
WALK = 100                           # world columns the scene moves in step 3 (25 frame pixels):
                                     # not a multiple of the tracker's steps, so the picture changes
TRK_DEAD = 6


def pano():
    """the panorama at frame resolution: int [3][120][PANO_W], pixel >> 1 like the frame RAM"""
    p = np.full((3, 120, PANO_W), CS.GREY, dtype=np.int64)
    p[:, :, PEOPLE_AT:PEOPLE_AT + 160] = CS.golden()
    return p


def world():
    """the model camera's world: the panorama 4x, RGB565. QVGA (the model keeps every 2nd pixel)
    and DECIM (every 2nd again) give frame pixel j of a frame at pan_px from world column
    4 j + pan_px, panorama column j + pan_px // 4"""
    rgb = np.transpose(pano(), (1, 2, 0)) << 1
    return CS.rgb565(rgb.repeat(4, 0).repeat(4, 1))


def frame_at(pan_px):
    """what cam_dvp leaves in the frame RAM for a frame taken at pan_px: int8 [3][120][160]"""
    w = world()[::4, pan_px::4][:, :160]
    r5, g6, b5 = w >> 11 & 31, w >> 5 & 63, w & 31
    return np.stack(((r5 << 2) | (r5 >> 3), (g6 << 1) | (g6 >> 5), (b5 << 2) | (b5 >> 3))).astype(np.int8)


def gen(out):
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'world.hex'), 'w') as f:
        f.write(''.join(f'{v:04x}\n' for v in world().ravel()))


def check_pdm():
    import test_track_soc as TS
    assert TS.SOURCE_DEG == 40
    TS.check_room()


def centre(b):
    return (b[1] + b[3]) >> 1


async def boot(dut):
    dut.sw.value = THRESH_LOG2 << 8
    dut.btn.value = 0
    dut.scene_dx.value = 0
    dut.rst_n.value = 0
    for _ in range(10):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    for _ in range(40000):
        await Timer(2, 'us')
        if dut.phy_rst_n.value == 1:
            break
    assert dut.phy_rst_n.value == 1, 'firmware never finished booting'
    assert dut.leds.value.integer & 0xC000 == 0x8000, 'golden self-test failed'


async def watch(dut):
    """log every frame the firmware captures: where the camera looked, the servo, the boxes shown"""
    n = int(dut.cam_captured.value)
    while True:
        await Timer(200, 'us')
        if int(dut.cam_captured.value) != n:
            n = int(dut.cam_captured.value)
            r = [(p, f'{c:#x}') for p, c in CS.rects(dut)[:3] if c & RECT_EN]
            dut._log.info(f'capture {n}: cam_pan {int(dut.cam_pan.value)} servo {int(dut.last_us.value)} us '
                          f'state {int(dut.seg7.value) >> 28} rects {r}')


async def settle(dut, frames=3, ms=1500, track=True):
    """wait until the servo, the camera's pan and the overlay have stayed put over `frames`
    frames the firmware captured and decoded (with track: in TRACK); returns that pan. The
    overlay shows a frame's boxes once the firmware has decoded it, a frame or so behind the
    camera, so a few unchanged captures mean the boxes are of a picture taken at this pan."""
    last = None
    run = 0
    f_prev = int(dut.cam_captured.value)
    for _ in range(ms):
        await Timer(1, 'ms')
        f = int(dut.cam_captured.value)
        if f == f_prev:
            continue
        f_prev = f
        state = int(dut.seg7.value) >> 28
        now = (int(dut.last_us.value), CS.rects(dut), int(dut.pan_px.value), int(dut.cam_pan.value))
        if now == last and (not track or state == 3):
            run += 1
            if run >= frames:
                await CS.vga_frame(dut)
                return int(dut.cam_pan.value)
        else:
            run = 0
        last = now
    raise AssertionError(f'never settled: servo {int(dut.last_us.value)} us, '
                         f'7-seg {int(dut.seg7.value):#x}, rects {CS.rects(dut)[:2]}')


def check_tracked(dut, pan_px):
    """the overlay shows the model's boxes for the frame taken at pan_px, the one nearest the
    middle in magenta, centred within TRK_DEAD"""
    _, boxes = CS.grid_and_boxes(frame_at(pan_px))
    assert len(boxes) >= 1, f'nobody in the frame at pan_px {pan_px}'
    r = CS.rects(dut)
    tracked = []
    for i in range(6):
        if i < len(boxes):
            _, x0, y0, x1, y1 = boxes[i]
            want = (x0, y0, x1 - 1 if x1 > x0 else x1, y1 - 1 if y1 > y0 else y1)
            assert r[i][0] == want, f'rect {i}: {r[i]}, want {want} (pan_px {pan_px})'
            assert r[i][1] in (RECT_EN | COL_BOX, RECT_EN | COL_TRACK), f'rect {i} colour {r[i][1]:#x}'
            if r[i][1] == RECT_EN | COL_TRACK:
                tracked.append(i)
        else:
            assert r[i][1] & RECT_EN == 0, f'rect {i} should be off: {r[i]}'
    assert len(tracked) == 1, f'magenta boxes: {tracked} of {r[:len(boxes)]}'
    t = tracked[0]
    near = min(range(len(boxes)), key=lambda i: abs(centre(boxes[i]) - 80))
    assert t == near, f'tracking box {t}, but box {near} is nearest the middle: {boxes}'
    assert abs(centre(boxes[t]) - 80) <= TRK_DEAD, f'tracked box {boxes[t]} not centred'
    return boxes, t


@cocotb.test()
async def test_sound_then_track(dut):
    c = cov()
    check_pdm()
    await boot(dut)
    cocotb.start_soon(watch(dut))

    # 1. the camera, facing the front: nobody there
    dut.sw.value = THRESH_LOG2 << 8 | SW_CAM
    for _ in range(2000):
        await Timer(100, 'us')
        if dut.leds.value.integer & LED_CAM:
            break
    assert dut.leds.value.integer & LED_CAM, 'LED10 never came on'
    assert int(dut.n_pulse.value) == 0, 'servo pulses with tracking off'
    pan = await settle(dut, frames=2, track=False)
    assert pan == 0
    CS.check_boxes(dut, [])
    c.hit('camtrack_soc:front_empty')

    # 2. tracking on: the sound swings the camera, then the person is centred
    dut.sw.value = THRESH_LOG2 << 8 | SW_CAM | SW_TRACK
    seen = set()
    for _ in range(400):
        await Timer(1, 'ms')
        seen.add(int(dut.last_us.value))
        if int(dut.last_us.value) >= 1945:
            break
    assert int(dut.last_us.value) >= 1945, f'the servo never swung to the sound: {sorted(seen)}'
    assert len(seen) > 5, f'no slew: {sorted(seen)}'
    c.hit('camtrack_soc:swing')
    pan = await settle(dut)
    boxes, t = check_tracked(dut, pan)
    dut._log.info(f'tracking at {int(dut.last_us.value)} us (pan_px {pan}): box {boxes[t]} of {boxes}')
    assert int(dut.last_us.value) > 1945, 'the person was right of the sound: the camera should have turned on'
    assert int(dut.seg7.value) >> 28 == 3
    c.hit('camtrack_soc:centred')
    c.hit('camtrack_soc:magenta')

    # 3. they walk right: the camera follows
    us0 = int(dut.last_us.value)
    dut.scene_dx.value = WALK
    pan2 = await settle(dut)
    boxes2, t2 = check_tracked(dut, pan2)
    dut._log.info(f'followed to {int(dut.last_us.value)} us (pan_px {pan2}): box {boxes2[t2]}')
    assert int(dut.last_us.value) > us0, 'the camera did not follow'
    # the same person: where they were in the scene, give or take the dead band
    # the same person: the model reads world column cam_pan + 4 j for frame pixel j and the walk
    # is already in cam_pan (the world array itself doesn't move), so their column is the same
    assert pan2 != pan, 'the picture did not change: the walk tested nothing'
    x1, x2 = pan + 4 * centre(boxes[t]), pan2 + 4 * centre(boxes2[t2])
    assert abs(x2 - x1) <= 8, f'tracking someone else: world column {x2}, was {x1}'
    c.hit('camtrack_soc:follow')

    # 4. tracking off: the lock colour goes at once (people still in view), then home and stop
    # The servo starts home as soon as the firmware sees the switch and the people leave the
    # picture within about three frames, so which frame's boxes are up at a fixed time after the
    # switch depends on where the switch fell in the decode cycle. Instead watch the overlay: the
    # first boxes it shows after the switch (from a frame taken before the camera had moved far)
    # must be lit and all green, and no later frame may bring the magenta back.
    dut.sw.value = THRESH_LOG2 << 8 | SW_CAM
    before = CS.rects(dut)[:6]
    shown = []
    n0 = int(dut.cam_captured.value)
    for _ in range(1000):
        await Timer(200, 'us')
        r = CS.rects(dut)[:6]
        await Timer(20, 'us')                 # not halfway through overlay()'s register writes
        if r == CS.rects(dut)[:6] and r != (shown[-1] if shown else before):
            shown.append(r)
        if int(dut.cam_captured.value) >= n0 + 4:
            break
    dut._log.info(f'overlay after SW3 down: {[[(p, hex(c)) for p, c in r if c & RECT_EN] for r in shown]}')
    assert shown, 'the overlay never changed after tracking went off'
    on = [(p, col) for p, col in shown[0] if col & RECT_EN]
    assert on, f'nobody on screen right after tracking went off: {shown}'
    for r in shown:
        lit = [(p, col) for p, col in r if col & RECT_EN]
        assert all(col == RECT_EN | COL_BOX for _, col in lit), f'still magenta with SW3 down: {shown}'
    stopped = False
    for _ in range(200):
        n = int(dut.n_pulse.value)
        await Timer(4, 'ms')                  # longer than a 3 ms servo period
        if int(dut.n_pulse.value) == n:
            stopped = True
            break
    assert stopped, 'the servo kept pulsing with tracking off'
    assert int(dut.last_us.value) == 1500, f'stopped at {int(dut.last_us.value)} us, not home'
    assert dut.leds.value.integer & LED_CAM
    c.hit('camtrack_soc:off')
    c.save()


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--gen':
        gen(sys.argv[2])
    else:
        sys.exit('usage: test_camtrack_soc.py --gen DIR')

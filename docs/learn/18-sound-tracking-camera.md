# 18. The sound-tracking camera

The smart camera (guide 14) sees people only where it happens to point. This guide adds ears
and a neck: the eight-microphone array from `beamformer/` hears where a sound comes from, a
hobby servo turns the camera to face it, and the person detector then keeps whoever is there in
the middle of the picture. It is the same loop a video-conference camera or a security PTZ
camera runs: **hear, turn, look, follow**.

```
            mic array (fixed to the base)               pan servo (camera on top)
  8 PDM mics ─ pdm_rx ─ cic ─ fir ─ beamformer ─┐         ▲ 50 Hz pulses, 600..2400 us
                                               │         │
                rtl/snd_track.sv   DOA, power, PEAK   servo_pwm (slew limit, end stops)
                        bus slot 0x1800_0000  ▲         ▲ SERVO_TGT
                                              │         │
   OV7670 ─ cam_dvp ─ frame RAM ─ accelerator ─ boxes ─ fw/tracker.h (RV32I) ──┘
```

Nothing new is needed on the CPU or the accelerator side. The new hardware is one bus slave
built from blocks that already exist and are already verified, plus a 70-line servo driver. The
interesting part is the loop around them: what to believe, when, and how hard to steer.

## 1. Geometry: why the mics don't turn

Two choices for where the microphones go:

| mics on the base (this design) | mics on the turning head |
|---|---|
| a beam's angle **is** a direction in the room, and so is the servo's angle | a beam's angle is relative to where the camera points now |
| turn to a sound: `pan = beam angle`, one step | turn to a sound: `pan += beam angle`, but only if nothing moved during the block |
| the motor is right under the mics: its noise must be ignored | same noise, and the array also moves during the block it measures |

With the mics still, the beam angle and the pan angle share one frame: `-90 + 5 * beam`
degrees, positive to the right (the side of mic 7). The firmware just copies one to the other.

A straight-line array has one blind spot built in: it can't tell front from back. A clap from
30 degrees behind the array looks exactly like one from 30 degrees in front (both reach the mics
with the same delays). Mount the array along the front edge of the base, facing the room, with
the wall behind it, and the half-plane in front is all there is. A second row of mics would fix it.

## 2. The hardware: `rtl/snd_track.sv`

The beamformer front end is reused unchanged from `beamformer/rtl/` (pdm_rx, cic_decim, fir_dc,
beamformer: 3.125 MHz PDM in, 37 beams, one direction per 2048-sample block = 42 ms). The UDP
sender and the LED display of the standalone build are left out: the CPU reads the results.

| offset | name | what |
|---|---|---|
| 0x00 | CTRL | [0] servo output on |
| 0x04 | DOA | [5:0] loudest beam of the last block, [15:8] block count, [16] the servo moved during it |
| 0x08 | DOA_POW | that beam's mean power |
| 0x0C | PEAK | [5:0] loudest block since the last clear, [15:8] sequence number, [31] valid. Write back what was read: clear |
| 0x10 | PEAK_POW | the power of the PEAK just read |
| 0x14 / 0x18 | POW_IDX / POW | any beam's power in the last block |
| 0x20 | SERVO_TGT | target pulse width, us (reset 1500) |
| 0x24 | SERVO_CUR | [11:0] width being sent, [16] moving, [17] toggles every period |
| 0x28 | SERVO_STEP | slew limit, us per 20 ms (reset 20) |
| 0x2C | SERVO_LIM | [11:0] lowest, [27:16] highest width (reset 600 / 2400) |

Three details are worth a closer look.

**PEAK, not just DOA.** The CPU spends ~15 ms on every camera frame's inference and doesn't look
at the mic block that ends meanwhile. A clap lasts one block. So the hardware keeps the loudest
block since the CPU last asked (PEAK) and the CPU clears it each time it reads it: no clap is
missed, however busy the CPU was.

Reading and clearing are two bus accesses, and a block can end between them. Two small rules
make that harmless. Reading PEAK also copies its power into PEAK_POW, so the beam and the power
always belong to the same block. And PEAK carries a sequence number that steps each time it
takes a new block; the CPU clears by writing back exactly what it read, and the clear only
happens if the number still matches. A block that arrived in between survives for the next
look, and so does one ending in the same clock as the write (the tests make both happen).

**The motor is the loudest thing in the room.** A hobby servo buzzes while it turns, right
next to the mics. If the firmware believed those blocks, every swing would trigger another
swing. So `snd_track` remembers whether the servo moved at any time during each block (DOA[16])
and **those blocks never reach PEAK**. The firmware adds a little more margin on top (it also
skips two blocks after the servo stops, for the gears settling).

**The servo can't be jerked.** `rtl/servo_pwm.sv` steps the pulse at most SERVO_STEP us towards
the target once per 20 ms period, at the moment a pulse starts, so a pulse never changes width
halfway through (a "runt" pulse makes a servo twitch). The target is clamped to SERVO_LIM first,
so no firmware bug can drive the horn into its end stops. Formal verification proves all of
this for every possible sequence of register writes (section 5).

## 3. The firmware: `fw/tracker.h`

```
  LISTEN --loud sound--> SLEW --servo stopped, picture settled--> LOOK --person--> TRACK
    ^                     ^                                        |  ^             |
    |                     +--- loud sound outside the picture -----+  +--- lost ----+
    +----------------------------- nobody for 30 frames --------------+
```

* **No camera (SW1 down).** No frames ever arrive to finish a swing, so once the servo has
  stopped and the motor's echo is over, the tracker simply listens again: the head turns to
  each loud sound in turn. That is how the mics and the servo are brought up before the camera.
* **LISTEN.** The camera holds still. A loud block (power at least 2^SW12..8) more than 5
  degrees away swings it there. One that's already in front just starts a LOOK.
* **SLEW.** Sound is ignored while moving. Frames are ignored until two frames after the servo
  stops: the camera captures the next frame while the CPU works on this one, so the first frame
  after a swing was taken while turning (motion blur, and the wrong direction).
* **LOOK.** The detector's box nearest the middle is locked on. A loud sound *outside* the
  picture (more than half the 50-degree field of view away) swings again. Thirty frames (~2 s)
  with nobody and it gives up and listens again, staying where it is.
* **TRACK.** On every settled frame, the locked person's box (the one nearest where they were,
  within 48 px) is centred: the error in pixels becomes degrees (50 degrees over 160 px) and
  the camera turns by **3/4 of it**, not all of it. The frame being decoded is one frame old, so
  a full correction would overshoot and hunt. Sounds are ignored here: the person is the
  target now. Eight frames without them and it goes back to LOOK.

Angles are kept in tenths of a degree and turned into a pulse width with one multiply and a
shift, `1500 + (pan * 1138 + 512) >> 10` (1000 us per 90 degrees). If the camera turns *away*
from sounds on the real build, the servo is mounted the other way round: set `TRK_SERVO_DIR` to
-1 in `fw/tracker.h`. If it turns towards the sound but then runs away from the person, the
picture is mirrored: set the OV7670's mirror bit (register 0x1E MVFP, bit 5).

Board controls (fw/soundcam.h): **SW3** tracking on, **SW12..8** loudness threshold, **SW1**
camera mode as before. With SW3 up and SW2 down the 7-seg shows the state (digit 7: 0 listen,
1 slew, 2 look, 3 track), an `S` on digit 6 while the last block was loud, the last sound's
direction in 20-degree steps on digit 5 (0 = -90, 9 = +90), and the servo pulse in us on
digits 3-0. The tracked person's box is drawn in magenta on the VGA monitor.

The tracker added 1.5 KB to the detector firmware (detect.elf 14.8 KB of the 16 KB IMEM).

## 4. Choosing the numbers

| constant | value | why |
|---|---|---|
| SERVO_STEP | 20 us / 20 ms | 90 degrees in 0.9 s: smooth video, slower than any hobby servo (~0.1 s / 60 deg) |
| TRK_SETTLE | 2 frames | one frame in flight while the CPU decodes, one taken during the last step |
| TRK_MUTE | 2 blocks | gear and horn noise after the motor stops |
| TRK_GAIN | 3/4 | half is sluggish when someone walks; 1 overshoots with the one-frame lag |
| TRK_DEAD | 6 px (~2 deg) | box jitter is ~1-2 px; without a dead band the servo buzzes forever |
| TRK_GATE | 48 px | a walker moves ~2 px per frame; a false box elsewhere won't steal the lock |

## 5. How it is verified

| what | where | checks |
|---|---|---|
| sound tracker block | `make -C dv snd` | registers (random data and byte selects), every block's direction, power and all 37 beam powers bit-exact against `beamformer/model/bfmodel.py`, PEAK hold and clear (a stale sequence number doesn't clear; a clear in the block-end clock keeps the new block), a moved block left out of PEAK, servo pulse widths and period in clocks, slew up and down, clamp, lo > hi, turning off mid-pulse |
| the tracker, closed loop | `python3 fw/test_tracker.py` | the real `fw/tracker.h` compiled for the PC, in a simulated room: a servo with the RTL's slew, a 15 fps camera with jitter, missed and false detections, motion blur, mics with beam errors, and motor noise during every swing. Eight scenes with a known answer (clap and centre, a walker kept within 6 degrees, a sound with nobody there, motor noise never causing a swing, quiet sounds ignored, a loud sound ignored while tracking, a sound in front, the end stop, no camera at all, the pulse mapping's symmetry), then 300 random rooms: 293 end centred within 3 degrees |
| the whole SoC | `make -C dv track_soc` | `fw/detect.c` on the RV32I core boots, hears a noise source at +40 degrees through its PDM pins, and the servo pin's pulses step up and settle at exactly 1945 us; SW3 down drives it home to 1500 us and then stops the pulses |
| bus decode | `make -C dv bus bus_big fabric fabric_big` | slot 8 decodes only in the detector build |
| formal | `make -C formal servo bus` | servo: counters in range, width changes only at a period start, by at most STEP, towards the clamped target and never past it, lands exactly with STEP 0, no runt pulse, pin off when disabled (k-induction, any length of run). Bus: every access to the new slot is acked next cycle by exactly one slave |

## 6. Parts and wiring

Everything from the smart camera (guide 14) and the mic array
([beamformer guide 7](../../beamformer/docs/learn/07-parts-and-build.md)), plus:

| qty | part | notes | approx. cost |
|---|---|---|---|
| 1 | metal-gear micro servo, MG90S (or SG90) | 180-degree, 4.8-6 V, 500-2500 us | $5 |
| 1 | pan bracket or 3D-printed cradle for the OV7670 | the camera's centre over the servo shaft | $3 |
| 1 | 5 V, 2 A supply (USB charger + breakout, or a 4xAA pack) | **not** the board's 3.3 V Pmod pins: a stalled servo draws ~700 mA | $5 |
| 1 | 470 uF electrolytic capacitor, 10 V | across the servo supply, at the servo | $0.50 |
| 1 | base board (wood or acrylic, ~25 x 10 cm) | the mic strip along the front edge, the servo behind its middle | - |
| 3 | jumper wires, ~20 cm | servo signal and a shared ground | - |

| connection | from | to |
|---|---|---|
| servo signal (orange) | Pmod JB pin 2 (FPGA F16) | servo |
| servo power (red) | 5 V supply + | servo |
| servo ground (brown) | 5 V supply − | servo **and** Pmod JB pin 5 (GND): the grounds must be shared |
| mics | Pmod JA | as in beamformer guide 7 |
| camera | Pmods JC, JD | as in guide 14 |

The 3.3 V signal is enough for every common hobby servo (they switch at ~1.5 V). Keep the
camera's ribbon loose enough for ±81 degrees of travel. Put the mic strip's centre right under
the servo shaft so both measure angles from the same point.

## 7. Bring-up order

1. Mics alone: SW3 up, camera off (SW1 down), servo unplugged. Clap from the left and right;
   the 7-seg's digit 6 should show `S` and digit 5 the direction. Raise SW12..8 until talking
   across the room doesn't trigger it, lower it until a clap does.
2. Servo alone: plug it in. Clap: the pulse width (digits 3-0) slews and the head turns towards
   the clap. If it turns away, set `TRK_SERVO_DIR` to -1.
3. The motor test: with the servo turning, the state must not keep re-swinging. If it does, the
   mics hear the gears after the stop: raise `TRK_MUTE`.
4. Camera: SW1 up. Stand somewhere, clap: the camera swings, the state goes 1 → 2 → 3 and your
   box turns magenta. Walk slowly sideways: the camera follows.

## 8. Limits, and where to go next

* The direction is quantized to 5-degree beams; the camera then refines it by eye. Faster ears:
  interpolate between the two loudest beams' powers (a parabola through three points).
* Pan only. A tilt servo is a second `servo_pwm` and the box's y error.
* "Loud" is a fixed threshold. A running noise-floor estimate (say, the median PEAK_POW over the
  last few seconds) would adapt to the room.
* The detector runs at whatever rate the camera and inference allow (~10-15 fps); the loop
  gain is tuned for that. At a different rate, retune TRK_GAIN, or predict the person's motion
  (a small alpha-beta filter on the box centre) instead of trusting the last frame.
* Labs: reproduce the motor-noise bug by removing the moved-block gate (DOA[16]) and watch
  `test_motor_noise_ignored` fail; set TRK_GAIN to 1 and to 1/4 and compare `test_walker`'s lag.
* Only the front half: a straight row of mics can't tell front from back, and the servo stops at
  +-81 degrees. [Guide 19](19-360-sound-tracking.md) puts the mics on a circle and the camera
  on a stepper motor to turn all the way round. That is now the default bitstream: build
  this guide's row-and-servo version with `scripts/build.tcl ... -mics line`.

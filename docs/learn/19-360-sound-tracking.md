# 19. Turning all the way round: the 360-degree sound-tracking camera

Guide 18's camera turns on a hobby servo and hears through a straight row of microphones. Both
stop at the sides: the servo only turns about 160 degrees, and a straight row of mics can't
tell a sound in front from the same sound behind (they reach the mics in exactly the same
order). This guide replaces both halves:

- the mics go on a **circle**, which hears every direction differently, so the beamformer
  gets 72 beams all the way round instead of 37 across the front;
- the servo becomes a **stepper motor** on a belt, which can turn as far as we like, with a
  **home switch** so the firmware knows where "front" is after power-up;
- the firmware learns that angles **wrap** (+170 and -170 degrees are 20 degrees apart, not
  340) and that the camera's cable doesn't: it can wind up only so far before the camera has
  to turn back a whole turn (**unwind**).

Everything else, the detector, the state machine (listen, slew, look, track), the motor-noise
rules, is guide 18 unchanged. The same firmware handles both builds (`snd_track`'s CTRL
register says which one it is); the bitstream is built for one or the other (`build.tcl
-mics ring`, the default, or `-mics line`).

## 1. A ring of microphones

The beamformer (guide 18, section 2) aims a beam by delaying each mic so that a sound from the
chosen direction lines up in all eight, then adding them. The delay for mic m and direction
theta is how much earlier the wavefront reaches that mic than the array's centre:

```
lead_m(theta) = (p_m . u(theta)) / c
```

with `p_m` the mic's position, `u` a unit vector towards the source and `c` = 343 m/s. For the
row, `p_m` lies on one line and only `sin(theta)` matters, which is the same for theta and
180 - theta: front and back look alike. On a circle of radius R, mic m sits at 45m degrees
clockwise from the front, `p_m = R (sin 45m, cos 45m)`, and

```
lead_m(theta) = R/c * cos(theta - 45m)
```

which is different for every direction. `beamformer/model/bfmodel.py` (`with geometry("ring")`)
computes the 72 x 8 delay table from that and `gen.py` writes it to
`beamformer/mem/delay_tab_ring.hex`; the RTL is the same `beamformer.sv` with a parameter
`NBEAM = 72` (beam b points at `5b - 180` degrees, beam 36 straight ahead). 72 beams x 8 mics
is 576 multiply-adds per audio sample, still well inside the 2048 clocks one sample lasts.

**How big a circle?** Bigger spreads the delays further apart (better at low frequencies), but
past half a wavelength between neighbouring mics the beams get grating lobes (ghost beams) at
high frequencies. The model's sweep over 21 directions with noise and voice, at radius 4, 5,
6 and 7.5 cm, found every one within 2.5 degrees (rms 1.7). 6 cm (12 cm across) was chosen:
the mics are 4.6 cm apart, half a wavelength at 3.7 kHz, near the top of the band that matters.

## 2. A stepper motor instead of a servo

A hobby servo is told *where* to be (a pulse width) and has its own feedback. A stepper is told
*one step at a time*: each rising edge on STEP turns it by one step (here 1/16 of a 1.8-degree
full step) in the direction DIR says. It has no idea where it is: the controller counts the
steps. Two things follow:

- **Never lose a step.** Ask a motor to go from standing to full speed at once and it can't
  follow: it stalls, and the count is wrong from then on. So `rtl/stepper_ctl.sv` ramps the
  speed (a trapezoid: up by at most `acc` every millisecond, a cruise at `vmax`, then down),
  and brakes in time to stop exactly on the target step.
- **Find zero once.** At power-up nobody knows where the camera points. A small magnet on the
  turntable and a hall switch on the base mark "front"; homing turns slowly until the switch
  closes and calls that position 0.

### Timing exactly: a phase accumulator

Speeds are in steps per second. Every clock, `phase += vel`; when it passes `CLK_HZ`, a step is
due and `CLK_HZ` is taken off. That gives exactly `vel` steps per second on average, for any
speed, without dividing (the same trick as a DDS sine generator). Each STEP pulse is 2 us high
and at least 2 us low, and after DIR changes the controller waits 2 us before the next STEP:
what the TMC2209 driver's datasheet asks for, with margin.

### When to brake

From speed v, braking at a per second per second, the motor needs `v^2 / 2a` steps to stop. So
after every speed update the controller compares

```
(v + acc)^2  >=  2 * (acc * UPD_HZ) * |target - pos|
```

(one update ahead, to be safe) and brakes if it holds. Two multiplies, done over three clocks
after each 1 ms update tick. If the target moves behind the motor mid-move, the same test says
"brake", it slows to a stop, waits the DIR setup time with the new direction, and sets off
again: no sudden reversal.

### Limits and homing

`STP_LO`/`STP_HI` are hard limits: a step that would leave them never happens, whatever the
target says. They are where the camera's cable runs out (section 3). Homing ignores them
(the position isn't known yet) but gives up after `STP_HMAX` steps.

Two things the AI review of this design caught, now tested in `dv/tests/test_stepper.py`: at
slow settings (under one step per 1 ms update) the braking test could stop the motor one step
short and restart it for ever, so the speed now never drops below a crawl while the target is
still ahead; and a target moved to just ahead of a fast motor used to stop it dead, so now it
stops dead only at a crawl, otherwise overshoots, brakes and comes back.

### Proving it

`formal/stepper` proves, for any inputs at any time: the count changes by exactly one per
STEP pulse, in the direction DIR showed; STEP rises only after DIR has been steady for the
setup time; pulses are exactly the right width; no step leaves the limits; the speed never
rises above vmax or changes by more than acc per update; nothing steps while the driver is
off. The proof found two real bugs before any hardware existed: a STEP pulse could start in
the same clock as homing flipped DIR (the driver would have stepped the wrong way while the
count went the other), and one could start in the clock the driver was being switched off
(lost step). Both are now impossible: the step logic waits for both.

## 3. Firmware: angles that wrap, a cable that doesn't

`fw/tracker.h` keeps the pan in tenths of a degree, as before, but in the ring build the pan is
**unwound**: +2000 and -1600 face the same way, with the cable wound differently. The limit is
+-270 degrees (`TRK_PAN_MAX_RING`): enough that any direction can be reached, with 180 degrees
of overlap.

- **A sound** at direction a: the shorter way round is `pan + wrap(a - pan)`, with `wrap`
  folding the difference into -180..+180. If that would pass the limit, go the long way round
  instead (360 degrees the other way); one of the two is always inside.
- **A person walking round and round** is followed until the next correction would pass the
  limit. Then the camera **unwinds**: a whole turn back to the same direction (plus 15
  degrees ahead, `TRK_UNWIND_LEAD`, because they keep walking while it turns) and looks for
  them again. At 360 degrees a second that takes about 1.2 s.
- **The stepper position** for a pan is `pan * 8 / 3`: 200 steps x 16 microsteps x a 3:1 belt
  is 9600 microsteps a turn, and 3600 tenths of a degree a turn.

`fw/soundcam.h` homes on the first switch-on (SW3), one step of the sequence per main-loop pass,
so the camera keeps running:

1. look for the switch turning + for up to 100 degrees;
2. if not found, the drive returns to where it started; look turning - for up to 187 degrees;
3. if found that way, back off 7.5 degrees and approach again from the - side, so the switch's
   width doesn't shift "front" depending on which way it was found;
4. no switch at all: front is where it started (the 7-seg's digit 7 shows `b` while busy),
   and the next switch-on tries again. Switched on again while still moving: it waits for the
   motor to stop first.

That covers a camera left within 90 degrees of the front, which is how switching off leaves it
(it drives to the front, then lets go), without ever winding the cable more than ~190 degrees.

## 4. How it is verified

| what | how | result |
|---|---|---|
| ring delays and beams | `make -C dv snd_ring`: the RTL with the ring table hears sounds at +150 (behind), -100, -30; DOA and all 72 beam powers equal the model's every block | bit-exact |
| the stepper drive | `make -C dv stepper`: a model motor counts the pulses; moves, reversals, limits moved mid-move, homing both ways onto a switch with width, no switch, random targets/speeds/ramps; protocol monitors | 6 tests |
| the stepper registers | `make -C dv snd` / `snd_ring`, `test_stepper`: EN pin, a move heard by the mics (DOA's moved bit), limits, homing both ways, switch polarity, failed homing, set position | pass |
| the firmware in a room | `python3 fw/test_tracker.py`: ring scenes (behind, the short way past 180, the long way round, a person walking three times round with unwinds, 300 random) | 293/300 centred |
| the whole SoC | `make -C dv track_soc_ring`: real `fw/detect.c`, real RTL, PDM from a room with a source at +140; homing from 11 degrees off (the + search fails, the - search finds it, the final approach), then the turn: the motor ends exactly 3733 microsteps past the switch | pass |
| formal | `make -C formal stepper` (section 2) and `bus` (the fabric with the new registers) | pass |

## 5. Parts and wiring

On top of guide 18's list (the board, camera, VGA):

| part | notes |
|---|---|
| 8 x PDM MEMS mic breakout (Adafruit 3492, as guide 18) | on a 12 cm circle (radius 6 cm), mic m at 45m degrees clockwise from the front, viewed from above; same Pmod JA wiring as `beamformer/` (pair p on data line p, left/right select) |
| NEMA 17 stepper, ~1.5 A (e.g. 17HS4401) | |
| TMC2209 driver module (STEP/DIR "standalone" mode) | MS1 and MS2 to VIO: 16 microsteps. Its StealthChop mode is nearly silent, which the mics will like. Set the current with its Vref trimmer |
| GT2 pulleys 20T (motor) and 60T (turntable), GT2 6 mm closed belt | the 3:1 ratio in `track_steps`; another ratio means changing 8/3 and the limits |
| lazy-susan bearing or turntable, ~10 cm | the camera rides on it; the mic ring stays on the base |
| 3.3 V hall switch + small magnet | pulls the pin low at the magnet (open collector or push-pull; the FPGA pin has a pull-up). STP_CTRL[3] flips the polarity |
| 12 V 2 A supply, 100 uF capacitor across the driver's motor supply | ground shared with the board |
| ribbon cable for the camera, with slack | +-270 degrees of wind; a slip ring would remove the limit, but the camera's 12.5 MHz parallel bus doesn't like slip rings |

| Pmod JB pin | signal |
|---|---|
| 1 | zone alarm (unchanged) |
| 2 | servo (the line build) |
| 3 | STEP |
| 4 | DIR |
| 7 | EN (active low on the driver) |
| 8 | home switch |
| 5, 11 | GND (driver logic, hall switch) |
| 6, 12 | 3.3 V (driver VIO, hall switch) |

Build: `vivado -mode batch -source scripts/build.tcl -tclargs -prog detect -top
nexys_a7_det_top` builds the ring by default; `-mics line` builds guide 18's row and servo.

## 6. Bring-up order

1. Motor and driver alone: SW3 down, check EN is high (driver off) and the motor turns freely.
2. Home switch: watch `STP_STAT[4]` over UART or the 7-seg while moving the magnet past it.
3. Mics: the beamformer's wiring check (SW14) as in guide 18, then clap at known angles all
   round and read the 7-seg's digit 5.
4. Tracking: SW3 up with the camera roughly facing front; it homes, then turns to claps.
   If it turns away from sounds, set `TRK_STEP_DIR` to -1 (or swap one motor coil pair).

## 7. Where to go next

- Tilt: a second stepper_ctl for up and down, and the person's box height to aim it.
- Distance: the ring can also estimate how far a sound is (the wavefront's curvature),
  which would let it ignore sounds from the next room.
- Slip ring plus a serial camera link (MIPI or a serialiser) would remove the cable limit.

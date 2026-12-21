# 23. Hearing a shout under the rotors

A lost person who is conscious will often shout or blow a whistle when they hear a drone. The
search drone of [guide 20](20-search-and-rescue-drone.md) looks with two cameras; this guide
gives it ears. It is a filtering problem from start to finish: the drone itself is by far the
loudest thing the microphones hear, and almost everything below is a way of removing the
drone's own sound while keeping a voice.

The short answer to "can it hear someone?" is **yes, but not from far away**, unless the mics
are kept away from the rotors. Measured on simulated scenes (section 7):

| mics | a 90 dB shout (a loud "HELP!" at 1 m) is heard from | false alarms |
|---|---|---|
| under the body, in the downwash | about 2.5–4 m | 1 in 7.6 min (in gusts of wind) |
| 50 cm below on a boom in foam, or the drone at low throttle | about 10–16 m | none in 7.6 min |

That matches the research: recordings on real drones put the person's voice 10–30 dB below the
rotor noise at the mics ([DroneAudioset, 2025](https://arxiv.org/html/2510.15383v1)), and
even large neural networks only detect reliably above about -10 dB. So the voice detector is a
**close-range** sensor: it helps after the cameras (or a search pattern) have brought the drone
near someone hidden under trees or in a gully, and it says *which way* to look.

```
 8 PDM mics (the sound tracker's ring, guide 19) -> beamformer/rtl front end (48.8 kHz)
   -> voice/rtl/vd_core.sv:  9 beams aimed at the ground -> low-pass, 1 in 4 -> 250 Hz high-pass
                             -> 16 notches at the rotor harmonics (from the motors' RPM)
                             -> pitch (autocorrelation) and energy per 21 ms frame -> "speech"
   -> fw/sar.c: sees EVENT, makes a 'V' sighting on the ground where the beam points
   -> fw/sarcore.h: 3 sightings -> STATUSTEXT "SAR V1 lat lon 75%" next to the camera finds
```

---

## 23.1 What the drone sounds like

A multirotor makes two kinds of noise:

* **Tones.** Each blade pushes the air once per pass, so a 2-blade prop at 5400 rpm makes a
  tone at 5400 / 60 × 2 = 180 Hz, the **blade-pass frequency** (BPF), plus its harmonics at
  360, 540, 720 Hz ... These sit right in the voice band, and a voice's pitch (100–400 Hz) is
  in the same range as the first few. Four motors at slightly different speeds make four
  slightly different combs.
* **Broadband noise** from turbulence: the hiss of the blades, and the **downwash** blowing over
  the microphones, which is like wind on a phone's mic. It is mostly below 300 Hz but has a
  long tail.

`voice/model/drone_scene.py` makes these sounds: four rotors whose RPMs wander (and jump when
the drone manoeuvres), with a tonal part 5 dB over the broadband part, 92 dB SPL at the ring in
total, plus 78 dB of downwash on each mic (uncorrelated from mic to mic), plus mic self-noise.
The person is a plane wave from the ground: a shout made of syllables with a pitch that slides
around 220–330 Hz and the formants (resonances) of an open vowel.

## 23.2 Steering at the ground: delay-and-sum

The ring of 8 mics (6 cm radius) is the sound tracker's. There the beams were horizontal; a
drone wants to listen *down*. `vd_core` forms 9 beams: beam 0 straight down and beams 1–8
tilted 40° from straight down towards azimuth 0°, 45° ... 315° (clockwise from the nose). A
beam is a sum of the 8 mics, each delayed so that sound from that direction lines up:

    beam(t) = sum over mics m of  mic_m(t - d_m),   d_m = (p_m . u) / c

where p_m is the mic's position and u the unit vector of the beam. The delays are fractions of
a sample (Q5.8), so each mic sample is interpolated between two neighbours: one multiply per
mic and beam. Straight down, all delays are equal (the ring is flat), so beam 0 is a plain sum.

A 12 cm ring is small next to the wavelength of a voice (1 m at 340 Hz): the beams are wide,
and they gain little against the rotors, which are near-field and come from above. Summing 8
mics does help a lot against the **downwash**, because that is different at each mic: it
adds up as power (×8) while the voice adds up as amplitude (×64), about +9 dB. An MVDR
beamformer that steers nulls at the four rotors was tried in floating point and gained only
3 dB more, because most of what is left is broadband and from everywhere; it was not worth
the hardware.

## 23.3 The voice band: low-pass, keep 1 in 4, high-pass

Speech that you can understand lives in 300–3400 Hz (a telephone's band), and pitch is
80–500 Hz. Nothing above 4 kHz helps, so a 32-tap FIR low-pass (passband to 3400 Hz) lets us
keep one sample in four: 48.8 kHz becomes 12.2 kHz and every later stage does a quarter of the
work. A second-order Butterworth **high-pass at 250 Hz** removes most of the downwash, which
is the loudest thing below 300 Hz. (A voice's pitch can be under 250 Hz; it doesn't matter,
because the harmonics above it still repeat at the pitch period, and that is what the pitch
detector looks for.)

All the filters are **biquads** in direct form I:

    y[n] = (b0 x[n] + b1 x[n-1] + b2 x[n-2] - a1 y[n-1] - a2 y[n-2]) / 2^14

## 23.4 Cancelling the rotors: notches that follow the RPM

The flight controller knows how fast each motor turns: ESCs report it, and PX4 and ArduPilot
send it over MAVLink as `ESC_STATUS` or `ESC_TELEMETRY_1_TO_4`. The firmware reads those, and
for each motor works out the BPF and its harmonics up to 3.8 kHz, merges harmonics of
different motors that are within 8 Hz of each other, and puts a **notch** on the 16 strongest
(lowest) ones. A notch biquad has zeros on the unit circle at the tone's angle and poles just
inside it:

    H(z) = (1 - c z^-1 + z^-2) / (1 - r c z^-1 + r^2 z^-2),   c = 2 cos(2 pi f / fs),  r = 1 - 1/64

r = 63/64 makes each notch about 60 Hz wide: wide enough for an RPM that has drifted since the
last report (they come at 10 Hz, 50 ms late), narrow enough to leave the voice. In fixed point
r·c is `c - (c >> 6)` and r² is the constant 15876 / 2^14, so a notch needs only `c` from
the firmware (`NOTCH_C`, 18 bits). The firmware computes `c` with the integer cosine of
`fw/geo.h` (guide 20); `voice/model/vdmodel.py` has the same integer planner and
`fw/test_sar.py` checks the C against it on 4000 random RPM sets.

When the ESC data stops (older than 1 s) the firmware turns the notches off rather than leave
them on the wrong frequencies.

## 23.5 Is it a voice? Pitch, energy, and staying power

After the filters, each beam's signal is cut into **frames** of 256 samples (21 ms) and three
questions are asked per frame:

1. **Loud enough?** The frame's energy E is compared with a **noise floor** N that follows the
   quiet parts: it drops quickly (N -= (N - E)/4) and creeps up slowly (N += N/128 + 1 per
   frame, about 2 s per 3 dB). "Above the floor" means 16 E > THR × N (THR 24, i.e. 1.8 dB).
2. **Voiced?** A voice is periodic: it repeats at its pitch period. The **autocorrelation**
   R(L) = sum y[n] y[n-L] is large at the pitch period L. The hardware computes R for all
   128 lags from 24 to 151 samples (81–509 Hz) as the samples arrive, picks the best, and
   calls the frame voiced when R(best) ≥ 80/256 of R(0). The rotor tones are periodic too, so
   the firmware masks the lags that are a rotor's BPF period (or twice it): `LAGMASK`.
   A new best lag must beat the old best by 1/8 to win, which stops it jumping to double
   or half the pitch (an **octave error**) on noise.
3. **Steady?** One voiced frame proves little: noise is sometimes periodic by chance. A voice
   holds its pitch from one frame to the next, so speech also needs the last frame voiced with
   a pitch close to this one (within 1/8, or an octave away).

A frame with all three is **speech**. Each beam keeps the last 16 answers; the detector fires
when some beam has K = 3 speech frames out of the last 16. The direction is the beam with the
most energy above its floor among those hearing speech now.

## 23.6 One multiplier (almost)

At 100 MHz there are 2048 clocks per 48.8 kHz sample and 8192 per 12.2 kHz sample, and the
work per 12.2 kHz sample is about 3400 multiplies (beams, decimator, 17 biquads × 9 beams,
128 lags × 9 beams). So `vd_core` uses **one** multiply-accumulate pipeline for all of it (two small multiplies
by constants in the once-a-frame decision are the only others), with 4 stages (issue the
operands' addresses, read the RAMs, multiply, accumulate) and a state machine that walks
through the work; the 48.8 kHz beam pass has priority and runs between two beams. The
autocorrelation is kept in a RAM of 9 × 128 running sums, one read-add-write per lag and
sample. Everything is integer and the Python model does exactly the same arithmetic in the
same order, so the tests compare them bit for bit, frame by frame.

Two things the hardware assumes. The beam delays are for the ring (the default
`build.tcl -mics ring`); with the straight-line array the directions are meaningless. And
its RAMs (filter state, histories) are cleared at power-up, not by a CPU reset: after a reset
the first frame or two are judged with sound from before it, which the 3-sightings rule
absorbs.

## 23.7 How well does it work?

`python3 voice/model/evaluate.py --out voice/EVAL.md` runs the bit-exact model on scenes with
shouts at different levels from random directions, and on 20 s scenes with no voice (hover,
manoeuvres, gusts of wind on the mics). The table is in [voice/EVAL.md](../../voice/EVAL.md).
In short:

* Under the body, a shout is detected when it is about 10 dB below the rotor noise at the
  mics, which a 90 dB shout is at 2.5 m. A boom in foam, or listening at low throttle,
  lowers the rotor noise by about 12 dB and multiplies the range by 4.
* The beam it names is right 75–100% of the time when the shout is within 6 dB of the
  rotors, but only 50–60% near the limit: with a small ring the beams overlap. Treat the
  direction as "roughly that way". (The firmware's gate for merging voice sightings grows
  with altitude, so a voice whose best beam hops is still one find.)
* One false detection in 7.6 minutes of no-voice scenes, during gusts of wind on the mics
  under the body. The firmware wants 3 detections 250 ms apart before it alerts, which
  filters most short ones. Lowering THR or RHO hears further and fires on gusts more often.

What helps most on a real drone, in order: mics away from the rotors and out of the downwash
(a boom below, or on top of the drone, in foam), a quiet moment (hover low, or descend at low
throttle while listening), and a bigger ring. More hardware filtering does not: once the tones
are notched, what is left is broadband noise in the same band as the voice.

## 23.8 Try it

```sh
make -C voice test            # vd_core against the model, bit for bit (~3 min)
make -C voice eval            # the range / false alarm table (voice/EVAL.md)
python3 fw/test_sar.py        # notch plans, ground points, ESC parsing, the 'V' alert
make -C dv sar                # the registers through the SAR payload slot
make -C dv sar_soc            # fw/sar.c on the SoC: ESC RPMs in, notches set, a shout heard, alert out
```

## Words

| word | meaning |
|---|---|
| **BPF** | blade-pass frequency: RPM / 60 × blades, the rotor's main tone |
| **downwash** | the air the rotors push down, which blows over the mics |
| **delay-and-sum** | a beam: each mic delayed so sound from one direction adds up in step |
| **biquad** | a 2nd-order IIR filter section (2 zeros, 2 poles) |
| **notch** | a biquad that removes one frequency and little else |
| **autocorrelation** | a signal multiplied by a delayed copy of itself, summed; peaks at its period |
| **pitch / octave error** | the voice's repetition rate / mistaking it for double or half |
| **noise floor** | a running estimate of the quiet level, to compare each frame against |
| **SNR** | signal-to-noise ratio, in dB: here the voice vs the rotors at one mic |

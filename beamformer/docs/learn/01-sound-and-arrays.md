# 1. Sound, arrays and beams

## Sound is a slow wave

Sound travels at about **c = 343 m/s** (room temperature). A tone of frequency f has a
wavelength **lambda = c / f**:

| frequency | wavelength |
|---|---|
| 500 Hz | 69 cm |
| 1 kHz | 34 cm |
| 2 kHz | 17 cm |
| 4 kHz | 8.6 cm |
| 6.75 kHz | 5.1 cm |

Our array is 17.8 cm long. That one table explains most of the design decisions below.

## Why several microphones can tell direction

Put 8 microphones on a line, 2.54 cm apart (mic 0 on the left, mic 7 on the right). Angles are
measured from **broadside** (straight out in front, 0 deg); +90 deg is off mic 7's end.

A source far away sends a flat wavefront ("far field": true once the source is a few array
lengths away, ~1 m). If it comes from angle theta, the wavefront reaches mic m earlier or later
than the array centre by

```
    t_m = - x_m * sin(theta) / c        x_m = (m - 3.5) * 2.54 cm   (mic position)
```

From +90 deg the wave hits mic 7 first and mic 0 last, 7 x 2.54 cm / 343 m/s = **518 us** later.
From 0 deg it hits all mics at once. Every direction has its own pattern of 8 arrival times,
and that pattern is what we look for.

## Delay-and-sum: steering a beam

To "listen" toward angle theta, delay each mic by the time that sound from theta arrived early,
then average:

```
    beam_theta(n) = 1/8 * sum over m of  x_m(n - D_m(theta))
    D_m(theta) = centre + x_m * sin(theta) / c * fs     (in samples)
```

Sound from theta now lines up perfectly in all 8 mics and adds to full strength. Sound from
other directions is lined up wrong and partly cancels. Nothing moves: the "aiming" is pure
arithmetic, which is why the same hardware can point 37 beams at once.

In this design `model/bfmodel.py: delay_table()` computes D for 37 beams (-90..+90 deg, 5 deg
steps) x 8 mics, in samples at 48.8 kHz with 8 fraction bits, and `model/gen.py` writes it to
`mem/delay_tab.hex`, which the hardware reads as a ROM. The delays run from 0 to 25.3 samples.

## Beam pattern: how sharp is a beam?

`img/beam_pattern.png` shows, for a beam steered to 0 deg and one steered to 45 deg, how much
it picks up from every direction at 1, 2 and 4 kHz. Three things to notice:

1. **Higher frequency = narrower beam.** The beam width is roughly lambda / (array length).
   At 1 kHz the wavelength (34 cm) is twice the array, so the 0 deg beam is only 5.6 dB
   quieter at +-90 deg than straight ahead; at 4 kHz it is about 22 deg wide at half power,
   with its first nulls at +-25 deg. Speech and noise with energy at 1-4 kHz work well; a pure 300 Hz hum
   barely has a direction at all for this array. That's why the design has a **high-pass
   filter near 500 Hz** (guide 3): low frequencies add power to every beam equally and only
   blur the answer.
2. **Steered beams get wider** toward the ends. The array looks shorter from an angle
   (its length times cos(theta)).
3. **Sidelobes** about -13 dB: a loud source off to one side still leaks into a beam pointed
   elsewhere. Weighting ("tapering") the mics lowers sidelobes at the cost of width ([lab 4](08-labs.md)).

## Spatial aliasing: why 2.54 cm

Sampling in time needs 2 samples per period or high frequencies masquerade as low ones. An
array samples **space**, and the same rule holds: the spacing d must be under half a wavelength,
or a second, fake beam (a "grating lobe") appears and the array can't tell two directions apart.

```
    d < lambda_min / 2   ->   f_max = c / (2 d) = 343 / (2 x 0.0254) = 6.75 kHz
```

Our filters pass audio up to ~5 kHz (guide 2), safely below 6.75 kHz. Wider spacing would
sharpen the beams (longer array) but alias sooner; 1 inch is a sweet spot that also happens to
be exactly 10 holes on standard 0.1" perfboard, and the 14 mm wide mic boards fit side by side.

## Fractional delays

The needed delays are not whole samples: adjacent mics differ by up to 3.62 samples at
48.8 kHz, so beam steps of 5 deg need delays like 0.31 or 1.87 samples. Rounding to whole
samples would leave only a handful of distinct directions. The design interpolates linearly
between two neighbouring samples:

```
    x(n - 3.25) ~ 0.75 * x(n - 3) + 0.25 * x(n - 4)
```

This is accurate when the signal changes slowly between samples. Our audio is under 5 kHz and
the sample rate 48.8 kHz, 10 samples per period, so the error is a few percent at the top of
the band. (Lab 6 measures it.)

## From beams to a direction

Each beam's output is squared and summed over a block of 2048 samples (42 ms). The beam with
the largest power is the **direction of arrival** (DOA). In the model's sweep
(`img/doa_sweep.txt`), 27 directions of voice-like and noise-like sources, the answer is
always within one beam step (max error 5 deg, rms 1.7 deg). Two sources at once: the louder
one wins (tested in `dv/test_bf.py::test_direction_sweep`).

A linear array has one blind spot by geometry: it can't tell front from back. Sound from 30 deg
behind the board looks exactly like sound from 30 deg in front. A 2D array fixes that ([lab 7](08-labs.md)).

# Radar processor: detection results

Made by `radar/model/evaluate.py`. Noise sigma = 2.0 ADC steps (12-bit ADC).

## 1. The map against float

Street scene: the board's log map against 10 log10 of the float power, in dB, after taking out one constant for the whole map (5.82 dB: the board's power is a fixed multiple of the float reference's, which is scaled differently). The log is piecewise linear, so it reads up to 0.26 dB low between powers of two; the noise cells also carry the fixed-point rounding of two FFTs.

| cells | count | mean | rms | max abs |
|---|---|---|---|---|
| 20 dB or more over the median | 381 | 0.020 | 0.098 | 0.443 |
| over the median, under 20 dB | 16003 | 0.054 | 0.855 | 5.450 |

## 2. False alarms (noise only, 600 frames, 19.7 M cells)

Board, thr_d = thr_r = t (1/256 log2 units; 256 = 3.01 dB):

| t | dB | false targets a cell | a frame |
|---|---|---|---|
| 1024 | 12.0 | 2.93e-04 | 9.60 |
| 1088 | 12.8 | 1.10e-04 | 3.59 |
| 1152 | 13.5 | 3.95e-05 | 1.29 |
| 1216 | 14.3 | 1.33e-05 | 0.44 |
| 1280 | 15.1 | 3.56e-06 | 0.12 |
| 1344 | 15.8 | 1.17e-06 | 0.04 |
| 1408 | 16.6 | 2.54e-07 | 0.01 |
| 1472 | 17.3 | 5.09e-08 | 0.00 |
| 1536 | 18.1 | 0.00e+00 | 0.00 |
| 1600 | 18.8 | 0.00e+00 | 0.00 |
| 1664 | 19.6 | 0.00e+00 | 0.00 |

Chosen: t = 1216 (CFG_DEF). Float detectors calibrated to the same rate on the same frames:

| detector | threshold | false targets a cell |
|---|---|---|
| board (log, integer) | 1216 / 256 log2 | 1.33e-05 |
| float log, same rule | 4.820 log2 | 9.92e-06 |
| float linear cell averaging | 15.57 x mean | 9.92e-06 |
| ideal (known noise power, one cell) | 11.61 x noise | 9.97e-06 |

## 3. Detection probability (300 trials an SNR)

SNR = ideal coherent SNR of the target (both FFTs, no windows). A hit = a target within 1 bin in range and Doppler.

| SNR dB | board | float log | float linear | ideal |
|---|---|---|---|---|
| 8 | 0.00 | 0.00 | 0.00 | 0.00 |
| 10 | 0.00 | 0.00 | 0.00 | 0.00 |
| 12 | 0.01 | 0.01 | 0.01 | 0.02 |
| 14 | 0.01 | 0.01 | 0.03 | 0.04 |
| 16 | 0.04 | 0.04 | 0.05 | 0.21 |
| 18 | 0.15 | 0.12 | 0.20 | 0.56 |
| 20 | 0.42 | 0.42 | 0.55 | 0.94 |
| 22 | 0.79 | 0.77 | 0.88 | 1.00 |
| 24 | 0.97 | 0.96 | 0.98 | 1.00 |
| 26 | 0.99 | 0.99 | 1.00 | 1.00 |

| detector | SNR for Pd 0.5 | Pd 0.9 |
|---|---|---|
| board | 20.4 dB | 23.2 dB |
| float log | 20.5 dB | 23.3 dB |
| float linear | 19.7 dB | 22.3 dB |
| ideal | 17.7 dB | 19.8 dB |

## 4. The street scene (seed 7)

Targets (range m, speed m/s, SNR dB) and whether each is found; standing clutter (40 scatterers) and the leakage are there too.

| target | board, notch 0 | board, notch 1 | float log, notch 1 |
|---|---|---|---|
| 18 m, -6 m/s, 32 dB | yes | yes | yes |
| 42.5 m, +12.5 m/s, 30 dB | yes | yes | yes |
| 77 m, -22 m/s, 26 dB | yes | yes | yes |
| 120 m, +27.5 m/s, 22 dB | yes | yes | yes |
| 160 m, -14 m/s, 18 dB | no | no | yes |
| 25 m, +1.5 m/s, 20 dB | no | no | no |
| 9 m, -1 m/s, 24 dB | no | no | no |
| 60 m, +4 m/s, 19 dB | no | no | no |
| 200 m, +18 m/s, 16 dB | no | no | no |

Targets reported: board 4 (notch 0: 33, most of the rest standing clutter at 0 m/s), float log 5, the same cells 4.

## 5. The leakage

100 frames with one 24 dB target at 64, 128 or 192 m (the range bins that share the leakage's butterflies, so clipping lands on them), the street scene's leakage (1500 ADC steps at 0.3 m, nearly DC), notch 1. The same frames through the earlier version's range scaling (only the last 3 stages halving), and without the leakage:

| range FFT | leakage | frames where it clipped | target found | other targets a frame |
|---|---|---|---|---|
| last 4 stages halve (board) | yes | 0 | 95 / 100 | 0.32 |
| last 3 stages halve (earlier version) | yes | 42 | 75 / 100 | 0.59 |
| last 4 stages halve (board) | no | 0 | 94 / 100 | 0.21 |

Run time 86 s.

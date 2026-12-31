# Radar processor: detection results

Made by `radar/model/evaluate.py`. Noise sigma = 2.0 ADC steps (12-bit ADC).

## 1. The map against float

Street scene: the board's log map against 10 log10 of the float power, in dB, after taking out one constant for the whole map (11.85 dB: the board's power is a fixed multiple of the float reference's, which is scaled differently). The log is piecewise linear, so it reads up to 0.26 dB low between powers of two; the noise cells also carry the fixed-point rounding of two FFTs.

| cells | count | mean | rms | max abs |
|---|---|---|---|---|
| 20 dB or more over the median | 381 | 0.019 | 0.095 | 0.421 |
| over the median, under 20 dB | 16003 | 0.028 | 0.561 | 3.936 |

## 2. False alarms (noise only, 600 frames, 19.7 M cells)

Board, thr_d = thr_r = t (1/256 log2 units; 256 = 3.01 dB):

| t | dB | false targets a cell | a frame |
|---|---|---|---|
| 1024 | 12.0 | 2.84e-04 | 9.31 |
| 1088 | 12.8 | 1.09e-04 | 3.56 |
| 1152 | 13.5 | 3.81e-05 | 1.25 |
| 1216 | 14.3 | 1.28e-05 | 0.42 |
| 1280 | 15.1 | 3.81e-06 | 0.12 |
| 1344 | 15.8 | 1.17e-06 | 0.04 |
| 1408 | 16.6 | 3.56e-07 | 0.01 |
| 1472 | 17.3 | 5.09e-08 | 0.00 |
| 1536 | 18.1 | 0.00e+00 | 0.00 |
| 1600 | 18.8 | 0.00e+00 | 0.00 |
| 1664 | 19.6 | 0.00e+00 | 0.00 |

Chosen: t = 1216 (CFG_DEF). Float detectors calibrated to the same rate on the same frames:

| detector | threshold | false targets a cell |
|---|---|---|
| board (log, integer) | 1216 / 256 log2 | 1.28e-05 |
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
| 14 | 0.02 | 0.01 | 0.03 | 0.04 |
| 16 | 0.04 | 0.04 | 0.05 | 0.21 |
| 18 | 0.13 | 0.12 | 0.20 | 0.56 |
| 20 | 0.43 | 0.42 | 0.55 | 0.94 |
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
| 160 m, -14 m/s, 18 dB | yes | yes | yes |
| 25 m, +1.5 m/s, 20 dB | no | no | no |
| 9 m, -1 m/s, 24 dB | no | no | no |
| 60 m, +4 m/s, 19 dB | no | no | no |
| 200 m, +18 m/s, 16 dB | no | no | no |

Targets reported: board 5 (notch 0: 34, most of the rest standing clutter at 0 m/s), float log 5, the same cells 5.

Run time 87 s.

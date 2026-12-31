# Radar processor: detection results

Made by `radar/model/evaluate.py` --quick. Noise sigma = 2.0 ADC steps (12-bit ADC).

## 1. The map against float

Street scene, the board's log map minus 10 log10 of the float power, in dB (the log is piecewise linear: it reads up to 0.25 dB low between powers of two).

| cells | mean | rms | max abs |
|---|---|---|---|
| all | 11.927 | 12.021 | 38.149 |
| 20 dB over the median | 11.866 | 11.866 | 12.206 |

## 2. False alarms (noise only, 60 frames, 2.0 M cells)

Board, thr_d = thr_r = t (1/256 log2 units; 256 = 3.01 dB):

| t | dB | false targets a cell | a frame |
|---|---|---|---|
| 1024 | 12.0 | 2.78e-04 | 9.12 |
| 1088 | 12.8 | 1.20e-04 | 3.92 |
| 1152 | 13.5 | 4.43e-05 | 1.45 |
| 1216 | 14.3 | 1.32e-05 | 0.43 |
| 1280 | 15.1 | 3.56e-06 | 0.12 |
| 1344 | 15.8 | 1.02e-06 | 0.03 |
| 1408 | 16.6 | 5.09e-07 | 0.02 |
| 1472 | 17.3 | 5.09e-07 | 0.02 |
| 1536 | 18.1 | 0.00e+00 | 0.00 |
| 1600 | 18.8 | 0.00e+00 | 0.00 |
| 1664 | 19.6 | 0.00e+00 | 0.00 |

Chosen: t = 1216 (CFG_DEF). Float detectors calibrated to the same rate on the same frames:

| detector | threshold | false targets a cell |
|---|---|---|
| board (log, integer) | 1216 / 256 log2 | 1.32e-05 |
| float log, same rule | 4.786 log2 | 9.66e-06 |
| float linear cell averaging | 16.19 x mean | 9.66e-06 |
| ideal (known noise power, one cell) | 11.69 x noise | 9.66e-06 |

## 3. Detection probability (60 trials an SNR)

SNR = ideal coherent SNR of the target (both FFTs, no windows). A hit = a target within 1 bin in range and Doppler.

| SNR dB | board | float log | float linear | ideal |
|---|---|---|---|---|
| 8 | 0.00 | 0.00 | 0.00 | 0.00 |
| 10 | 0.00 | 0.00 | 0.00 | 0.00 |
| 12 | 0.00 | 0.00 | 0.00 | 0.02 |
| 14 | 0.00 | 0.02 | 0.05 | 0.07 |
| 16 | 0.03 | 0.03 | 0.05 | 0.20 |
| 18 | 0.20 | 0.20 | 0.18 | 0.53 |
| 20 | 0.33 | 0.37 | 0.47 | 0.88 |
| 22 | 0.80 | 0.80 | 0.83 | 1.00 |
| 24 | 0.98 | 1.00 | 1.00 | 1.00 |
| 26 | 1.00 | 1.00 | 1.00 | 1.00 |

| detector | SNR for Pd 0.5 | Pd 0.9 |
|---|---|---|
| board | 20.7 dB | 23.1 dB |
| float log | 20.6 dB | 23.0 dB |
| float linear | 20.2 dB | 22.8 dB |
| ideal | 17.8 dB | 20.3 dB |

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

Run time 14 s.

# FM receiver: measured (fm/model/evaluate.py)

All numbers from the bit-exact model (fm_model.receive == the RTL sample for sample) on bands made by
fm_tx.py, 8-bit I/Q at 2.048 Msps. GNU Radio = gr_ref.py (GNU Radio 3.10, analog.wfm_rcv_pll behind a
frequency-translating channel filter of about the same width). CNR = carrier to noise in 200 kHz.

How far the GNU Radio numbers go: they are one configuration of GNU Radio's stock blocks, not the best
software receiver. wfm_rcv_pll's separation stops near 35 dB whatever the signal (its 38 kHz path, not
the noise), and gr_ref.py's channel filter (firdes Hamming, 155 taps: about -58 dB at 150 kHz, -64 dB at 200 kHz)
rejects less than the board's CH filter (-76 dB from 128 kHz): the neighbour table mostly measures that
choice. The forced-stereo SINAD column is the like-for-like comparison. No real recording was used.

## 1. Audio and stereo against signal

| CNR dB | SINAD auto | mono | stereo | GNU Radio | separation auto | stereo | GNU Radio | blend /16 | pilot SNR dB | CNR est dB |
|---|---|---|---|---|---|---|---|---|---|---|
| 6 | 25.0 | 25.0 | 13.8 | 14.7 | 0.0 | 43.6 | 30.7 | 0.0 | 19.3 | 6.2 |
| 9 | 37.6 | 37.6 | 18.1 | 18.9 | 0.0 | 46.9 | 33.6 | 0.0 | 23.4 | 9.2 |
| 12 | 41.9 | 41.9 | 21.3 | 22.2 | 0.0 | 53.1 | 34.2 | 0.0 | 26.8 | 11.4 |
| 15 | 44.8 | 45.0 | 24.4 | 25.3 | 0.0 | 54.6 | 34.6 | 0.0 | 28.9 | 14.6 |
| 18 | 45.0 | 48.0 | 27.4 | 28.3 | 1.6 | 59.4 | 34.5 | 1.3 | 32.8 | 17.4 |
| 21 | 43.2 | 51.0 | 30.4 | 31.3 | 3.8 | 61.7 | 34.6 | 3.6 | 36.2 | 20.4 |
| 24 | 42.5 | 53.9 | 33.4 | 34.3 | 6.1 | 57.9 | 34.9 | 5.4 | 39.6 | 23.2 |
| 27 | 42.7 | 56.9 | 36.4 | 37.3 | 8.8 | 59.0 | 34.9 | 7.5 | 42.2 | 26.1 |
| 30 | 43.8 | 59.9 | 39.3 | 40.2 | 11.2 | 57.4 | 35.0 | 9.1 | 44.4 | 29.4 |
| 35 | 46.2 | 64.7 | 44.1 | 44.9 | 18.5 | 58.3 | 35.0 | 12.6 | 48.9 | 34.1 |
| 40 | 49.1 | 69.0 | 48.7 | 49.4 | 36.8 | 59.3 | 34.9 | 15.5 | 54.0 | 38.6 |
| 45 | 52.5 | 72.4 | 52.5 | 53.0 | 59.3 | 59.3 | 34.9 | 16.0 | 57.2 | 42.2 |
| 50 | 55.0 | 74.5 | 55.0 | 55.1 | 58.9 | 58.9 | 35.0 | 16.0 | 60.2 | 44.1 |

## 2. RDS block error rate

The comparison receiver for RDS was to be redsea (github.com/windytan/redsea); building it in the
container was refused by the session's safety checks, so the comparison here is this RDS decoder
fed GNU Radio's demodulated multiplex instead (it isolates the FM front end, not the RDS decoder).

| CNR dB | BLER | accepted but wrong | sync losses | same decoder on GNU Radio's multiplex | wrong |
|---|---|---|---|---|---|
| 6 | 1.000 | 0 | 0 | 1.000 | 0 |
| 7 | 1.000 | 0 | 0 | 1.000 | 0 |
| 8 | 1.000 | 0 | 0 | 1.000 | 0 |
| 9 | 1.000 | 0 | 0 | 1.000 | 0 |
| 10 | 0.972 | 4 | 1 | 0.972 | 10 |
| 11 | 0.455 | 14 | 1 | 0.502 | 18 |
| 12 | 0.207 | 13 | 0 | 0.205 | 13 |
| 13 | 0.096 | 7 | 0 | 0.090 | 7 |
| 14 | 0.098 | 5 | 1 | 0.017 | 3 |
| 16 | 0.000 | 0 | 0 | 0.000 | 0 |
| 20 | 0.000 | 0 | 0 | 0.000 | 0 |

## 3. A neighbouring station (wanted at 40 dB CNR, 1 kHz mono tone)

| offset kHz | neighbour dB stronger | SINAD | GNU Radio | RDS blocks ok | PS shown |
|---|---|---|---|---|---|
| +200 | 0 | 48.7 | 48.8 | 99 % | `WANTED  ` |
| +200 | 6 | 47.9 | 47.5 | 99 % | `WANTED  ` |
| +200 | 10 | 46.7 | 45.6 | 99 % | `WANTED  ` |
| +200 | 20 | 43.0 | 37.6 | 99 % | `WANTED  ` |
| +200 | 30 | 44.3 | 27.9 | 99 % | `WANTED  ` |
| +200 | 40 | 29.8 | 17.0 | 0 % | `        ` |
| -200 | 0 | 48.7 | 48.8 | 99 % | `WANTED  ` |
| -200 | 6 | 48.0 | 47.6 | 99 % | `WANTED  ` |
| -200 | 10 | 46.7 | 45.5 | 99 % | `WANTED  ` |
| -200 | 20 | 43.2 | 37.7 | 99 % | `WANTED  ` |
| -200 | 30 | 44.5 | 27.9 | 99 % | `WANTED  ` |
| -200 | 40 | 27.7 | 17.0 | 0 % | `        ` |
| +400 | 0 | 48.8 | 48.9 | 99 % | `WANTED  ` |
| +400 | 6 | 48.0 | 47.7 | 99 % | `WANTED  ` |
| +400 | 10 | 46.5 | 45.8 | 99 % | `WANTED  ` |
| +400 | 20 | 43.2 | 38.0 | 99 % | `WANTED  ` |
| +400 | 30 | 44.5 | 28.2 | 99 % | `WANTED  ` |
| +400 | 40 | 33.6 | 17.8 | 0 % | `        ` |

## 4. Multipath (one echo, 40 dB CNR)

| delay us | echo dB | Doppler Hz | SINAD | GNU Radio | separation | GNU Radio | blend /16 | BLER |
|---|---|---|---|---|---|---|---|---|
| 0 | 0 | 0 | 49.1 | 47.3 | 38.5 | 35.0 | 14.7 | 0.003 |
| 1 | -6 | 0 | 51.2 | 48.5 | 53.5 | 33.6 | 15.1 | 0.003 |
| 3 | -6 | 0 | 51.8 | 48.4 | 30.0 | 26.9 | 15.0 | 0.003 |
| 6 | -6 | 0 | 52.5 | 46.8 | 9.7 | 18.1 | 9.5 | 0.003 |
| 10 | -6 | 0 | 39.2 | 38.3 | 0.8 | 12.2 | 1.1 | 0.003 |
| 3 | -3 | 0 | 51.7 | 48.8 | 30.3 | 26.2 | 15.1 | 0.003 |
| 10 | -3 | 0 | 37.6 | 32.3 | 1.2 | 8.7 | 2.1 | 1.000 |
| 3 | -6 | 2 | 42.3 | 40.9 | 10.4 | 45.5 | 8.4 | 0.003 |
| 10 | -6 | 2 | 33.7 | 32.4 | 1.2 | 34.6 | 1.2 | 0.568 |
| 10 | -3 | 5 | 30.1 | 28.0 | 0.0 | 38.2 | 0.0 | 0.957 |

## 5. Clock mismatch (ASRC, stream 32 kHz x (1 + ppm) -> jack 48.828 kHz)

Second half of a 20 s run, 1 kHz tone at -4.3 dBFS, the stream arriving in blocks of 8 samples, each
block late by up to `jitter` samples. THD+N as an analyzer's notch sees it (1 kHz +-20 Hz removed,
20 Hz..20 kHz). Inside the notch: the rate loop's slow wander (rms of the step) and the power within
+-20 Hz but outside +-1 Hz (close-in, below 1 Hz modulation: not audible, but a +-1 Hz window would
count it). starts counts the ASRC (re)starting: 1 is the start after reset only.

| stream ppm | jitter (samples) | THD+N dB | close-in dB | wander ppm rms | ratio error ppm | fill min..max | starts | underruns |
|---|---|---|---|---|---|---|---|---|
| +0 | 0 | -83.8 | -102.7 | 0.1 | +0.4 | 1020..1028 | 1 | 0 |
| +100 | 8 | -83.8 | -74.0 | 1.2 | +4.0 | 1017..1034 | 1 | 0 |
| -100 | 8 | -83.8 | -74.3 | 1.4 | -3.5 | 1014..1031 | 1 | 0 |
| +300 | 64 | -83.7 | -55.5 | 6.2 | +11.2 | 1001..1074 | 1 | 0 |
| -300 | 64 | -83.7 | -56.1 | 8.2 | -11.4 | 993..1068 | 1 | 0 |

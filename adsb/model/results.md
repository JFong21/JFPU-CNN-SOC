# ADS-B receiver: results (model == RTL; generated traffic)

dump1090-fa: `/tmp/ext/dump1090/dump1090`, default options (1-bit fix)

## 1. Sensitivity: DF17 messages alone (800 per SNR)

| SNR dB | ours | dump1090 | ours: 1-bit / 2-bit fixes | false |
|---|---|---|---|---|
| 8 | 0.1% | 0.0% | 0 / 1 | 0 |
| 9 | 2.4% | 0.2% | 8 / 9 | 0 |
| 10 | 22.5% | 2.8% | 93 / 61 | 0 |
| 11 | 53.9% | 12.8% | 216 / 89 | 0 |
| 12 | 84.6% | 33.6% | 271 / 98 | 0 |
| 13 | 97.1% | 59.9% | 188 / 48 | 0 |
| 14 | 99.9% | 81.9% | 90 / 13 | 0 |
| 16 | 100.0% | 95.6% | 9 / 0 | 0 |
| 18 | 100.0% | 98.0% | 1 / 0 | 0 |
| 20 | 100.0% | 99.8% | 0 / 0 | 0 |

## 2. Two messages overlapping (200 pairs each; A at 20 dB, B a delay later at 20 + ratio dB)

| B vs A | delay us | ours A | ours B | dump1090 A | dump1090 B |
|---|---|---|---|---|---|
| -6 dB | 0 | 27% | 0% | 8% | 0% |
| -6 dB | 10 | 32% | 0% | 8% | 0% |
| -6 dB | 20 | 32% | 0% | 10% | 0% |
| -6 dB | 40 | 42% | 0% | 18% | 0% |
| -6 dB | 60 | 62% | 0% | 28% | 0% |
| -6 dB | 80 | 86% | 0% | 46% | 0% |
| -6 dB | 100 | 99% | 0% | 81% | 0% |
| -6 dB | 120 | 100% | 76% | 96% | 48% |
| +0 dB | 0 | 0% | 0% | 0% | 0% |
| +0 dB | 10 | 0% | 0% | 0% | 0% |
| +0 dB | 20 | 0% | 0% | 0% | 0% |
| +0 dB | 40 | 0% | 0% | 0% | 0% |
| +0 dB | 60 | 0% | 0% | 0% | 0% |
| +0 dB | 80 | 0% | 0% | 0% | 0% |
| +0 dB | 100 | 9% | 6% | 2% | 1% |
| +0 dB | 120 | 100% | 86% | 97% | 88% |
| +6 dB | 0 | 0% | 35% | 0% | 11% |
| +6 dB | 10 | 0% | 38% | 0% | 6% |
| +6 dB | 20 | 0% | 44% | 0% | 9% |
| +6 dB | 40 | 0% | 62% | 0% | 18% |
| +6 dB | 60 | 0% | 83% | 0% | 30% |
| +6 dB | 80 | 0% | 96% | 0% | 50% |
| +6 dB | 100 | 0% | 98% | 0% | 68% |
| +6 dB | 120 | 100% | 95% | 86% | 100% |

## 3. False messages: noise + 3000 Mode A/C fruit/s, nothing real (20 s)

ours: 0 messages (0.00/s) from 709191 candidates and 3545939 tries; dump1090: 0


## 4. Airspace: 60 aircraft out to 200 NM, 30 s, fruit 3000/s, interrogation replies

messages: ours 63.7% of 12982 (67 false), dump1090 50.8% (45 false)

unmatched messages: DF11 from a real aircraft differing only in the last 7 parity bits (an interrogator's code may ride there; the address is right) / address-parity replies made up from other bits whose residual hit a known address / other: ours 62 / 5 / 0, dump1090 40 / 5 / 0

| SNR dB | messages | ours | dump1090 |
|---|---|---|---|
| ..6 | 0 | 0.0% | 0.0% |
| 6..9 | 207 | 4.8% | 1.9% |
| 9..12 | 2693 | 27.0% | 9.1% |
| 12..15 | 4482 | 66.0% | 47.6% |
| 15..20 | 4941 | 80.4% | 73.6% |
| 20.. | 659 | 92.0% | 86.9% |

aircraft heard above 12 dB: 47; in the table at the end: 60 (0 not real); with a position: 58
position error vs truth at the position's time: median 2 m, 95% 3 m, max 3 m; CPR failures 0

## 5. A real recording: dump1090's testfiles/modes1.bin, resampled 2 -> 2.4 Msps

0.18 s; ours 373 messages (181 different, 7 with bits fixed), aircraft in the table 1; dump1090 321 messages (161 different)

different messages decoded by both: 161; only ours: 20 (4 of them with bits fixed); only dump1090: 0

(the file is BSD-3-Clause, Copyright (c) 2012 Salvatore Sanfilippo; fetched from github.com/antirez/dump1090, not committed)


(226 s)

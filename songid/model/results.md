# Song recognizer: measured results

Produced by `model/evaluate.py` on the bit-exact model; the RTL computes the same results (dv/test_core.py, test_board.py). Songs are synthesized from seeds (model/si_music.py).

## 1. The library

27 songs of 120 s fit the board's 65536 entries (62946 used, 96%): 2331 entries a song (1171 .. 3558), 19.4 a second, keeping at most REP = 4 entries of a key in a song (section 3).

| memory | words x bits | kbit | BRAM36 |
|---|---|---|---|
| index (bucket ends) | 16,384 x 17 | 272 | 8 |
| entries (song, time, tag) | 65,536 x 23 | 1,472 | 46 |
| vote counters | 65,536 x 8 | 512 | 16 |
| spectrogram screen | 81,920 x 4 | 320 | 10 |

The entries are most of it: a 120-second song costs about 54 kbit, so the A7-100T's 4,860 kbit of block RAM can't hold more than about 90 songs even with nothing else on the chip; more songs need the board's DDR2.

## 2. Recognition

54 clips a cell (2 of each library song), minv 8, margin 4. right / wrong song / no match:

| added | 3 s clip | 5 s clip | 10 s clip |
|---|---|---|---|
| clean | **69%** (37 / 0 / 17) | **89%** (48 / 0 / 6) | **96%** (52 / 0 / 2) |
| white noise 10 dB | **44%** (24 / 0 / 30) | **83%** (45 / 0 / 9) | **93%** (50 / 0 / 4) |
| white noise 5 dB | **50%** (27 / 0 / 27) | **72%** (39 / 0 / 15) | **87%** (47 / 0 / 7) |
| white noise 0 dB | **6%** (3 / 0 / 51) | **41%** (22 / 0 / 32) | **85%** (46 / 0 / 8) |
| white noise -5 dB | **4%** (2 / 0 / 52) | **13%** (7 / 0 / 47) | **35%** (19 / 0 / 35) |
| another song, noise 5 dB | **44%** (24 / 0 / 30) | **78%** (42 / 0 / 12) | **94%** (51 / 0 / 3) |
| another song, noise 0 dB | **28%** (15 / 0 / 39) | **59%** (32 / 0 / 22) | **83%** (45 / 0 / 9) |
| room | **4%** (2 / 0 / 52) | **35%** (19 / 0 / 35) | **85%** (46 / 0 / 8) |
| room + 5 dB noise | **2%** (1 / 0 / 53) | **17%** (9 / 0 / 45) | **54%** (29 / 0 / 25) |

Where in the song: of the right answers, 66.4% put the clip's start within 4 frames (0.13 s, one offset bin) of the truth. Of the other 263, 215 had at least half as many votes at the true place too: the song repeats that part (these songs repeat their sections, with small changes), and the board reports the repeat that matched best. In 57% of the right ones the true place's votes were split over two neighbouring offset bins (a pair's time difference lands on either side of a bin edge).

## 3. Songs not in the library

48 songs not in the library, one clip each a cell; a match is a false match:

| added | 3 s clip | 5 s clip | 10 s clip |
|---|---|---|---|
| clean | 0 / 48 | 0 / 48 | 2 / 48 |
| white noise 5 dB | 0 / 48 | 1 / 48 | 1 / 48 |
| another song, noise 5 dB | 1 / 48 | 0 / 48 | 1 / 48 |

The top vote count of a song not in the library: median 2, 99th percentile 9, largest 19. Of a right song: median 11.

The thresholds, over every clip above (in-library clips: right answers; out: false matches):

| minv | margin | right (all in-library clips) | false matches (all out-of-library clips) |
|---|---|---|---|
| 6 | 2 | 61.7% | 13 / 432 |
| 6 | 4 | 60.4% | 11 / 432 |
| 6 | 6 | 52.7% | 6 / 432 |
| 8 | 2 | 53.7% | 7 / 432 |
| 8 (default) | 4 | 53.7% | 6 / 432 |
| 8 | 6 | 51.7% | 6 / 432 |
| 10 | 2 | 46.4% | 3 / 432 |
| 10 | 4 | 46.4% | 3 / 432 |
| 10 | 6 | 46.3% | 3 / 432 |
| 12 | 2 | 40.8% | 3 / 432 |
| 12 | 4 | 40.8% | 3 / 432 |
| 12 | 6 | 40.8% | 3 / 432 |
| 14 | 2 | 35.9% | 3 / 432 |
| 14 | 4 | 35.9% | 3 / 432 |
| 14 | 6 | 35.9% | 3 / 432 |

Where false matches come from: a key repeated all through a song (a bass note or drum figure at the song's tempo) meets the same repeated key in another song and piles votes onto one offset. The library keeps at most REP = 4 entries of a key in a song; with every entry kept (68939 entries instead of 62946), the same clips give 56.8% right and 13 / 432 false matches, against 53.7% and 6 / 432 with REP.

## 4. Level

5-second clips with 10 dB white noise, the clip's peak at -6 dBFS times the gain:

| gain | peaks a clip (median) | right |
|---|---|---|
| 1 (0 dB) | 49 | 83% |
| 1/4 (-12 dB) | 49 | 83% |
| 1/16 (-24 dB) | 49 | 83% |
| 1/64 (-36 dB) | 39 | 83% |

The peak threshold is an absolute log value (thr, a configuration register), so a quiet enough clip loses peaks; at the default it takes a clip far below full scale before that happens, since a 512-point FFT of a tone gains about 48 dB over one sample.

## 5. Library size

The same 5-second clips of songs 1-4 (5 dB white noise) against libraries of 4 songs and up; the same songs not in the library:

| songs loaded | entries | right | false matches (songs not in the library) |
|---|---|---|---|
| 4 | 7960 | 52% (0 wrong) | 0 / 48 |
| 8 | 17962 | 52% (0 wrong) | 0 / 48 |
| 16 | 39455 | 52% (0 wrong) | 0 / 48 |
| 27 | 62946 | 52% (0 wrong) | 0 / 48 |

A model-only library 4x the board's memory, every song loaded, a clip of each, 5 s, 5 dB:

| songs loaded | entries | right | false matches |
|---|---|---|---|
| 108 (4x the entries, 64k buckets, 3-bit tags) | 254096 | 70% (0 wrong) | 0 / 48 |

## 6. The microphone path

5-second clips through a PDM microphone model (2nd-order delta-sigma at 1.5625 MHz) and the board's decimation chain, against the same audio taken to 8.14 kHz by the /3 filter alone:

| added | through the microphone path | handed over directly |
|---|---|---|
| clean | 20 / 24 | 20 / 24 |
| white noise 5 dB | 19 / 24 | 20 / 24 |

This is the chain's own loss only: no loudspeaker, no room, no real microphone.

(164 s)

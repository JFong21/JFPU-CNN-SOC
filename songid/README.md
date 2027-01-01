# songid: a song recognizer in hardware

The Nexys A7 listens with its own PDM microphone (or takes clips of audio from a PC over
Ethernet) and says which song is playing, the way Shazam does, with no CPU: a 512-point FFT
spectrogram, the loudest spectral peaks paired into **landmark hashes**, each hash looked up in a
library of songs the PC loads over Ethernet, and a vote on **time offsets**: a song whose hashes
line up at one consistent offset is the one playing, and the offset says where in the song the
clip is. A VGA monitor shows the spectrogram with the peaks marked, the votes for each song and
the title. Learning guide: [docs/learn/90-song-recognizer.md](../docs/learn/90-song-recognizer.md).

The songs are synthesized (`model/si_music.py`: every song made from a seed, with its own tempo,
key, chords, melody, drums), so nothing copyrighted is needed or committed. `host/si_host.py` can
also fingerprint your own WAV files for the library.

| | |
|---|---|
| `model/si_model.py` | the specification: a bit-exact model of everything the board computes (spectra, peaks, pairs, keys, the library layout, the vote, the decision, the microphone's /3 filter, the screen, the datagrams) |
| `model/si_music.py` | the song synthesizer and the titles |
| `model/evaluate.py` | recognition against clip length, noise, another song, a room, level; false matches on songs not in the library; library size; the microphone chain: writes `model/results.md`, `results.png` |
| `model/gen.py` | writes `rtl/si_cfg.svh` (parameters) and `rtl/si_tables.svh` (window, filter taps, colours, fixed text) |
| `rtl/` | `si_front` (window, spectro's `sp_fft`, log power, frequency maxima, peaks), `si_pair` (pairs and keys), `si_match` (hash, bucket scan, offset vote), `si_engine` (sample ring, frames, decision, clear), `si_dec3` (24.4 kHz -> 8.14 kHz), `si_text`, `si_vga`, `si_core`, `si_udp` |
| `board/`, `constraints/`, `scripts/` | Nexys A7 top (netstack for Ethernet, beamformer's PDM front end), the Vivado build, the open-source estimate |
| `host/si_host.py` | build a library (synthesized songs or WAV files), load it, send clips, the demo (`--model` runs the model instead of the board), a WAV of a song to play to the microphone |
| `dv/` | model, core (engine, VGA pins, microphone pin) and whole-board tests against the model |
| `../formal/si_udp/` | the network side: writes stay inside their memories, flow control, replies (k-induction) |

Run: `make -C songid model | gen | test | board | formal | eval | demo | lint | est` (see the
Makefile header). Tests need Verilator 5 and `pip install numpy pytest matplotlib`; formal needs
`formal/setup.sh`.

## The numbers

| | |
|---|---|
| audio | 8,138 Hz (50 MHz / 32 / 16 / 4 / 3), 16 bits |
| spectrogram | 512-point FFT every 256 samples (31.8 frames a second, 15.9 Hz a bin), Hann window, L = 8 log2(power) |
| peaks | the largest value within ±10 bins and ±12 frames, L >= thr (160), bins 6..250 (95 Hz - 4 kHz), at most 3 a frame |
| pairs | each peak with the next peaks up to 32 frames later and ±31 bins, at most 4 pairs a peak; key = f1 (8 bits), f2 - f1 (6), dt - 1 (5) = 19 bits |
| library | 16,384 buckets (the key times an odd constant, top 14 bits) and 65,536 entries {song 5, time 13, tag 5}: about 25 two-minute songs; at most 4 entries of a key per song |
| vote | 8-bit counters for {song, offset / 4}, 32 songs x 2,048 offsets; a match when the best song has at least minv (8) votes and margin (4) more than the next |
| speed | about 16,000 clocks a frame, about 100x real time at 50 MHz; 65,536 clocks to clear the counters between clips |

## Protocol

Everything goes to UDP port 29000 on 192.168.7.10 (or 192.168.7.SW[7:0]). Every datagram starts
with a command byte and a 16-bit sequence number (big-endian) that the answer repeats:

| datagram | answer |
|---|---|
| `'A'` seq, int16 samples (big-endian, up to 700) | `'K'` seq 0 once taken |
| `'E'` seq: the end of the clip | `'R'` seq + the result (below) when it is decided |
| `'S'` seq: end the clip without a result (start afresh) | `'K'` seq 0 |
| `'W'` seq region addr(24 bits) data...: write library memory | `'K'` seq 0 |
| `'Q'` seq | `'T'` seq + 16 counters (32 bits each) |

`'W'` regions: 0 bucket ends (3 bytes each, address < 16,384), 1 entries (3 bytes, < 65,536),
2 title codes (1 byte, song x 16 + i < 512, chesshw's font), 3 configuration (2 bytes each,
address < 7: thr, minv, margin, dfloor, dshift, nsongs, win). A datagram of the wrong length,
an unknown command or a write that doesn't fit is answered `'K'` seq 1 and counted bad; `'A'`,
`'E'` and `'S'` while the microphone is the source (SW15 up) are answered `'K'` seq 2.

`'R'` (30 bytes): `'R'` seq, flags (bit 0 match, bit 1 from the microphone), s1, c1, s2, c2,
offset (16 bits, frames into the song the clip starts), seconds (16), frames (16), peaks (16),
pairs (16), hits (32: entries whose tag matched), votes (32), cycles (32: the engine's busy clocks).
Microphone clips are not answered over the network: their results are on the screen, the LEDs
and the 7-segment display (and in the `'T'` counters).

Counters (`'T'`): datagrams, bad, Ethernet samples, microphone samples, overruns, clips, matches,
frames, pairs, replies, replies dropped, library words written, the last clip's clocks, the
configuration packed, the switches, the stack's frame counts.

Answers go out one at a time after any received frame waiting in the stack; a newer answer
replaces one still waiting (counted as dropped), so the PC sends one request at a time and waits
for its answer, as `si_host.py` does. An `'E'` or `'S'` sent while a cut is still being worked off
waits at its first byte in the stack, and that holds back every answer until the cut is done, so a
PC that sends cuts back to back without waiting loses answers, results included
(`dv/test_adversarial.py` shows it). Only `'W'`, `'S'` and `'Q'` may be sent again after a timeout:
an `'A'` the board took whose answer got lost would put its samples in the clip twice, and a second
`'E'` cuts an empty clip and answers for that, so after a timeout `si_host.py` starts the clip
again from its `'S'`. Flipping SW15 in the middle of an `'E'` loses that answer.

Limits: a clip over the network is at most 2^21 samples (257 s): the engine counts frames in 13
bits, and past that the board and the model differ (`si_host.py` cuts clips there). Load a library
with SW15 down and no clip under way: while the bucket ends are half written, a bucket can end
before it starts, and the matcher then walks round all 131,072 entry addresses for that pair
(slow, and wrong votes, until the load is done; the model would find the bucket empty).

## Switches and lights

SW15 source (0 Ethernet clips, 1 the microphone: clips of `win` frames, 320 = 10 s by default),
SW14 which half of the microphone clock (0 the board's wiring), SW8 what the 7-segment display
shows (0 the last result: song, votes, clips; 1 microphone samples and overruns). LED7..0 the
microphone level, LED8/9 Ethernet receive/send, LED10 the engine working, LED11 the last clip
matched, LED15..12 the matched song's number.

## Results

See [model/results.md](model/results.md) (`make eval`) and the guide's "What it reaches".

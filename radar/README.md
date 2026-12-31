# radar: an FMCW radar signal processor in hardware

The PC simulates a 77 GHz FMCW radar looking down a street (cars and people moving at
different speeds, parked cars and poles standing still, receiver noise, a 12-bit ADC) and sends
its raw ADC samples over Ethernet, 512 samples a chirp, 128 chirps a frame. The Nexys A7 does
the rest in RTL, with no CPU: a range FFT for every chirp, a corner turn, a Doppler FFT for
every range bin, power and a log, a two-pass CFAR detector that finds targets against the
noise and the clutter, and it shows the range-Doppler map with the targets marked and listed on
a VGA monitor, and sends the detections back to the PC. Learning guide:
[docs/learn/84-radar-processor.md](../docs/learn/84-radar-processor.md).

| | |
|---|---|
| `model/rd_model.py` | the specification: a bit-exact model of everything the board computes (FFTs, windows, log, CFAR, the top 12, the marks, the screen, the datagrams) |
| `model/rd_scene.py` | written apart from the model: the radar physics (beat signal of each target, clutter, leakage, noise, ADC) and a floating-point reference processor (numpy FFTs, exact log or linear power, the same CFAR rules in float) |
| `model/evaluate.py` | map error against the float reference, false-alarm rate against the threshold, detection probability against SNR for the board and three float detectors, the street scene; writes `model/results.md`, `results.png` |
| `model/gen.py` | writes `rtl/rd_tables.svh`: windows, twiddles, the palette, the screen's static text |
| `rtl/` | `rd_fft` (streaming radix-2 FFT, R2SDF), `rd_range` (window, 512-point FFT a chirp, into the corner turn), `rd_doppler` (window, 128-point FFT a range bin, power, log map), `rd_cfar` (two passes, marks, target list) with `rd_rank` (top 12), `rd_text`, `rd_vga`, `rd_core` (frame control, counters), `rd_udp` (chirps in, targets and counters out), `rd_ram` |
| `board/`, `constraints/`, `scripts/` | Nexys A7 top (netstack for Ethernet), the Vivado build, the open-source estimate |
| `host/rd_host.py` | the moving street demo, configuration, counters (`--model` runs the model instead of the board) |
| `dv/` | model, FFT, core and whole-board tests against the model |
| `../formal/rd_fft/`, `../formal/rd_rank/` | the FFT stages against a textbook butterfly and the RAM delay line; the top-12 list (k-induction) |

Run: `make -C radar model | gen | units | test | board | formal | eval | demo | lint | est`
(see the Makefile header). Tests need Verilator 5 and `pip install numpy scipy matplotlib
pytest`; formal needs `formal/setup.sh`.

## The radar

| | |
|---|---|
| carrier, sweep | 77 GHz, 150 MHz in 25.6 us (5.86 MHz/us) |
| ADC | 20 MHz, 12 bits, real; 512 samples a chirp |
| chirps | 128 a frame, one every 30.4 us (3.9 ms a frame) |
| range | 256 bins of 1.0 m (0-255 m) |
| speed | 128 bins of 0.5 m/s (-32 to +31.5 m/s, + = moving away) |
| detector | log CFAR: along Doppler (training +-3..6) then along range (training +-3..10, cell averaging or greatest-of); threshold 1216/256 log2 units = 14.3 dB by default |

## Results

`make eval` (`model/results.md`):

- **The map against float.** On the street scene the board's log map is within 0.54 dB of the
  float reference (rms 0.11 dB) on every cell 20 dB or more over the median, after one constant
  for the whole map (the two are scaled differently).
- **False alarms.** On 600 noise-only frames (19.7 million cells), the default threshold gives
  1.3e-5 false targets a cell, 0.44 a frame.
- **Detection.** Targets at random ranges and speeds, 300 trials an SNR, all detectors at the
  same false-alarm rate:

| detector | SNR for Pd 0.5 | Pd 0.9 |
|---|---|---|
| the board (integer log CFAR) | 20.4 dB | 23.2 dB |
| float, the same log rule | 20.5 dB | 23.3 dB |
| float, linear cell averaging | 19.7 dB | 22.3 dB |
| ideal (noise power known, one cell) | 17.7 dB | 19.8 dB |

  The integer arithmetic costs nothing measurable against the same rule in float. Averaging logs
  instead of powers costs about 0.8 dB against linear cell averaging, the price of needing no
  divider and no 50-bit sums; any CFAR costs about 3 dB against knowing the noise exactly.
- **The street scene.** Four of the five moving targets are found and nothing else with the
  notch on; the fifth, 18 dB at 160 m (Pd about 0.12 on the curve), is just under the threshold
  (the float log detector catches it on this frame); targets slower than about 4 m/s near the parked cars are missed (their training cells sit on
  the clutter's ridge), and a 16 dB target at 200 m is missed, as the curve predicts.
- **The leakage.** The transmitter's leakage (1500 ADC steps, nearly DC) must not clip the range
  FFT: clipping spreads into the bins that share its butterflies (64, 128, 192 m). With the last
  4 range stages halving no 12-bit input can clip (`test_model.py` checks the worst cases); the
  earlier version halved only 3 and clipped on 42 of 100 such frames, finding 75 of 100 targets
  there with 0.59 other targets a frame, against 95 / 100 and 0.32 now.
- **Speed.** The range FFT keeps up with the chirps as they arrive; after the last chirp the
  Doppler pass, detector and reply take ~104,700 clocks (2.1 ms at 50 MHz). The Ethernet link
  needs ~11 ms a frame, so the board shows ~75 frames a second at best, about 0.3 of real time
  for this radar (a frame lasts 3.9 ms).

## Vivado

2023.2, commit 04c1ac4: 50 MHz met, WNS +1.835 ns (the text writer's field counter to its
character code, 15 levels), WHS +0.030 ns; 8,912 LUTs (14%), 8,339 flip-flops, 65 block RAMs
(48%), 68 DSPs. Not yet run on a board.

## Datagrams

To UDP port 28800, one per chirp, 1032 bytes: `'R' 'D' flags chirp(0..127) frame(16, big
endian) 0 0`, then 512 samples, int16 big endian. After chirp 127 the board answers the sender
(to the port it sent from) with `'R' 'D' 'T' n frame(16) total(16) cycles(32)` and n x `(range, d, L(16),
snr(16))`, the first n = min(total, 128) targets in row order (d = speed bin, speed = (d - 64) x
0.5 m/s; L and snr in 1/256 log2 units, 3.01 dB = 256). The board takes no chirp from the end
of a frame until the Doppler pass has read the corner turn (0.66 ms), so the PC waits for the
reply before the next frame (the stack drops what arrives meanwhile, counted as lost chirps).

Port 28801: `'Q'` answers `'R' 'D' 'S'` and 16 counters (u32, big endian): datagrams, bad,
lost chirps, frames, targets, replies, replies skipped, wait, cycles, fps, thresholds, config,
floor, switches, stack drops, targets cut (over 128). `'C'` and 12 bytes (thr_d(16), thr_r(16),
rmin, notch, go, floor(16), shift, 0, 0) sets the configuration from the next frame on and
answers the same way.

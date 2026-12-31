# 84. A radar signal processor in hardware

`radar/` turns the Nexys A7 into the digital half of a car radar. The PC plays the radio half:
it simulates a 77 GHz **FMCW** radar looking down a street, with cars and people moving at
different speeds, parked cars and poles standing still, receiver noise and a 12-bit ADC, and
sends the raw ADC samples over Ethernet, 512 numbers per chirp, 128 chirps per frame. The
board turns them into what a driver-assistance system wants: a list of targets with their
range and speed, found against the noise and the clutter. It shows the **range-Doppler map**
live on VGA with the targets marked and listed, and sends the list back to the PC. It's all
RTL, with no CPU: two streaming FFTs, a corner-turn memory, a log, and a **CFAR** detector.

What you'll meet:

- how an FMCW radar measures distance with a frequency sweep, and speed with the phase change
  from one chirp to the next
- the **beat signal**, why one FFT per chirp gives range and a second FFT across chirps gives
  speed, and what sets the bin sizes (bandwidth, chirp time, wavelength)
- windows (Hann), and why a target leaks into its neighbouring bins without one
- the **corner turn**: writing a frame row by row and reading it column by column
- a streaming radix-2 FFT (**R2SDF**: single-path delay feedback), its bit-reversed output and
  how to choose where it rounds and scales so the noise stays honest
- power, a piecewise-linear **log2** without a multiplier, and a **two-pass log CFAR**:
  thresholds that adapt to the local noise, guard cells, cell averaging vs greatest-of
- false-alarm and detection probability, and how to measure them against floating-point
  detectors on the same data
- checks: a bit-exact model, an independent float reference with its own physics, formal
  proofs of the FFT's stages and of the top-12 list

![the screen for the street scene: speed up the side (-32 to +31.5 m/s), range across (0-255
m), log power from black through blue, red and yellow to white. The bright row at 0 m/s is the
street standing still (parked cars, poles, the road), the green boxes are four of the five moving
targets, the ones the detector found (the fifth, 18 dB at 160 m, is the faint red spot just under
the threshold), listed under the map with range, speed and SNR. Rendered by the
model, which the RTL matches pixel for pixel; the frame counter and frame rate are made up for
the picture](img/84-screen.png)

## 84.1 Measuring distance with a sweep

A pulse radar times an echo: 1 m of range is 6.7 ns of round trip, so 1 m resolution needs
nanosecond timing and a big peak power. An **FMCW** (frequency-modulated continuous wave)
radar transmits all the time instead, a tone whose frequency sweeps up in a straight line, a
**chirp**: here 150 MHz (B) in 25.6 us (T), starting at 77 GHz, a slope S = B / T of 5.86 MHz
per microsecond.

The echo from a target at range R comes back tau = 2R / c later, so it is the same sweep,
delayed. At any moment the received frequency is behind the transmitted one by S tau. The
receiver multiplies the two (a **mixer**) and keeps the difference: the **beat signal**, a tone
at

    f_beat = S x 2R / c          (here 39 kHz per metre: 10 MHz at 255 m)

So range has become frequency, and a frequency is what an FFT measures. The ADC samples the
beat at 20 MHz, 512 samples over the 25.6 us chirp; a 512-point FFT of them has bins 1/T =
39 kHz apart, which is

    range bin = c / (2B) = 1.0 m

Resolution depends only on the bandwidth swept. The samples are real, so bins 256-511 mirror
0-255 and only 256 are kept: 0 to 255 m.

## 84.2 Measuring speed across chirps

A moving target changes its range a little between chirps. That barely moves the beat
frequency (0.5 m/s for 30 us is 15 um), but it turns the beat's **phase**: a range change of
half a wavelength (lambda = 3.9 mm at 77 GHz) is a whole turn of round-trip phase. So the
range FFT's bin for a target holds a complex number that rotates from chirp to chirp at the
**Doppler frequency** f_d = 2v / lambda.

A second FFT, across the 128 chirps of a frame, measures that rotation. Its bins are 1 / (128
Tc) apart, where Tc is the time from one chirp to the next. Choosing Tc = 30.4 us makes the
speed bin exactly

    speed bin = lambda / (2 x 128 x Tc) = 0.5 m/s,    range of speeds +-32 m/s

Faster than that wraps round (it **aliases**: a car at 40 m/s shows at 8 m/s), which is why real
radars mix chirp timings. A frame is 128 x 30.4 us = 3.9 ms.

The result is the **range-Doppler map**: 256 ranges x 128 speeds, each cell the power coming
back from that distance at that speed. Everything standing still lands in the middle row (0
m/s, row d = 64 here); a car driving away at 12.5 m/s sits 25 rows above it.

`radar/model/rd_scene.py` writes the beat signal of each target from these formulas (with the
small range-Doppler coupling a real chirp has), adds clutter (40 standing scatterers spread over
the street, with a slight spread in speed), some transmitter-to-receiver leakage at range 0, and
noise, and rounds to a 12-bit ADC. The same file has a floating-point reference processor:
numpy FFTs, exact powers, and the detector's rules in float.

## 84.3 Windows

An FFT assumes its input repeats forever. A tone that doesn't fit a whole number of periods in
the block has a jump at the block's edges, and its energy leaks into every bin: a strong
target's leakage (the first sidelobe is only 13 dB down) would bury a weak one nearby. So each
chirp is multiplied by a **Hann window** first, a raised cosine that goes to 0 at both ends:
sidelobes 31 dB down and falling fast, for a main lobe twice as wide (a target now covers about 3
bins). The Doppler FFT gets its own Hann window over the 128 chirps. The windows are tables in
Q15 (32767 = 1.0) generated by `model/gen.py`.

## 84.4 The streaming FFT

`rtl/rd_fft.sv` is one FFT design used twice: 512 points with 18-bit data for range, 128 points
with 25-bit data for Doppler. It takes one complex sample a clock (or slower, with gaps) and
gives one out, in the **R2SDF** (radix-2 single-path delay feedback) form: decimation in
frequency, log2 N stages in a row, each stage with a delay line of D = N / 2, N / 4, ... 1
words.

Stage s counts its inputs. During the first half of each block of 2D, a sample goes into the
delay line and out comes the difference stored half a block ago, times its **twiddle** W^k (a
complex rotation, cos - j sin, from a table). During the second half, the delay line's oldest
word a and the new sample b give the butterfly: out goes a + b, and a - b goes into the delay
line for later. So each stage adds D samples of delay, N - 1 in all, and the outputs come out in
**bit-reversed** order: position p of a block holds bin bitrev(p). Nobody reorders them here;
the writer just uses bitrev(p) as the address.

The multiply is a 4-clock pipeline after each stage that runs every clock with a valid bit, so
gaps in the input cost nothing. The last stage's twiddle is always 1 and the one before is 1
or -j (swap and negate), so they need no multipliers: 7 stages of 4 multipliers for 512
points, 5 for 128.

**Where to round.** A 512-point FFT can grow a value 512 times (9 bits). Range data is 18 bits
and a windowed 12-bit sample is ~14, so some stages must halve. The first version halved the
first three stages, and the noise floor came out 2.3 times (3.6 dB) above the float reference:
each early halving rounds, and that rounding noise is then amplified by every later stage like
the signal. Halving late instead puts the rounding where nothing amplifies it.

How many must halve is set by the biggest signal, not the typical one. Stage s adds up 2^(s+1)
windowed samples spread over the whole chirp, and the Hann window sampled at evenly spaced
points averages exactly 1/2, so stage s's output is at most 2^(s+2) x 2047 for a 12-bit ADC:
131,008 at stage 4, just inside 18 bits (131,071). Every later stage must halve to stay there:
stages 5 to 8, four halvings. The second version halved only the last three, and the radar's
own leakage (the transmitter heard directly, a near-DC tone of 1500 steps) clipped stage 5 on
about every other frame. A clipped butterfly spreads into every bin that shares it (here 64,
128 and 192 m): targets there were found 75 times in 100 instead of 95, with twice the false
targets (`make eval`, section 5). The fourth halving costs about 2% more noise (the map's
values are half as big, so the roundings weigh more), too little to show in the detection
curve.
Halving also needs the right rounding: rounding half up adds a tiny bias that piles up in the
0 m/s row (every chirp's bias is the same), rounding half away from zero biases magnitudes. The
FFT rounds **half to even** ((v >> 1) + (v & (v >> 1) & 1)), which has no bias, and the board's
map matches the float one within 0.54 dB on every strong cell.

The Doppler FFT never halves: 25-bit data has room for its 7 bits of growth.

## 84.5 The corner turn

The range FFT works on rows (one chirp), the Doppler FFT on columns (one range bin across all
chirps). In between, the frame sits in the **corner-turn memory**: 128 chirps x 256 bins x 36
bits (18 + 18), 32K words, 32 block RAMs, written as the chirps arrive (at address {chirp, bin})
and read back by columns ({chirp, bin} with the chirp counting fastest).

There is one buffer, not two. When chirp 127 is done the board stops taking chirps until the
Doppler pass has read the whole memory (257 blocks of 128 clocks: 0.66 ms; the last block is
zeros that push the last column out of the FFT). The PC waits for each frame's answer before
sending the next, so nothing is lost, and the board saves 32 block RAMs it doesn't have to
spare. A real radar, whose chirps don't wait, would double-buffer.

## 84.6 Power and a log without a multiplier

For each Doppler output the board needs power P = re^2 + im^2 (50 bits) and, for the detector
and the screen, its logarithm. A log turns the detector's ratios into differences and squeezes
50 bits into 14:

    L = 256 x (position of the leading 1) + the 8 bits after it

That is log2 P in units of 1/256, with straight lines between powers of two: at most 0.086
log2 units (0.26 dB) low, and monotonic. It needs a priority encoder and a shifter, nothing
else. The **log map**, 128 x 256 words of 16 bits (14 bits of L, a "target" bit and a "near a
target" bit for the screen), is the board's central memory: the detector reads and marks it,
and the VGA reads it through the second port of the same block RAMs.

## 84.7 CFAR: a threshold that follows the noise

A fixed threshold doesn't work: the noise is higher near strong clutter, after a gain change,
in rain. **CFAR** (constant false-alarm rate) detectors compare each cell with the cells around
it: estimate the noise from **training cells** on both sides, skip the **guard cells** right
next to the cell under test (a target spreads into them), and call it a target when the cell is
far enough above the estimate. The threshold is set by how many false alarms you'll accept.

Here it runs on the log map in two passes:

1. **Along speed**, for each range column: training cells at d +- 3..6 (8 cells; 2 guards each
   side, since a target between two bins spreads over 3), wrapping round as speed does. A cell
   is a **candidate** when L > noise_d + thr_d, it is a peak along speed (L > L[d-1], L >=
   L[d+1]), and it is outside the optional **notch** round 0 m/s, which hides everything
   standing still.
2. **Along range**, for each speed row: training r - 10..r - 3 and r + 3..r + 10. **CA** (cell
   averaging) uses the mean of both sides; **GO** (greatest of) uses the larger side's mean,
   which avoids false alarms at the edge of clutter at some cost in sensitivity. Near the edges
   of the range only the side that exists counts. A candidate is a **target** when L >
   noise_r + thr_r, it's a peak along range, and r >= rmin (the leakage at range 0-2).

Averaging logs instead of powers (a **log CFAR**) needs no 50-bit sums and no divider: the
threshold multiplication becomes an addition, the mean a sum and a shift. It is a little less
sensitive than averaging powers, which 84.10 measures.

`rtl/rd_cfar.sv` streams each pass through a shift register (13 words for pass 1, 21 for
pass 2) with the sums updated as cells enter and leave: 35,840 clocks for pass 1, 35,328 for
pass 2. Candidates go to a 32K x 1 bitmap between the passes. Targets are counted, the first 128
in row order are listed (range, speed bin, L, SNR = L - noise) into a target memory with two
banks (the reply sends one frame's while the next is written), and `rd_rank.sv` keeps the 12
with the highest SNR, sorted, for the text. Finally each listed target's cell gets its target
bit and the 8 round it the near bit, a read-modify-write per cell.

## 84.8 Around the processor

- **Input.** `rd_udp` takes the chirp datagrams from the Ethernet stack (`netstack/`) and
  streams the samples into `rd_range` (window, FFT, the kept bins into the corner turn).
  A chirp number that skips ahead counts the skipped chirps as lost; a frame always completes
  at chirp 127.
- **Frame control.** `rd_core` starts the Doppler pass after chirp 127, the detector after
  the Doppler pass, and the next Doppler pass only when the detector has finished; the
  detector reads the log map while the next frame's chirps come in. Simulation assertions check
  these interlocks on every run.
- **Output.** After each frame the target list goes back to whoever sent the last chirp, and
  port 28801 answers queries with 16 counters and takes a new configuration (thresholds, rmin,
  notch, CA/GO, the screen's colour scale) from the next frame on. Replies wait for the stack's
  receive side to be idle and for the wire time of the last reply, the lesson from guide 72.
- **The screen.** 640 x 480: the map at 2 pixels a metre and 3 lines a speed bin, a palette of
  256 colours, the target and near-target marks; text in 80 x 30 cells (the chess computer's
  font), with the fixed labels generated into a table and the counters and the top 12 written
  by `rd_text` (double dabble for the decimals) after each frame.
- **Speed.** Range keeps up with the chirps as they arrive (a chirp takes ~4,400 clocks on the
  wire and 1,024 in the FFT, zeros included). After chirp 127: Doppler 0.66 ms, detector 1.4
  ms, ~104,700 clocks (2.1 ms) to the reply at 50 MHz. The cable needs 11 ms for a frame's
  132 KB, so the board manages about 75 frames a second, about 0.3 of this radar's real time.
  Over Ethernet the link is the bottleneck, as in guides 72 and 82. With an ADC on the
  board's Pmod pins and a second corner-turn buffer, the processing itself would keep up: a
  chirp's FFT takes 20 us of its 30 us, the Doppler pass and detector 2.1 ms of a frame's 3.9.

## 84.9 How it's checked

1. **The model is the specification.** `radar/model/rd_model.py` describes every integer the
   board computes: the windows' rounding, every FFT stage's rounding and saturation, the bin
   order, the log, both CFAR passes, the ranking (ties to the earlier), the marks, the text and
   the pixels. `make -C radar model` checks its FFT against numpy's, the log against log2, the
   whole map against the float reference (rd_scene.py, written separately, with its own
   physics and numpy FFTs), the detector on simple cases, and the datagrams.
2. **The RTL against the model, bit for bit.** `dv/test_fft.py` runs the FFT alone (sizes,
   scaling, gaps between samples, full-scale inputs that saturate); `dv/test_core.py` runs the
   whole core on street frames, many-target frames that overflow the list, clipping ADC data,
   configuration changes between frames, missing chirps, and compares every target reply, the
   counters, the whole log map with its marks and a captured VGA frame with the model; `dv/test_board.py` does it
   through the board top with a simulated PC on the Ethernet pins, including frames sent too
   fast (the stack drops chirps, the board counts them).
3. **Formal.** `formal/rd_fft/` checks the FFT's stages bit for bit against a butterfly written
   from the textbook definition with its own twiddle constants: the last two stages (the -j
   stage and the plain one) with any gaps between samples, stage 0 with its RAM delay line and
   twiddles W^0..W^7, and the RAM delay line itself by k-induction with any gaps. A SAT solver
   is slow at two things here, proving two multiplier circuits equal and following a memory
   through arbitrary gaps, so stage 0's differences are checked at the multiplier's inputs and
   its run has no gaps; the delay-line proof covers the gaps, and the simulations cover the
   multiplication. `formal/rd_rank/` proves the top-12 list by k-induction: always sorted, the
   valid entries a prefix, and a watched entry stays until 12 stronger or equal ones push it out,
   never displaced by a later equal one. Six deliberate bugs (a stale delay-line read, a wrong
   twiddle index, halving that rounds up, a -j one clock late, ties that jump, a clear that
   forgets a slot) are each caught (`formal/mutate.py`).
4. **Detection.** `make -C radar eval` measures what the detector does, next.

## 84.10 Results

From `radar/model/results.md`:

- **False alarms.** 600 frames of noise only, 19.7 million cells: the default threshold of 1216
  (14.3 dB) gives 1.3e-5 false targets a cell, 0.44 a frame. Each 64 more (0.75 dB) divides the
  rate by about 3.
- **Detection probability.** A target at a random range and speed, 300 trials per SNR, with
  three float detectors calibrated to the same false-alarm rate on the same noise:

| detector | SNR for Pd 0.5 | Pd 0.9 |
|---|---|---|
| the board (integer log CFAR) | 20.4 dB | 23.2 dB |
| float, the same log rule | 20.5 dB | 23.3 dB |
| float, linear cell averaging | 19.7 dB | 22.3 dB |
| ideal (noise known, one cell) | 17.7 dB | 19.8 dB |

  The board's integers cost nothing measurable against the same rule in float. The log CFAR
  gives up about 0.8 dB against averaging powers, and any CFAR about 3 dB against knowing the
  noise exactly (8 training cells a side are a noisy estimate, and a target can fall between
  bins).
- **The street.** Four of the five moving targets are found, and with the notch on nothing
  else; the fifth (18 dB at 160 m, Pd about 0.12 on the curve) falls just under the threshold on
  this frame. Slow
  targets near the parked cars (1, 1.5 and 4 m/s) are missed: their speed training cells sit
  on the clutter ridge, so their threshold is high. A 16 dB target at 200 m is missed, as the
  curve says. Real radars handle the slow ones with clutter maps (remembering what the street
  looks like) and with angle, which tells a pedestrian from the lamppost next to them.

## 84.11 Try it

    make -C radar model units test board formal      # the checks (~3 min)
    make -C radar eval                               # false alarms and detection (~2 min)
    make -C radar demo                               # the moving street through the model

Vivado 2023.2 meets 50 MHz with 1.8 ns to spare (the worst path is the text writer, not the
DSP): 8,912 LUTs, 65 block RAMs (48%, mostly the corner turn and the log map), 68 DSPs.

On the board: build with `radar/scripts/build.tcl`, plug in Ethernet and VGA, give the PC
192.168.7.1, then `python3 radar/host/rd_host.py demo`. Switches 7-0 change the board's
address, switch 8 the 7-segment display (frames and targets, or lost chirps and dropped
replies), and holding the centre button shows the clocks per frame.

Things to try:

- `--notch 1` hides the 0 m/s row; `--go 1` switches the range pass to greatest-of. Watch what
  each does to the clutter's false targets and to the slow targets.
- `--thr 1088` against `--thr 1344`: count false targets per frame on the screen and compare
  with the table in results.md.
- A **clutter map**: keep an average of each cell over many frames and subtract it before the
  CFAR. Where would it go in the pipeline, and what does it cost in memory?
- Angle: a second receive antenna gives a second map; the phase difference between the two at
  a target's cell is its angle. What would the PC have to simulate, and the board compute?

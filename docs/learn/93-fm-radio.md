# 93. An FM radio with no CPU: stereo, RDS and a clock that drifts

`fm/` turns the Nexys A7 into an FM broadcast radio. You give it the whole FM band as numbers, it
picks one station, and you hear it on headphones plugged into the board's audio jack, in mono there
and in stereo on the PC. The VGA screen shows the band's spectrum with the station you're on marked,
the station's own signal (its **multiplex**) with the stereo pilot and the data subcarrier, how good
the signal is, and the text stations broadcast alongside the music: the station name ("ROCK 98"),
the song playing, the programme type, the time. A USB keyboard tunes it and seeks to the next station.

The board has no radio, so the PC plays the radio: it sends the board what a $30 USB radio tuned to
98.0 MHz would record (8-bit I/Q at 2.048 million samples a second, the `rtl_sdr` format) over
Ethernet. The samples come from a band generator written for this project or from a recording.
Nothing transmits: the board only listens to numbers.

What you'll meet:

- **FM demodulation** as "how fast does the phase turn", with a CORDIC and a subtraction
- **the stereo multiplex**: why a mono radio from 1960 still works, and how a 19 kHz pilot tone
  tells the receiver where the 38 kHz stereo subcarrier is, with a phase-locked loop
- **de-emphasis**: the treble boost every station adds and every radio takes away again
- **RDS**: 1187.5 bits a second hidden at 57 kHz, a Costas loop and a timing loop to find them,
  and a (26, 16) code that tells you where a block starts *and* fixes bursts of errors
- **two clocks that never agree**: the PC sends samples on its clock, the jack plays on the
  board's, and an **asynchronous sample-rate converter** keeps them from over- or underflowing
- **a spectrum analyzer** on the screen: a 512-point FFT shared between two displays
- measuring a receiver honestly against **GNU Radio** on exactly the same bytes

![the VGA screen from the RTL's own pins after three seconds of the demo band, tuned to CLASSIC (+100 kHz): the band with the tuned channel in yellow, the multiplex with its 19 kHz pilot, 38 kHz stereo and 57 kHz RDS, the station name and the signal. The stream has just ended, so the clock converter shows "wait" and one underrun; the radiotext needs a second agreeing reception and 3 s wasn't enough](img/93-screen.png)

## 93.1 What's in 200 kHz

An FM station moves its carrier's frequency up and down with the signal: 75 kHz for a full-scale
signal. What it sends is not just audio. It is the **multiplex** (MPX), a baseband signal up to
about 60 kHz:

| frequency | what |
|---|---|
| 30 Hz .. 15 kHz | L + R, the mono mix: what an old mono radio plays |
| 19 kHz | the **pilot**, a steady tone at about 9 % of full deviation: "this is stereo" |
| 23 .. 53 kHz | L − R, as double-sideband with no carrier, around 38 kHz = 2 × the pilot |
| 57 kHz | **RDS**, 3 × the pilot: 1187.5 bit/s of data, about 3 % deviation |

That layout is why stereo didn't break mono radios: a mono radio low-passes at 15 kHz and never
sees the rest. A stereo radio rebuilds the 38 kHz carrier from the pilot (doubling its phase), mixes
L − R back down, and solves L = ((L + R) + (L − R)) / 2, R = ((L + R) − (L − R)) / 2.

Stations also boost the treble before sending (**pre-emphasis**, a first-order high shelf with a
50 µs time constant in Europe, 75 µs in the Americas), because FM's noise rises with frequency; the
receiver's **de-emphasis** turns it back down, and the noise with it.

## 93.2 From 2 MHz of band to one station

The board gets 2.048 Msps of complex samples: the 2 MHz around 98.0 MHz, with stations anywhere in
it. `fm_mix.sv` shifts the wanted station to 0 Hz by multiplying by e^(−jφ), where φ is a 16-bit
phase that steps by `tune × 32` each sample (31.25 Hz steps, a 4096-entry sine table). Then three
half-rate filters (`fm_fir.sv`): two **half-band** filters (every other coefficient is zero, so they
cost half) and the channel filter, which passes ±96 kHz and stops ±128 kHz, down to 256 kHz complex.
Each filter is one multiplier time-shared over its taps, because the clock (50 MHz) is 24 times the
input rate: there is time to do a tap per clock.

All filter coefficients come from `fm_design.py` (windowed least squares, quantized, then checked
for the stopband the quantized taps really reach) and live in `fm_tables.svh`, generated, so the
model and the RTL can't disagree.

## 93.3 FM: how fast does the phase turn

The instantaneous frequency is the rate of change of the phase. `fm_demod.sv` finds each sample's
phase with a 16-iteration **CORDIC** (rotate the vector towards the x axis by ±atan(2^−k), adding up
the angles: shifts and adds only), in 20-bit binary angles where a full turn is 2^20. The
difference between two samples' phases, wrapped, is the frequency. Binary angles make the wrap
free: it is just the bits falling off the top. At 256 kHz, 2^16 of phase difference per sample
is 256 kHz, so the multiplex comes out as 16 bits at 3.90625 Hz per LSB (75 kHz = 19,200).

The CORDIC also gives the magnitude for free, which becomes the **signal quality**: its mean is the
carrier level, and its spread relative to the mean estimates the carrier-to-noise ratio (a clean FM
signal has a constant envelope; noise makes it wobble).

## 93.4 The pilot and stereo

`fm_pll.sv` is a second-order **phase-locked loop** on the 19 kHz pilot: a 32-bit phase accumulator
whose sine is multiplied with the multiplex; the product's low-frequency part is the phase error,
which nudges the phase (proportional, `<< 8`) and the frequency (integral, `>> 4`, clamped to ±250 Hz).
Locked, the loop's phase θ sits 90° behind the pilot, so sin(2θ) is exactly the 38 kHz carrier (with
a sign to keep track of), and L − R = −mpx · sin(2θ) · 267/128.

The same loop measures the pilot: the in-phase arm's average is the **pilot level** and the
quadrature arm's power is the **noise** near 19 kHz. Their ratio, the **pilot SNR** (in 1/16 octave
of power steps, 0.188 dB, from a Mitchell log2), drives everything stereo:

- stereo on above 12 dB pilot SNR, off below 9 dB (hysteresis)
- **blend**: how much of L − R to use, in sixteenths: (SNR − 30 dB) / 1.5 dB, so mono below a 30 dB
  pilot SNR and full stereo at 54 dB

Why blend? Stereo costs about 20 dB of noise: L − R sits at 23..53 kHz, where FM noise is much
stronger than at audio frequencies, and the receiver adds it to both channels. On a weak station
mono with a little separation is much nicer than noisy full stereo. The blend threshold was first
set at a pilot SNR of 18 dB; measuring showed that let auto mode's SINAD drop to 30 dB while the
station was still strong enough for 45 dB in mono, so it moved to 30 dB (93.9 has the numbers).

Both L + R and L − R are filtered and decimated by 4 and 2 (ST4, ST2) to 32 kHz. Then
`fm_aud.sv`: blend, the matrix, de-emphasis (a first-order IIR fitted at 32 kHz to the analog
50/75 µs response), and out = sat16((7y + 8) >> 4).

## 93.5 RDS: 57 kHz, two loops and a clever code

RDS sends 1187.5 bits a second as **biphase** symbols (each bit is a +/− pair of half-symbols) with
**differential** coding (a 1 means "changed from the last bit"), as double-sideband around 57 kHz
with the carrier suppressed. The receiver (`fm_rds.sv`):

1. mixes the multiplex with 57 kHz (exactly 57/256 of the sample rate, so a small table), and filters
   and decimates by 8 and 2 to 16 kHz complex
2. a **Costas loop** removes the remaining phase error. A Costas loop is a PLL for a signal with no
   carrier: the error is I × Q, which is zero when the signal lies on the I axis either way round,
   so the ±180° ambiguity stays. That's why RDS is differentially coded: flipping every bit doesn't
   change which bits *changed*
3. a **Gardner** timing loop finds the half-symbol (chip) boundaries: two strobes a chip by linear
   interpolation, the error is (late − early) × middle
4. biphase pairing: which two chips make a symbol? The receiver keeps the energy of both pairings
   and picks the stronger
5. differential decoding gives the bits

Then `fm_rdsblk.sv`. RDS groups are 4 blocks of 26 bits: 16 data bits and a 10-bit check word, XORed
with an **offset word** that says which block it is (A, B, C, C', D). So the syndrome of 26 received
bits is zero only for a block with the right offset in it, and "which offset" tells you where you
are. The receiver slides a 26-bit window bit by bit until two blocks in a row have the syndromes
of consecutive offsets: **block sync**. After that it reads block after block and only loses sync
after 20 bad blocks.

The same code **corrects bursts**. The (26, 16) code corrects any error burst of up to 5 bits. The
receiver subtracts the expected offset from the syndrome; if what's left is the syndrome of a burst
(a 1024-entry table from `gen.py`, checked in `test_model.py` to hold exactly the 1..5-bit bursts,
all different), it flips those bits. Correcting 5 bits also turns more wrong blocks into "corrected"
ones, so the keyboard sets the maximum (0..5, default 2, like most receivers).

`fm_rdsdec.sv` turns groups into text: group 0A carries 2 characters of the station name (PS) per
group, 2A 4 characters of radiotext, 4A the clock time (Modified Julian Day, hours, minutes, local
offset). Every character is shown only after two receptions agree, so one corrupted group doesn't
flash a wrong letter. The same goes for PI (the station's code) and PTY/TP. Things that can't wait
for a second copy need clean blocks, ones that needed no correction: the radiotext A/B flag (a change
clears the text) and TA need a clean block B, and the clock time clean B, C and D, because it comes
only once a minute. The reason is in the numbers. A burst correction of a block that noise has
wrecked is wrong about one time in twenty with the 2-bit fix (51 of the 1024 syndromes are
correctable) and about one time in three with the 5-bit fix. The first version showed any corrected
PI, PTY and clock time straight away: at 10..12 dB CNR a wrong PI was on screen for 2..20 % of the
time, and at 12 dB a clock time appeared, and stayed, on a station that sends none (the review
found it; `fm/model/rds_screen.py` measures it).

## 93.6 Two clocks that never agree

The PC sends samples at its own 2.048 MHz, as measured by its own crystal; the board's jack plays at
50 MHz / 1024 = 48,828.125 Hz by the board's crystal. Crystals are off by tens of ppm, and the network
delivers in bursts. If the board just played at its rate, a buffer would fill or empty within
minutes. So `fm_asrc.sv` is an **asynchronous sample-rate converter**:

- the 32 kHz mono audio goes into a 2048-sample buffer
- each output tick reads the buffer at a fractional position, interpolating with a 32-tap filter
  stored as 64 phases (and linear interpolation between phases)
- the read step starts at 32/48.828 and is adjusted by a **PI loop** on the averaged buffer fill: if
  the buffer creeps up, read a little faster. It settles in about 4 s and then follows the real
  clock ratio, which it reports (the screen shows the ppm)
- it starts only once 1056 samples have come in since reset (the buffer RAM isn't cleared, so it
  must not read old contents) and resyncs if the fill ever leaves 32..1984

In the model at ±300 ppm with arrival jitter, the THD+N as an analyzer's notch sees it stays at
about −84 dB (93.9). Then volume and synth's interpolating delta-sigma (guide 53) drive the PWM pin.

## 93.7 The screen

`fm_spec.sv` is one 512-point complex **FFT** (radix 2, 6 clocks a butterfly, Q14 twiddles, a Hann
window), used in turn for the band (the raw I/Q: 512 bins of 4 kHz over 2.048 MHz) and the
multiplex (real input: bins 0..255 cover 0..128 kHz). Each bin's power goes through a log2 and a
running average into a 768-entry level RAM, which the display reads as bars. The same RAM serves
**seek**: Up/Down steps 100 kHz at a time and stops at the first channel whose level is over a
threshold.

`fm_text.sv` turns 33 live values into characters in a 256-slot RAM: the tuned frequency, carrier
level, CNR, pilot SNR, blend, RDS block rate, PI, PTY name, clock, counters... each with its own
format (signed, zero-padded, hex, text), by double dabble (binary to decimal with shifts and adds of
3). A 60 × 80 template says which cell shows which slot, fixed text, the station name or radiotext.
`fm_disp.sv` draws 640 × 480 from those: the spectra as bars, the tuned channel marked, a grid at
19/38/57 kHz on the multiplex, and the station name at double size.

## 93.8 Checks

| check | what it shows |
|---|---|
| `make -C fm model` (6 tests) | every encoded RDS block has its offset's syndrome; the burst table holds exactly the 1..5-bit bursts; encoder → decoder gives back the station's data; a clean stereo station end to end; tables current; datagrams; the screen's number formats |
| `make -C fm test` (11 + 1 long) | the core against the model sample for sample: multiplex, L, R, every RDS chip, block and group; clean stereo, a weak mono station with sample gaps, a crowded band, a mono station, and 2.5 s of RDS with clock time; the ASRC output for output at +300 and −700 ppm, an overrun, pauses; the FFT, level RAM and seek; the text for 40 random states; a whole VGA frame off the pins |
| `make -C fm board` (2) | the whole board with a PC on its Ethernet pins and a keyboard on its PS/2 pins: audio and groups == model, the 24 counters, keys changing the settings, the jack's pin, a screenshot; junk datagrams of every kind in between |
| `make -C formal fm_udp` | the network side for any datagrams (below) |
| `make -C fm eval` | the measurements in 93.9, against GNU Radio |

The band generator (`fm_tx.py`) shares no code with the receiver: it builds the multiplex at
228 kHz (not 256) in floating point, with its own RDS encoder and CRC, pre-emphasis, a 15 kHz
low-pass, FM modulation, neighbours, echoes with Doppler, noise and an 8-bit converter.

**The proof.** `formal/fm_udp` checks by k-induction, for any bytes in any datagrams at any pace,
any back-pressure and any audio rate: the stack is held only at a sample datagram's first byte, the
sample FIFO never overflows and its silence marks ask for 1..64 × 512 samples, a configuration is
announced only from a 'C' with all 12 bytes in, the audio FIFO holds at most 512 frames and an audio
datagram starts only with 256 there, replies are well-formed AXI-Stream of exactly 99 or 1056 bytes
with their magic, and each reply starts only when nothing waits in the stack and the previous
reply's wire time (counted by the harness on its own) has gone by. `formal/mutate.py` plants 8 bugs
in `fm_udp` and the proof catches all of them.

Found during the work, all in simulation against the model:

- the FFT's imaginary input was never loaded (the band spectrum was only right for real signals), a
  9-bit butterfly distance kept in 8 bits, and the seek answer a clock early
- the display read the level RAM for the wrong pixel: a registered RAM answers the pipeline stage
  *after* the one that gave the address
- the ASRC read its uncleared buffer RAM right after reset (random clicks on the board): it now
  waits for the buffer to be primed
- the spectrum's level RAM wasn't cleared either (random bars until every bin had been averaged
  in): it's cleared for 768 clocks after reset
- the RDS test encoder never sent PS segment 0 once clock-time groups were on (a test bug, but it
  meant the station name was never complete)
- the blend threshold, above

## 93.9 What it reaches

`make -C fm eval` (the bit-exact model, so the board's own answers; full tables in
`fm/model/results.md`), against GNU Radio 3.10's `wfm_rcv_pll` (its stereo FM receiver, behind a
channel filter of about the same width) fed exactly the same bytes. CNR is carrier-to-noise in
200 kHz; SINAD is measured on a 1 kHz tone at 25 % deviation per channel, separation with the tone in
L only.

| CNR | SINAD auto | forced mono | forced stereo | GNU Radio | separation stereo | GNU Radio |
|---|---|---|---|---|---|---|
| 9 dB | 37.6 | 37.6 | 18.1 | 18.9 | 46.9 | 33.6 |
| 15 dB | 44.8 | 45.0 | 24.4 | 25.3 | 54.6 | 34.6 |
| 24 dB | 42.5 | 53.9 | 33.4 | 34.3 | 57.9 | 34.9 |
| 30 dB | 43.8 | 59.9 | 39.3 | 40.2 | 57.4 | 35.0 |
| 40 dB | 49.1 | 69.0 | 48.7 | 49.4 | 59.3 | 34.9 |
| 50 dB | 55.0 | 74.5 | 55.0 | 55.1 | 58.9 | 35.0 |

- **Stereo noise**: in forced stereo this receiver is about 0.9 dB noisier than GNU Radio at every
  CNR. It's a fixed gap, so probably its L − R path's filtering or gain, not the PLL.
- **Separation**: 57..61 dB against GNU Radio's 35 dB. Probably GNU Radio's pilot path leaves a small
  phase or gain error in its 38 kHz carrier (not checked); here the PLL's doubled phase is used directly.
  GNU Radio's figure doesn't move with the signal, so this is a property of its stock `wfm_rcv_pll`
  block, not of software receivers: a better-built GNU Radio flowgraph could do better.
- **Auto blend**: GNU Radio always plays full stereo, so below 40 dB CNR it is 10..25 dB noisier
  than the blended output. Above a 54 dB pilot SNR (about 42 dB CNR) this receiver is full stereo
  and matches it. Between the two, auto trades separation for noise: 42..46 dB SINAD with 0..18 dB
  of separation. That's a choice, not a result: `BL_LO` moves it.
- **RDS**: no block errors at 16 dB CNR and up; 10 % at 13 dB; gone below 10 dB. Fed GNU Radio's
  multiplex, the same RDS decoder does the same, except at 14 dB, where this receiver lost sync once
  (9.8 % against 1.7 %). At 10..14 dB, 4..14 blocks per run were "corrected" into the wrong data
  (with the 2-bit burst fix; GNU Radio's multiplex gives the same counts). Two agreeing receptions
  (PS, radiotext, PI, PTY) and clean blocks (clock time, radiotext A/B, TA) keep those off the
  screen. `fm/model/rds_screen.py` counts the groups during which the screen shows something wrong
  (4 runs of 30 s a CNR; the station sends no clock time). Before the review's fix and after:

  | CNR | groups | wrong PI | wrong PTY/TP | wrong PS/RT letter | RT wiped | clock time shown |
  |---|---|---|---|---|---|---|
  | 10 dB | 537 | 107 → 0 | 97 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |
  | 11 dB | 1272 | 104 → 0 | 59 → 0 | 0 → 0 | 1 → 0 | 0 → 0 |
  | 12 dB | 1362 | 24 → 0 | 16 → 0 | 0 → 0 | 0 → 0 | 278 → 0 |
  | 13 dB | 1366 | 5 → 0 | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |
  | 14 dB | 1367 | 2 → 0 | 1 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |
- **A neighbour 200 or 400 kHz away**: 20 dB stronger costs 5 dB (GNU Radio: 11 dB), 30 dB stronger
  nothing more (GNU Radio drops to 28 dB SINAD), and at 40 dB stronger this receiver still has
  28..34 dB of SINAD (GNU Radio 17) but RDS is gone. This mostly compares channel filters: the
  one `gr_ref.py` gives GNU Radio (firdes Hamming, 155 taps) is about 64 dB down at 200 kHz, the
  board's CH about 76 dB. A sharper filter in GNU Radio (Kaiser or Blackman, more taps) would close
  most of the gap. Forced stereo SINAD is the like-for-like row.
- **Multipath**: one echo 1..6 µs and 6 dB down costs nothing in mono (better SINAD than GNU Radio
  throughout). Separation falls with the echo's delay for both; with a moving echo (2..5 Hz Doppler)
  the pilot SNR falls, so the blend goes to mono (separation ~1..10 dB) while GNU Radio stays in
  stereo (35..45 dB of separation, with lower SINAD). A 10 µs echo 3 dB down stops RDS here (RDS wasn't
  measured through GNU Radio in this test).
- **The clock converter** (model, 20 s runs, second half): THD+N −83.7 dB with the stream 0, ±100 or
  ±300 ppm off and blocks arriving up to 64 samples late; 10 s in, its ratio is within about 11 ppm of the
  true one (the loop is slow and still settling) and it never underruns. An analyzer with a ±1 Hz notch would see −55 dB at ±300 ppm: the
  loop's slow wander, below 1 Hz, which the ear doesn't hear.

Be careful with all of this: every band came from this project's own generator. It shares no code
with the receiver, but a real band has fading, real music, and stations with real RDS encoders. No
real recording was used. The RDS comparison uses this project's own RDS decoder on both sides: the
plan was to compare against redsea (an independent RDS decoder), but building it in the container
used for this work wasn't allowed.

**Speed.** The core takes a sample every 20 clocks at most; the PC sends one every 24.4 (2.048 Msps
at 50 MHz). So there is about 20 % headroom, and the sample FIFO absorbs the network's bursts.

On the chip: not built in Vivado yet (it runs on another PC). The open-source estimate
(`make -C fm est`, guide 31: Yosys and nextpnr-xilinx) says 14.8k LUTs (Yosys counts about 20 %
high), 10.0k flip-flops, 79 DSPs, 23 RAMB36 + 10 RAMB18, and a worst logic path of about 13.1 ns
(the ASRC's loop) against the 20 ns clock. nextpnr placed and routed it at 44.6 MHz; it is usually
30..45 % pessimistic, so 50 MHz should close, but that is for Vivado to say.

The review ran nextpnr again with two seeds: 37.8 and 41.6 MHz, both with the same worst path, which
depth.py ranks low because it doesn't weigh DSP cascades: the demodulator's signal-quality variance
did the deviation (an adder), its square (a 44 × 44 multiply, two DSPs in a row) and the running
average (a 52-bit adder) in one clock, 26 ns. It only needs an answer once per demodulated sample
(every 160 clocks), so it now takes three clocks, same numbers: 47.5 and 45.3 MHz. The worst paths
left are the RDS loop update (21 ns, 15 ns of it routing) and netstack's engine (22 ns, almost all
routing), both places where Vivado's router does much better than nextpnr's.

The first estimate was 30.8 MHz. Four paths were split over two clocks, each checked to stay bit exact:

- the output scaling, out = (7y + 8) >> 4, made a 43 × 43-bit multiplier (three DSPs in a row) for
  a multiply by 7: now 8y − y, a clock after the de-emphasis filter
- the ASRC's loop did the fill average, the integral and its clamp, the step and the new read
  position in one clock: now two
- the RDS loops shifted their errors by a variable amount, clamped them and updated four
  registers in one clock: the update is now a clock later
- the screen's CNR took two 64-bit logarithms, a subtraction and a multiply in one clock: the
  logarithms are now registered first

Estimates, not sign-off.

## 93.10 Try it

- `make -C fm demo` streams 10 s of the demo band (seven stations round 98.0 MHz, one mono, one weak,
  one with an echo) through the model, tuned to ROCK 98 (−200 kHz), prints RDS and writes
  `fm/demo.wav`. `TUNE=+900` is FPGA FM, `TUNE=+600` the mono station.
- With a board: `python3 fm/host/fm_host.py demo --seconds 60 --wav out.wav`, then tune with the
  arrow keys on the board's keyboard and watch the screen. `fm_host.py send rec.bin` plays a
  recording made with `rtl_sdr -f 98000000 -s 2048000 rec.bin` (or `--rate 2400000` for one made at
  2.4 Msps: it's resampled on the PC). Check the recording's licence before sharing anything from it.
- Force stereo (M) on the weak station and listen to the noise; then auto. That's the blend.
- Set the burst fix to 0 and then 5 (`fm_host.py config --maxb 5`) on a weak station: do more blocks
  get through, and does any wrong text appear?
- Change `BL_LO` in `fm_model.py` back to 96, regenerate, and rerun the evaluation: where does auto
  mode's SINAD go?

# 56. A GPS receiver: finding satellites below the noise and working out where you are

A GPS receiver is a radio, a set of very patient correlators, and a small physics problem.
This guide builds one for the Nexys A7: hardware that finds the satellites and follows their
signals on 12 channels, and firmware on the RISC-V core that reads their messages and solves
for the position. The board has no GPS antenna or radio, so the samples come from a
recording, played to the board over Ethernet by a PC. In simulation the recording is made by
our own signal simulator, which also knows the true answer, so every fix can be checked.

Files: everything under `gps/` (README there), `fw/gps.c` + `fw/gps_nav.h` + `fw/gps_math.h`,
`board/nexys_a7_gps_top.sv`. Slot 8 of the SoC (`GPS = 1` in `rtl/soc_fabric.sv`).

## 56.1 What GPS actually measures

Each satellite sends the time on its clock, over and over. Your receiver notes when each
message arrives on *its* clock. Arrival minus sending time, times the speed of light, is the
distance, plus an error: your clock is cheap and wrong by some unknown amount `b`. So each
satellite gives one equation

    |satellite position - your position| + c·b = c·(time received - time sent)

with four unknowns: x, y, z and b. Four satellites are enough; more give a least-squares
answer. That's why the receiver's clock doesn't need to be good: its error is just one more
thing to solve for. The measured distance including the clock error is called the
**pseudorange**.

The satellites' positions come from the satellites themselves: each broadcasts its own orbit
(the **ephemeris**: about 16 numbers describing an ellipse and how it slowly turns), valid for
a few hours.

## 56.2 The signal: well below the noise

The L1 C/A signal is a carrier at 1575.42 MHz, flipped in phase by two things multiplied
together:

- the **C/A code**: 1023 "chips" at 1.023 MHz, repeating every 1 ms, different for each
  satellite (PRN 1-32). Each code comes from two 10-bit shift registers (G1, G2), and
  `gps/model/gpslib.py` checks all 32 against the spec's table of first chips.
- the **navigation data**: 50 bits per second, so each bit lasts 20 code periods.

What arrives at the antenna is about -130 dBm, roughly 1/100 of the noise power in the
2 MHz bandwidth. You can't see it in the samples at all. You find it by **correlation**:
multiply the samples by a local copy of the right code at the right delay, and add up. Noise
adds up like a random walk (√N), the signal adds up straight (N), so after 1 ms (2048 samples)
the signal stands ~10x above the noise at a typical strength.

Signal strength is given as **C/N0** in dB-Hz: open sky 45-50, under trees 30-40, indoors
below 30. After coherent integration over T seconds the SNR is about C/N0·T, so 1 ms at
45 dB-Hz is 31,600·0.001 ≈ 32 (15 dB).

The receiver has to match three things at once: the **code delay** (where in the 1 ms the code
starts: that is the measurement we want), the **Doppler** (the satellites move at ~4 km/s,
shifting the carrier by up to ±5 kHz, plus our oscillator's error) and later the **carrier
phase**.

## 56.3 Samples, and where they come from

The format is what small GPS front-end chips put out: complex baseband at 2.048 MHz, 2 bits
for I and 2 for Q (values -3, -1, +1, +3). 2.048 MHz makes one code period exactly 2048
samples, which keeps every counter simple. Two bits lose only ~0.55 dB against infinite
precision, when the threshold between "1" and "3" sits at one standard deviation of the noise.

`gps/model/gpssim.py` makes the recordings. It places 30 satellites in realistic orbits
(made-up ephemerides, real equations), works out for every millisecond the exact time each
signal left its satellite (light time, the Earth turning while it flies, satellite clock
errors, relativity), generates the code, carrier and nav bits with those delays, adds noise,
quantizes, and writes a `.json` with the truth (antenna position, each satellite's Doppler and
code phase). It's the reference everything is checked against, so it uses the spec's
equations directly and none of the receiver's code.

On the board, `gps/host/gps_stream.py` sends a recording as UDP datagrams (a sequence number +
1 ms of samples) at the real rate, 1 MB/s. `gps_udp.sv` takes them off the netstack UDP/IP
stack (`netstack/docs/learn/`) and, if a datagram goes missing, pushes the same number of blank
bytes so every later sample is still at the right time. A tracking loop rides through a 1 ms
hole; it does not survive the signal suddenly being 1 ms early.

## 56.4 Acquisition: a search in two dimensions

To start tracking a satellite we need its code delay (2046 half-chip steps) and its Doppler
(±7 kHz in 500 Hz bins: 29 bins). That's ~60,000 cells per satellite. For each one, correlate
and add up K milliseconds.

`gps_acq.sv` does this from a 16 ms **snapshot** of the samples (a 32768 x 4-bit RAM, so the
channels can keep running while the search works). For one carrier bin it:

1. runs a carrier NCO over the snapshot and wipes the carrier off each sample;
2. feeds the result past a **shift register of the code** 128 samples long: 128 multipliers
   and adders, one per code delay, so one pass over K ms checks 128 delays at once;
3. squares and adds I and Q after each millisecond (non-coherent: the nav bit might flip
   between milliseconds, and an unknown phase doesn't matter after squaring);
4. keeps the largest cell and the total of all cells.

16 passes cover the 2048 delays; 29 bins the Doppler range. A pass takes 2048·K + 128 clocks,
so a whole 4 ms search of one PRN is 29 x 16 x 8320 clocks = 39 ms at 100 MHz.

**Is it there?** The firmware compares the peak with the average cell: with K = 4, a peak
6x the average. That threshold comes from statistics: noise-only cells follow a chi-square
distribution with 2K degrees of freedom, and 6x makes it unlikely (~0.6%) that any of the
59,000 noise cells of an absent satellite gets there. Adding more milliseconds averages the
noise down, so the **same** false-alarm chance at K = 16 needs only 2.9x. `fw/gps.c` searches
every PRN with K = 4 first (fast, strong signals), then, while channel slots are still free,
again with all 16 ms (153 ms a PRN, signals down to ~35 dB-Hz instead of ~41).

A **fine search** then tries 21 Doppler bins 50 Hz apart around the winner, on one block of
delays. Honestly, 1 ms of coherent integration can't tell 50 Hz apart very well (its
frequency response is ~1 kHz wide), so the start frequency is often 50-150 Hz off. The
tracking loops' pull-in handles that.

## 56.5 Tracking: three loops per satellite

A channel (`gps_chan.sv`) keeps two NCOs: the **code NCO** (a 10-bit chip counter + a 32-bit
fraction, stepped once per sample) and the **carrier NCO** (32-bit phase; its top 3 bits pick
one of 8 phases from a small cos/sin table). For each sample it wipes the carrier off and
multiplies by the code at three delays: **early** (half a chip ahead), **prompt** and **late**
(half a chip behind), adding into six 16-bit sums (I and Q of each). At the end of every code
period (an **epoch**, 1 ms) it hands the sums to the loop engine.

The loop engine (`gps_loop.sv`) is shared by all 12 channels: one small sequential datapath
with a 16-step CORDIC (angles and magnitudes), a restoring divider and one multiplier. Per
update (~125 clocks; 12 channels use 1.5% of the clock) it works out:

| loop | error | what it steers |
|---|---|---|
| PLL (phase) | atan(Q/I) of the prompt, two-quadrant so a data bit's 180° flip doesn't matter (a Costas loop) | carrier NCO, through a 2nd-order filter |
| FLL (frequency) | how far the phase turned from the last prompt to this one | the carrier frequency integrator (pull-in) |
| DLL (code) | (\|E\| - \|L\|) / (\|E\| + \|L\|): the early/late envelopes balance when the prompt is on the peak | code NCO, plus the carrier frequency / 1540 (carrier aiding: the code Doppler is the carrier Doppler scaled) |

The loop filters are integers: `gpshw.loop_gains()` turns noise bandwidths in Hz into an
18-bit gain and a shift for each term. There are three gain sets: **pull-in** (wide: 25 Hz
PLL, 10 Hz FLL) for the first 300 ms, **tracking** (15 Hz PLL, 2 Hz FLL), and the **bit loop**.

A detail that made the RTL testable: a channel's new NCO words always take effect at the
**end of its next epoch**. So it doesn't matter when, or in which order, the engine serves
the 12 channels; the result is the same integers every time, and the Python model doesn't
have to copy the engine's timing.

**Bit sync**: after pull-in, the engine counts, for each of the 20 possible millisecond
positions, how often the prompt's sign flips there. Nav bits only change on 20 ms
boundaries, so one position collects the flips; the first to reach 12 wins. From then on it
adds up each bit's 20 prompts and pushes a **record** {channel, epoch number, sum I, sum Q}
into a FIFO for the CPU.

### The bit loop, and why it matters for weak signals

The first version ran every loop on 1 ms sums. It worked at normal strength and lost every
channel when the signals faded to 32 dB-Hz. The study (`gps/docs/weak.md`) pinned it on the
FLL: the phase change between two 1 ms prompts is almost pure noise there, and even a 2 Hz
frequency loop turns that into ~10-15 Hz of frequency jitter, which throws the phase loop off.

Once the bit edges are known, though, a whole 20 ms bit can be added up **coherently**: 20x
the integration, 13 dB more SNR per update. The bit loop does exactly that: at each bit
boundary the carrier loop updates once, with the PLL error of the bit's I/Q sums (5 Hz
bandwidth, no FLL), and holds the same NCO word in between. The code loop still updates every
millisecond. It costs a third gain set, a 16-bit "held error" per channel and a few muxes. The
result: channels that used to drop at 32 dB-Hz now hold to 26 and keep producing fixes to
28 (section 56.9).

## 56.6 Reading the navigation message

The firmware (`fw/gps.c`) pops records and takes each bit's sign. 300 bits make a
**subframe** (6 s): 10 words of 30 bits, each ending in 6 parity bits computed from its 24 data
bits and the last two bits of the previous word (Hamming-style, IS-GPS-200 table 20-XIV). The
PLL locks at either 0° or 180°, so every bit may be inverted; the 8-bit preamble 10001011 at
the start of each subframe (or its inverse) tells which. The firmware looks for the preamble,
checks the parity of the first two words to be sure it isn't a coincidence, and from then on
decodes subframe by subframe.

Word 2 (the HOW) carries the **time of week** of the next subframe. Subframes 1-3 carry the
satellite's clock correction and ephemeris, in fixed-point fields with odd scale factors
(2^-31 semicircles and the like). `fw/gps_nav.h` is written without any hardware access, so
`gps/dv/test_gps.py::test_fw_nav` compiles it on the PC and checks it against `gpslib.py`.

## 56.7 From code phase to position

Every second the hardware **latches** every channel's code phase (chip + 16 fraction bits)
and epoch count at the same sample. For a channel whose subframe start the firmware knows, the
transmit time follows by counting:

    t_sent = (TOW of that subframe) + (epochs since its first bit) x 1 ms + chips / 1.023 MHz

The firmware then, in double precision (soft-float on the RV32IM core):

1. puts each satellite where it was at t_sent (Kepler's equation, then the harmonic
   corrections, then rotation into the Earth-fixed frame, IS-GPS-200 table 20-IV), and
   corrects t_sent by the satellite's clock (polynomial + relativity + group delay);
2. turns the satellite position by the Earth's rotation during the ~70 ms flight (the
   Sagnac correction: 30 m if forgotten);
3. solves the four unknowns by Gauss-Newton least squares (4x4 normal equations, usually 2
   iterations from the last fix), and reports latitude, longitude, height, the number of
   satellites and the **GDOP** (how much the geometry amplifies range errors).

The very first fix guesses the receive time as the latest transmit time + 75 ms; after that
the receiver's own corrected clock gives it. A fix takes about 3.7 M cycles (37 ms at 100 MHz).

## 56.8 Why split it this way

The hardware does what has to happen for every sample (2 million a second through 12
channels of 6 correlator sums: ~150 million small multiply-adds a second) and for every millisecond per channel (the loops,
because a loop that waits too long goes unstable). The firmware does everything that happens
per bit (50 a second) or per second, where flexibility wins: the decoding, the satellite
bookkeeping, double-precision math. Acquisition is half and half: the 128-lane correlator in
hardware, the decisions (which PRN, which threshold, when to search again) in firmware.

## 56.9 Results

All in simulation. Whole chip (`make gps-soc-test`): a 25 s recording with 15 satellites at
41-50 dB-Hz, 12 tracked; the first fix comes at 21 s (subframes 1-3 take 18 s after the first
subframe boundary) and the 4 fixes are 0.6-1.6 m from the true antenna position. That is
the receiver's own noise only: `gpssim.py` adds no ionosphere or troposphere delay, no
multipath, and its satellites fly exactly the orbits and clocks they broadcast, so on a real
recording expect several metres more (the firmware doesn't correct the atmosphere yet). The Python
receiver started from the firmware's own channel starts gets the same 4 fixes to under 1 mm,
which checks the RTL, the firmware's decoding and its solver in one go. Over simulated
Ethernet (`make gps-eth-test`) the same chip acquires and tracks all 12 and decodes subframes,
with a datagram lost on purpose and filled.

Weak signals (`gps/docs/weak.md`, the bit-exact model):

| | cold start (all satellites at that level from the start) | after a fade (tracking first, then down to that level) |
|---|---|---|
| 42 dB-Hz | 1.5 m rms, 12 satellites | |
| 37 dB-Hz | 4.5 m, 9 satellites on average | |
| 35 dB-Hz | 6.1 m, 6 satellites (the 16 ms search finds 7 of 15) | |
| 33 dB-Hz | no fix: only 2 satellites found | |
| 32 dB-Hz | | 4.7 m, 12 satellites (1 ms loops only: all lost) |
| 28 dB-Hz | | 7.4 m, 12 satellites |
| 26 dB-Hz | | 35 m, 8 satellites, some parity failures |
| 24 dB-Hz | | still tracking 9, but too many bit errors to read the ephemerides |

So a cold start is limited by acquisition (~35 dB-Hz with a 16 ms snapshot), and tracking by
the data bits (~26 dB-Hz). Longer snapshots, or ephemerides from elsewhere ("assisted GPS"),
are what real receivers use to go lower.

Size and timing are an **open-source estimate** (guide 31's Yosys + depth.py flow; no Vivado
run, no board): about 27k LUTs as Yosys counts them, 19k flip-flops, 4 DSPs and 6 block RAMs,
worst path 9.7 ns. The table and the paths that had to be fixed are in `gps/README.md`.

## 56.10 How it was checked, and what it caught

- **Spec**: the C/A codes against IS-GPS-200's octal table; parity and subframes round trip.
- **Bit-exact model**: `gpshw.py` does in Python, integer for integer, what the RTL does.
  Each RTL test runs `gps_core` under a small Verilator harness (`gps/dv/tb/tb_gps_core.cpp`)
  and compares every acquisition result, every nav record and every measurement latch, for
  12 channels, including a fade to 27 dB-Hz with the bit loop working.
- **Whole chip**: the firmware's fixes against the truth and against the Python receiver.
- **UDP input**: a self-checking SystemVerilog bench with lost, repeated, foreign and empty
  datagrams while the FIFO pushes back at random.

Bugs this caught on the way: the carrier frequency integrator started at zero instead of the
acquisition's frequency, so no channel ever locked (the model showed it first); the
acquisition RAM fill dropped the last code chip (an off-by-one only the RTL-vs-model test
saw); and the lost-datagram counter jumped by the gap size, which is unsafe to carry across
clock domains in Gray code (Gray code is only safe when a counter moves by one), so it now
counts one per filled datagram. The weak-signal study found the 1 ms FLL problem, which
became the bit loop. The whole-chip Ethernet test first sent its frames from the source MAC
11:22:33:44:55:66, which has the group (multicast) bit set: the stack rightly dropped every one,
so no sample arrived. Once frames got through, it caught a real firmware bug the file-source
test can't: during the first acquisition (over a second of searching) the firmware drained nav
records but left the 1 s measurement latch unread, and an unread latch stops the sample intake.
A file waits; a live stream doesn't, so the 2 ms FIFO overflowed and every channel lost lock.
The firmware now takes the latch while it waits for the search engine too. And a channel waiting for its start sample read the shared start register
rather than its own copy; it now latches the start sample when it starts.

## 56.11 Try it

```
python3 gps/model/gpssim.py /tmp/rec.bin --seconds 30 --cn0 36      # a weak recording
python3 gps/model/receiver.py /tmp/rec.bin                          # the reference receiver
python3 gps/model/gpssim.py /tmp/fade.bin --seconds 40 --fade-to 27 # strong, then 27 dB-Hz
make gps-test                                                       # the block tests
```

Things to try: set `BIT_EN = 0` in `gps/model/gpshw.py` and run the fade again; change the
PLL bandwidth of the bit loop (`BIT_GAINS`) and see where it breaks; move the antenna
(`--lat --lon --alt`) and check the fix follows.

# 72. A Wi-Fi receiver in hardware

`wifi/` turns the Nexys A7 into the receiving half of an 802.11a/g Wi-Fi radio: the part of a
Wi-Fi chip that takes the radio's samples and finds the bytes in them. Every step is RTL, with
no CPU: finding a packet in the noise, lining up with it, undoing the radio's frequency error,
the FFT, undoing the echoes of the room, turning noisy points back into bits, error correction
with a Viterbi decoder, and the final CRC check.

The board has no antenna and no radio chip, so the PC plays the radio. A Python transmitter
makes real 802.11a/g packets, sends them through a simulated room (noise, echoes, a carrier
offset), turns them into the 8-bit samples a radio's converter would give, and sends those to
the board over Ethernet. The board sends back each frame it decodes.

What you'll meet:

- OFDM: why Wi-Fi sends 48 slow streams side by side instead of one fast one, and how one FFT
  pulls them apart
- the preamble: how a receiver finds a packet, its exact start and its frequency error from a
  few microseconds of known signal
- channel estimation and equalization: measuring the room's echoes and dividing them out
- QAM and soft bits: why the decoder wants "how sure" and not just 0 or 1
- convolutional codes, puncturing, interleaving, and the Viterbi decoder: 64 paths kept at once
- a test source that isn't your own model, checked against the standard's published example
- feeding a stream of samples over UDP without the network stack ever dropping one

## 72.1 What a Wi-Fi packet looks like

An 802.11a/g packet (IEEE 802.11 clause 17, "OFDM PHY") on the air, at 20 million complex
samples per second:

```
 | short training | long training  | SIGNAL | DATA symbol | DATA symbol | ...
 |  10 x 0.8 us   | 2 x 3.2 + 1.6  |  4 us  |    4 us     |    4 us     |
 |  160 samples   |  160 samples   |   80   |     80      |     80      |
    detect, AGC,     exact timing,    rate,     SERVICE + the PSDU + tail, scrambled,
    coarse freq      channel, fine    length    coded, interleaved, mapped
                     freq
```

The PSDU is the MAC frame: its bytes plus a 4-byte CRC-32 (the FCS). The receiver's whole job
is to get the PSDU back and check its FCS.

## 72.2 OFDM in one page

A 54 Mbit/s signal sent as one stream of symbols would need very short symbols, and in a room
every wall echoes the signal back a few hundred nanoseconds late, smearing each symbol into the
next. OFDM instead sends **52 slow streams side by side**, each on its own **subcarrier**,
312.5 kHz apart. Each stream changes only every 4 us, so a 0.5 us echo barely matters.

The trick is that the transmitter builds all 52 at once with one **inverse FFT**: put one
complex number (a QAM point, 72.6) on each of 64 frequency bins, IFFT, and out come 64 time
samples. The receiver takes 64 samples and does an FFT: out come the 64 numbers again. Of the
64 bins, 48 carry data, 4 carry **pilots** (known values, for tracking), and 12 are empty (the
middle one and the edges).

Each symbol is sent with a copy of its last 16 samples in front, the **cyclic prefix**. An echo
shorter than the prefix then just turns into a fixed complex gain per subcarrier, which the
receiver measures once (72.5) and divides out. 64 + 16 = 80 samples = 4 us per symbol.

## 72.3 Finding the packet: the short training

The short training is the same 16 samples ten times. The receiver doesn't know where a packet
starts, but it can ask every sample: "does the signal look like itself 16 samples ago?"

```
 P16(n) = sum over the last 32 samples of  x(k) * conj(x(k - 16))     (autocorrelation)
 E(n)   = sum over the last 32 samples of |x(k)|^2                    (energy)
```

Noise doesn't repeat, so |P16| is small compared with E. During the short training |P16|
is almost E. `wf_front` counts a packet when |P16| >= 5/8 E for 40 samples in a row (and E is
not tiny), and decides the short training is over when |P16| drops below 3/8 E for 16 samples.

The **angle** of P16 is useful too. If the transmitter's and receiver's oscillators differ by f
Hz (the **carrier frequency offset**, CFO, up to +-232 kHz at 5.8 GHz with +-20 ppm crystals at
both ends), every sample turns by an extra 2 pi f / 20 MHz, so 16 samples later the signal has
turned 16 times that. angle(P16) / 16 is the CFO, from a single **CORDIC**: the shift-and-add circuit that turns
an (I, Q) pair into an angle, 14 steps of "rotate by atan(2^-k) towards zero" (the GPS
receiver of guide 56 uses one too).

Magnitudes everywhere use `max + min/2` instead of sqrt(I^2 + Q^2) (`mag_approx` in
`wf_pkg.sv`): within 12% and no multiplier, good enough for "is it above 5/8".

## 72.4 Exact timing and fine frequency: the long training

Detection says "a packet is here, roughly". The FFT window needs the start to within a few
samples. The long training is a known 64-sample symbol sent twice, so the receiver
**cross-correlates** with it: slide the known pattern along and look for the peak.

A full complex correlation against 64 samples on every clock would need 256 multipliers. The
trick in `wf_front`: correlate against only the **signs** of the known pattern (+1 / -1 on I
and Q), so the "multiplies" are additions and subtractions, and look only in a window of +-12
samples around where the second long symbol must end (found from when the 64-sample
autocorrelation P64 starts to repeat). The highest peak in the window is the timing; a check
that it is at least 1/4 of the signal's size rejects false alarms.

The correlation is done in four 16-sample pieces whose magnitudes are added, not as one
64-sample sum. The CFO isn't removed yet at this point, and 230 kHz turns the phase by 0.74 of a
turn over 64 samples: the pieces of one long sum then partly cancel, and the peak used to land
up to 6 samples late (into the next symbol) for 1 packet in 15 at 54 Mbit/s. Over 16 samples
the turn is small, and adding magnitudes doesn't care about it.

The long symbols are 64 samples apart, so angle(P64) / 64 measures the CFO 4 times more
finely than P16 could, but it can only tell offsets apart within +-156 kHz. The front end
combines them: the coarse estimate picks the right turn, the fine one gives the digits.
The result is a 24-bit number in units of 2^-24 turns per sample.

## 72.5 The symbol engine: derotate, FFT, equalize

The front end writes every sample into a 1024-sample **ring** (a block RAM). The engine
(`wf_engine`) then reads 64-sample windows out of it, 3 samples early (inside the cyclic
prefix, so an early start only rotates each subcarrier by a known angle, which the channel
estimate absorbs):

1. **Derotate**: multiply each sample by e^(-j 2 pi CFO n), from a phase counter (an NCO) and a
   1024-entry sine table. Now the frequency error is gone.
2. **FFT** (`wf_fft`): a streaming radix-2 pipeline (R2SDF): 6 stages, each a butterfly and a
   delay line, one sample in and one out every clock, 13-bit in and 19-bit out.
3. **Channel estimate**: the two long training symbols give Y = H L per subcarrier, with L the
   known +-1 value. So H = (Y1 + Y2) L / 2 for each of the 52 subcarriers: the room's gain and
   phase at that frequency.
4. **Equalize**: for every later symbol, Z = Y conj(H). That's Y / H times |H|^2: dividing is
   avoided by keeping |H|^2 for the demapper, which scales its decision thresholds instead.
5. **Pilot phase**: the 4 pilots should be known values times a +-1 sequence. What they share
   is a common rotation (left-over CFO, phase noise); one CORDIC measures it and every
   subcarrier of the symbol is turned back.
6. **Sample clock offset**: the transmitter's and receiver's sample clocks differ too (the
   standard allows +-20 ppm at each end, from the same crystal as the carrier). At 40 ppm the
   symbols drift 4.4 samples through the windows over a 4095-byte frame at 6 Mbit/s; a
   drift of tau samples turns subcarrier k by 2 pi k tau / 64. The pilots at -21/+21 and -7/+7
   show that slope (a second CORDIC angle per symbol); a small loop tracks the drift D and its
   rate, every subcarrier is turned by its share of D, and when D passes half a sample the
   windows move by a whole one (`wf_model.Sco`). Without it, 1500-byte frames at 6 Mbit/s
   failed at 20 ppm and every 4095-byte frame at 10 ppm.

## 72.6 QAM and soft bits

Each data subcarrier carries a point of a **constellation**: BPSK (1 bit: +-1), QPSK (2 bits),
16-QAM (4 bits: a 4 x 4 grid), 64-QAM (6 bits: an 8 x 8 grid). Gray coding makes neighbours
differ in one bit. After the equalizer, a received point lands near the sent one, blurred by
noise.

The decoder works better if it isn't told just "0" or "1" but **how sure**: a point right on
the line between two columns is a coin flip; one far inside a column is certain. `demap` in the
model gives each bit a 6-bit signed **soft bit** (-31..31): for the first bit of an axis, the
distance from the axis; for the next bits, the distance from the 16-QAM and 64-QAM thresholds
(scaled by |H|^2, which is why the equalizer didn't need to divide). A weak subcarrier (small
|H|) gives small soft bits, so the decoder trusts it less, for free.

## 72.7 Undoing the coding: deinterleave, depuncture, Viterbi

The transmitter, before mapping, did three things to the bits:

- **convolutional code**, rate 1/2, K = 7: each data bit becomes two coded bits, each an XOR of
  the bit and the 6 before it (polynomials 133 and 171 octal). Every bit is spread over 7 bits'
  worth of output, so a few wrong coded bits can be outvoted.
- **puncturing**: for rates 2/3 and 3/4, some coded bits are simply not sent. The receiver puts
  a soft bit of 0 ("no idea") in their place.
- **interleaving**: the coded bits of a symbol are shuffled over the subcarriers, so a fade
  that kills a few neighbouring subcarriers spreads its errors thinly over the code. The
  decoder reads them back through a ROM that lists the inverse order (`DEINT*` tables).

The **Viterbi decoder** (`wf_dec`) finds the most likely data bits. The encoder is a machine
with 64 states (the last 6 bits). For each new pair of soft bits, the decoder keeps, for every
state, the score of the best path that ends there (the **path metric**): each state can be
reached from two earlier states, so it adds each one's branch score, keeps the better one
(**add-compare-select**, ACS), and remembers which it chose (one decision bit). The RTL does
all 64 ACS in parallel, one coded-bit pair per clock.

At the end, the decisions are read backwards from the best state (the **traceback**) to get
the bits. Waiting for the whole packet would need all decisions of a 4095-byte frame, so the
traceback **slides**: after 96 new steps it trains back 96 steps (by then all paths agree on
the old bits) and outputs the 96 bits before those. The path metrics are 12 bits and are
allowed to wrap; comparing them by the sign of their difference still works because they never
spread by more than half the range.

Then: **descramble** (the transmitter XORed the data with a 7-bit LFSR sequence so long runs of
zeros don't look like a tone; its seed comes from the first 7 bits of the SERVICE field) and
check the **CRC-32**: running the CRC over the PSDU and its FCS leaves the constant 0xDEBB20E3
when nothing is wrong.

The SIGNAL field, sent at the most robust rate (BPSK, rate 1/2), goes through the same decoder
first. It gives the rate and length (plus a parity bit and a tail that must be zero): wrong
SIGNAL bits end the packet with status "bad SIGNAL".

## 72.8 A test source that isn't your model

Here is the trap of testing a receiver with your own transmitter: if you misread the standard
(say, the order of the pilot polarity bits), you misread it the same way in both, and every test
passes. Real Wi-Fi chips would then hear nothing your board says, and vice versa.

So the project has two halves written apart:

- `model/wf_tx.py`: a floating-point transmitter and channel, written from the standard. It
  imports nothing from the receiver and shares no tables.
- `model/wf_model.py`: the receiver's bit-exact model, the spec for the RTL.

And the transmitter is checked against something neither of them wrote: the standard's own
worked example, **Annex I.1**, which follows a 100-byte message (the start of Schiller's "Ode
to Joy") at 36 Mbit/s through every step. `test_model.py` checks the message's CRC against the
printed one, the SIGNAL bits, the number of samples, the first preamble samples against the
annex's tables, and the pilot polarity sequence. (A third-party transmitter such as GNU Radio's
802.11 module would be an even better independent source; none was used here.)

The annex check has a limit worth knowing: it covers the CRC, the SIGNAL bits, the packet
length, the preamble and the pilot sequence, but not the annex's tables for the later steps
(scrambled, coded, punctured and interleaved bits, constellation points, DATA samples), which
weren't available here. So a misreading of the scrambler, the code, puncturing, the interleaver
or the mapping that both halves happened to share would still pass every test. Writing them
apart makes that unlikely, not impossible; the first test on a real Wi-Fi signal would settle it.

Doing this found a real bug: the model's pilot polarity generator first took the scrambler's
state bits as its output, which gives a different sequence. Both halves agreeing with the annex
caught it.

## 72.9 Bit-exact model, then RTL

Like every project in this series, the RTL matches a Python model **bit for bit**: every
intermediate number has the RTL's width and rounding, so a test can demand the same start
sample, CFO word, soft bits and PSDU, not just "about the same". Then a mismatch points at the
first value that differs, instead of a PER curve that looks a bit worse.

Tests (`make -C wifi model | units | test | board`):

- the transmitter against the annex (72.8); the model's error rate at several SNRs, its CFO
  estimate from -230 to +230 kHz, no detections in 600,000 samples of plain noise
- the front end and the FFT against the model
- the whole core at all 8 rates; weak packets (bad SIGNAL, bad FCS, missed packets, all exactly
  as in the model); 1- to 4095-byte frames; packets 50 samples apart; a slow reader; +-40 ppm
  sample clock offsets with the windows slipping both ways. These compare every soft value the
  engine writes, not just the decoded bytes: the pilots correct many small errors before they
  reach a byte (comparing soft values found the SIGNAL of a packet being demapped with the
  previous packet's constellation)
- the whole board with a Python PC on its Ethernet pins (72.10)

Model results (200-byte packets, none of 30 lost): 6 Mbit/s works down to about 5 dB SNR (10
dB with 50 ns of echo), 24 Mbit/s 14 dB (about 19 with echo), 54 Mbit/s 21 dB (30 with echo).
That matches the textbook order: every step up in rate needs a few more dB.

## 72.10 Samples over UDP without losing one

The board runs the `netstack/` UDP/IP stack (the one under guide 69's market data engine) at
50 MHz.
`wf_udp` speaks a tiny protocol (`wifi/README.md`):

- samples arrive in datagrams of up to 732 I/Q pairs, with a sequence number, and go into a
  4096-sample FIFO; a datagram that doesn't fit is dropped whole and counted (as a radio's
  converter loses samples when nobody reads them), a gap in the sequence numbers is counted as
  lost
- each decoded frame goes back to whoever sent the samples, in pieces of up to 1024 bytes
  with a 24-byte header (status, rate, length, start sample, CFO, the SIGNAL bits)
- a `'Q'` to port 28101 gets twelve counters back

Two lessons came from the whole-board test, where everything below the receiver core worked
alone but the board lost samples:

1. **The stack can't receive while it is sending for you.** netstack's contract: while the app
   offers a datagram, the stack delivers nothing to it. The board sent a 2300-byte frame as
   three datagrams back to back; the stack builds the next frame while the last one is still on
   the wire, then waits for the wire; meanwhile incoming sample datagrams filled its two receive
   slots and one was dropped. Fix: start a datagram only when no received frame waits
   (`rx_pend`) and the last one has nearly left the wire (a counter: 4 clocks per byte).
2. **ARP.** The first report needs the PC's MAC address. If the board has to ask, the report
   waits for the answer, the stack waits with it, and samples are dropped. But a real PC always
   ARPs the board before sending its first datagram, and the stack learns the PC's address from
   that request. The test PC now does what a real one does, and the test checks the board never
   needs to ask.

## 72.11 How fast

One clock, 50 MHz (the Ethernet one), for everything. The core needs 5.4 clocks a sample at 54
Mbit/s (9.3 million samples per second); the limit is the Viterbi traceback, which reads two
decision words per output bit. Slower rates have fewer bits per symbol and go faster.

The cable is the real limit: 100 Mbit/s Ethernet carries about 6.1 million 8-bit I/Q samples
per second, under a third of the 20 million a real 20 MHz Wi-Fi channel produces. So the board
decodes at about 0.3x real time. A real-time version would need the samples from a radio
front end on the board's pins (and the traceback sped up, e.g. by reading 2 or 4 steps per
clock), not more cleverness in the receiver.

Size and timing: first an estimate from the open-source flow of guide 31: about 15k LUTs by Yosys's count (Vivado usually needs ~20% fewer), 7.8k flip-flops, 55
DSP slices (the FFT's butterflies, derotation, the equalizer and |H|^2) and 9 block RAMs' worth
(ring, decisions, output buffers, sample FIFO). The 64 add-compare-select units are most of the
decoder's logic. The worst path estimate is 12 ns against 20. The first estimate found a path
worth knowing about: the front end decided "may I take a sample?" by comparing two 32-bit
counters, and that answer drove the clock enable of every register in its pipeline, hundreds of
them spread over the chip: place and route put it at 32 MHz. Registering the answer (one clock
late, so the front end stops one sample earlier) brought it to 47 MHz in nextpnr, which reads
30-45% slow, with nothing else changed and every test still bit exact.

Then Vivado, after the review's changes (commit 9bdbdfd): 50 MHz met with 3.2 ns to spare (the
worst path is an Ethernet input pin; the worst inside the design has 4.0 ns), 14,961 LUTs (23%
of the chip; Yosys's 15.4k was close this time), 8,411 flip-flops, 9 block RAMs, 54 DSP slices.

## 72.12 Try it

In simulation: `make -C wifi test board`. On the board (not tried yet; steps in the project files): build with
`wifi/scripts/build.tcl` in Vivado, connect the board to the PC with a cable, give the PC
address 192.168.7.1, then:

```
python3 wifi/host/wf_send.py --count 20 --snr 25       # random rates and lengths
python3 wifi/host/wf_send.py --rate 54 --snr 18         # watch frames fail as the SNR drops
python3 wifi/host/wf_send.py --stats
```

Ideas to go further: smooth the channel estimate over neighbouring subcarriers; add the transmitter in RTL and loop the board
to itself; a real radio front end on a Pmod.

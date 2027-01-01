# 91. Planes overhead: an aircraft tracker in hardware

`adsb/` turns the Nexys A7 into an aircraft tracker. Airliners, and most small planes now, tell
everyone around them who they are, where they are, how high and how fast, about twice a second, on
1090 MHz. That broadcast is **ADS-B**. Websites like FlightAware and Flightradar24 are built from
thousands of hobby receivers that pick it up with a $30 USB radio and a program called dump1090.
This project does what dump1090 does, but in RTL with no CPU: find each message in the noise,
check and repair it, decode it, keep a table of the aircraft and draw a live map on a VGA monitor
with a label and a heading arrow for every plane.

The board has no radio, so the PC plays the radio: it sends the board the samples a USB radio
would record (8-bit I/Q at 2.4 million samples a second, the `rtl_sdr` format) over Ethernet. The
samples come from a traffic generator written for this project, or from a recording. Nothing
transmits: the board only listens to numbers, and nothing here ever goes out on 1090 MHz.

What you'll meet:

- **pulse position modulation** and a preamble you can find at a fifth of a sample
- **soft bits**: not just 0 or 1, but how sure the slicer is of each one
- a CRC as a **fingerprint of the error**: how one wrong bit can be found and fixed, and why two
  are only fixed for a plane the receiver already knows
- **CPR**, the clever way ADS-B squeezes a position into 17 + 17 bits, done in **binary angles**
  so the hardware never needs a divider or a floating-point unit
- measuring a receiver honestly: decode rate against signal strength and against overlapping
  messages, how often a broken message gets through, all against dump1090 on the same samples
- a **deadlock** only dense interference could find, and a formal proof that found an overflow

![the VGA screen from the RTL's own pins after one second of made-up airspace: 60 aircraft out to 200 NM, heading arrows, call signs or addresses, flight levels, trails, and the list](img/91-screen.png)

## 91.1 What's in the air

A Mode S transponder answers radar interrogations, and an ADS-B one also sends messages on its own
("squitters"). Each message is **pulse position modulated** at 1 Mbit/s: every bit is 1 µs long,
and a 1 has its 0.5 µs pulse in the first half, a 0 in the second half. So a bit is never "no
signal": it is "which half is louder". In front of every message is an 8 µs **preamble** of four
0.5 µs pulses at 0, 1, 3.5 and 4.5 µs, which is how a receiver knows a message starts.

After the preamble come 56 or 112 bits. The first five are the **downlink format** (DF). The one
we care most about is **DF17**, the extended squitter: 5 bits DF, 3 bits capability, 24 bits of
**ICAO address** (a plane's unique number, like `4840D6`), 56 bits of message (ME), 24 bits of
**parity**. The first five bits of the ME, the type code, say what it carries: identity and call
sign (type 1..4), position and altitude (9..18, 20..22), velocity (19). Short 56-bit messages
matter too: **DF11** (all-call reply: just the address), DF4/DF20 (altitude replies), DF5/DF21
(squawk replies). In those the parity is the CRC **XOR the address**, so you only learn the address
by assuming the CRC was right ("address/parity").

## 91.2 No radio: samples over Ethernet

A USB radio tuned to 1090 MHz gives complex baseband samples: I and Q, 8 bits each, offset by
127.5. Only the **magnitude** matters for pulses, so the first block computes
m = √(I'² + Q'²) with I' = 2I − 255, exactly, with an 11-stage pipelined integer square root
(`ab_mag.sv`; the test checks all 65,536 I/Q pairs). At 2.4 Msps a sample is 0.417 µs, so a
0.5 µs pulse is only 1.2 samples wide. That is why dump1090-fa insists on 2.4 Msps, and why this
receiver does too.

The PC sends 512 samples in each 1032-byte UDP datagram with a sequence number. A gap of up to 64
datagrams is filled with silence, so time on the board stays true even when the network drops
something.

## 91.3 Finding a preamble at a fifth of a sample

A preamble can start anywhere, not on a sample boundary. The receiver works in **ticks** of
1/12 µs, a fifth of a sample (the same unit as dump1090's 12 MHz clock), and asks at every tick
"does a preamble start here?". For a start at tick t it adds up the magnitude inside the four
pulses, weighting each sample by how much of it overlaps a pulse: that is **H**. It also adds up
the whole 8 µs window: **T**. If a preamble is there, nearly all the energy is in the pulses, so
L = T − H (the gaps) is small. The test is

    H ≥ hmin (240)   and   24 H ≥ ratio (14) × L

The weights are small integers (how many ticks of a sample fall in a pulse), so each position is
a handful of multiply-adds; `ab_pre.sv` works out the five phases of each sample in five clocks.
Then it keeps only the best position nearby: D = 4H − T must be bigger than the 8 positions before
and at least the 8 after. What's left is a **candidate**.

The ratio is the receiver's first big knob. Lower finds weaker messages, but on noise and Mode A/C
replies ("fruit", other planes answering other radars) it makes many more candidates: at 3000 fruit
a second, ratio 13 gives 68,000 candidates a second, 14 gives 36,000, 18 gives 7,800. Each one
costs the engine time. Ratio 14 was chosen by measurement: it found 86 % of preambles at 9 dB and
98 % at 11 dB.

## 91.4 Bits with a confidence

For each bit the slicer computes "first half minus second half", again with overlap weights (a
sample straddling the middle counts partly on both sides): `WS[phase][i]`, four samples a bit.
The sign is the bit. The size is the **confidence**: a bit with value 3 was nearly a coin toss; one
with value 240 was not. The engine keeps the **five least confident bits** of each try in a little
sorted list, updated as the bits come out, one a clock. They matter in 91.6.

Each candidate is tried at its tick and at ±1 and ±2 ticks, since noise moves the peak. The engine
reads the format after five bits and stops at once if it isn't one it knows, so a junk candidate
costs about five bits, not 112.

## 91.5 A CRC tells you which bit is wrong

The parity is a 24-bit CRC with generator 0xFFF409. Recompute it over the received bits and XOR
with the received parity: the **residual** r. Zero means the message is (almost certainly) right.
But the CRC is linear, so a message with one bit flipped has a residual equal to the residual of
*that single bit alone*: its **syndrome**. There are only 112 of them, all different, in a table.
So if r equals the syndrome of bit 40, flip bit 40 and the message is fixed. The engine compares
the residual with four syndromes a clock.

Fixing is also how a receiver *makes up* messages. Noise that happens to look like a message with
a random residual will match one of 112 syndromes about once in 150,000 tries, and there are
hundreds of thousands of tries a second. So this receiver adds a rule: a fixed bit that was **not**
among the five least confident is only accepted if the aircraft is already in the table. A real
weak bit is usually among the least confident; a made-up "fix" usually isn't. Measured on 20
seconds of noise and fruit (710,000 candidates, 3.5 million tries): fixing anywhere let 5 bad
messages through; this rule let 1 through, and cost nothing on known aircraft.

DF11 and the address/parity formats have no separate address to check, so they are only accepted
(or fixed) for an aircraft already in the table. One more DF11 detail: an interrogator's code may
ride in the last 7 bits of its parity, so a DF11 whose residual is under 128 from a known aircraft
is accepted as is. 91.12 shows what that lets through.

## 91.6 Two bad bits: guess among the weakest

Two flipped bits have residual SYN[i] ⊕ SYN[j], and there are 6,216 pairs: far too many to search,
and far too many chances to make one up. But the two bad bits are very likely among the least
confident. The engine tries the 10 pairs of its five weakest bits, one a clock, and takes the first
whose syndromes XOR to the residual; only for DF17/18, and only for an aircraft already known.
This is the "chase" idea from coding theory in its smallest form. At 12 dB it recovers about 100
of every 800 messages that a one-bit fixer would lose.

## 91.7 One candidate at a time

`ab_eng.sv` is a state machine: take a candidate from a FIFO, skip it if it lies inside the
message just accepted (unless its preamble is at least twice as strong: then it's a new, stronger
message over the old one, and dropping it would lose it), try the five offsets, slice, check the
CRC, try the fixes, and hand the best result on. The samples live in a 2048-sample **ring** of
four block RAMs, so a bit's four samples come out in one clock whatever its alignment. The engine
reads ahead of the detector by up to 1600 ticks (five tries of a long message). A clean result ends
the tries at once; a corrected one is kept while the other offsets get a chance to be clean.

**The deadlock.** At first the candidate FIFO had 16 entries, and the detector stopped taking
samples when it was full. Under dense fruit, more than 16 candidates piled up inside the 1600 ticks
the engine was reading: the engine waited for a sample the detector would never take, and the
detector waited for room the engine would never make. Every clean test passed; the noise-and-fruit
test hung. The fix is a bound: two candidates are at least 9 ticks apart (a peak beats the 8
positions before it), so at most about 180 can lie in the engine's window, and the FIFO now holds
256. The RTL comment says why, so nobody shrinks it back.

## 91.8 Where is it? CPR in binary angles

A position in 17 bits of latitude and 17 of longitude would be 300 m steps over the globe: too
coarse. **Compact Position Reporting** (CPR) sends instead the position *within a zone*, with two
zone sizes: "even" messages use 60 zones of latitude, "odd" ones 59. Alone, a message says "you
are at 0.37 of the way through some zone". With one of each, received within 10 seconds, the
difference between the two tells which zone (like a vernier), and the position comes out to about
5 m. After that, each new message alone is enough: decode it in the zone nearest the last
position ("local decode"). The number of longitude zones depends on the latitude (NL, from 59 at
the equator down to 1 near the poles) through a cosine formula; the board uses a table of the 58
latitudes where NL changes.

The formulas are full of divisions by 60, 59 or NL and modulo-360 wrapping. The hardware trick is
to keep every angle as a **32-bit binary angle**: 2³² is a full circle, so wrapping round the
globe is just integer overflow, free. Dividing by a zone count becomes multiplying by a stored
reciprocal (2³⁵ / n, rounded) and shifting. The tracker has one small serial multiplier (36
clocks a product) and does the whole global decode in a few hundred clocks, far faster than
messages arrive. The model checks it against the generator's float encoder at random positions all
over the globe, poles and zone edges included, and against the published example pair that decodes
to 52.2572 N, 3.9194 E.

Velocity messages give east and north speeds; ground speed and track come from a 14-step
**CORDIC** (within 1 knot and 1 degree of `hypot` and `atan2`).

## 91.9 The table, the map, the screen

`ab_trk.sv` keeps 64 aircraft in LUT RAM, with a parallel compare of all 64 addresses so a lookup
takes one clock (the engine asks "is this aircraft known?" during fixes). A plane unheard for 60 s
is gone and its slot reused. Each decoded position is turned into map pixels
(px = (Δlon × kx) >> 26 and the same for latitude, with kx, ky from the map's range and centre
sent by the PC) and dotted into a 448×480 **trail bitmap**.

`ab_disp.sv` draws at 640×480. A character map (80×60 cells of 8×8, chesshw's font) holds every
label; each frame, during the vertical blank, a small state machine clears it and writes each
live aircraft's heading arrow (one of 8 glyphs), call sign or address and flight level beside its
position, then the counts and the list. The pixel pipeline puts text over trail over the home cross
over the range rings. One more bug lived here: the character and trail memories were read every
clock while pixels advance every other clock, so the last column of every glyph appeared one pixel
late. Only comparing a whole VGA frame off the pins against the model caught it.

## 91.10 Ethernet

`ab_udp.sv` sits on netstack's UDP interface. A sample datagram is only taken when the sample FIFO
has room for all of it, otherwise it waits in the stack: nothing downstream ever waits on the
network. Every accepted message goes back to the PC, up to 48 to a datagram (the PC can feed them
to any ADS-B tool in AVR raw format). If the PC stops reading, reports are dropped and counted,
never allowed to block the decoder. A control port answers counters, takes a new configuration
(thresholds, map centre and scale) and dumps the table, 32 aircraft a datagram.

## 91.11 Checks

| check | what it shows |
|---|---|
| `make -C adsb model` (15 tests) | the CRC against the generator's long division; published example messages; CPR worldwide against the float encoder; CORDIC; fields; the magnitude for every input; a message at every tick phase; the corrections on built cases; chunked == whole; datagrams; tables current |
| `make -C adsb test` (14) | the core against the model bit for bit: every message, every counter, all 64 table records, the character map, the trail, a whole VGA frame off the pins; clean, weak, slow feed, overlaps, dense fruit, other settings, a second of busy airspace, a full table, a map change, and a real recording; positions at the poles, on the date line and on zone edges; the sample count wrapping; the tracker alone for slot reuse and the table time wrapping |
| `make -C adsb board` (3) | the whole board with a PC on its Ethernet pins: reports, counters and table == model; a gap filled with silence; bad datagrams; wire-speed bursts where the stack drops, with the model fed exactly what was taken; junk datagrams of every kind in between |
| `make -C formal ab_udp` | the network side for any datagrams (below) |
| `make -C adsb eval` | the measurements in 91.12 |

The traffic generator (`ab_traffic.py`) shares no code with the receiver: its own bit-by-bit CRC,
a float CPR encoder, pulses drawn on a 48 MHz grid with rounded edges, a 1.1 MHz front-end filter,
carrier offsets up to ±150 kHz, noise and an 8-bit converter.

**The proof.** `formal/ab_udp` checks by k-induction, for any bytes in any datagrams at any pace
and any back-pressure: the stack is held only at a sample datagram's first byte, the sample FIFO
never overflows and its silence marks ask for 1..64 × 512 samples, samples to the core follow
valid/ready, the report FIFO and its counts stay in range, replies are well-formed AXI-Stream of
exactly 83, 1160 or 8 + 24n bytes and start only when nothing waits in the stack. It found two
real bugs. A datagram could be taken in the clock when the previous datagram's last sample was
still on its way into the FIFO, so a full FIFO could overflow by one: room now counts that sample.
And the statistics reply read its counters live, so a byte could change while the stack was
holding it: each counter is now copied as its first byte goes. `formal/mutate.py` plants 8 bugs in
`ab_udp` and the proof catches all of them.

All found during the work: the heading arrow came out as the wrong character for every
track from 158 to 337 degrees (a 3-bit count, cast from a signed sum, was sign-extended), the pixel one-off above, the engine reading a
sample the clock before it was written into the ring, the deadlock, the "planes live" count
wrapping at 64, and the two formal finds.

**Found in review: two clocks that wrap.** Both only show after the board has run for hours or
days, far longer than any simulation, so they were found by reading the code and then tested by
starting the clocks close to the wrap.

- The table keeps time in 24 bits of 1.7 ms, which wraps after 7.95 hours, and "live" means "heard
  less than a minute ago" by the difference of two such times. A slot nobody had reused was
  therefore live again for a minute every 7.95 hours: an old aircraft back on the map and in the
  list. Now the tracker, whenever it has nothing else to do, looks at one slot and clears it if it
  hasn't been heard for 2 minutes. That can't change anything the model can see, because a slot
  that isn't live already behaves as an empty one everywhere (a returning aircraft takes the first
  free slot, the map change only places live aircraft), so the model just clears the same slots
  at its own moments. `test_trk.py` drives the tracker alone with table times across the wrap.
- The sample count is 40 bits, which wraps after 5.3 days at 2.4 Msps, and three places compared
  sample counts with a plain `<` or `>=`. The worst was the messages-a-second counter: near the
  wrap its "end of this second" kept wrapping past the message, so it rolled over forever, the
  tracker never took the message, and the whole receiver stopped for good. Counts are now compared
  by the sign of their difference, the way the table time already was. `test_edges.py` starts the
  core 2^20 samples before the wrap (a test-only parameter) and gets the same messages, counters
  and message rate as the model.

## 91.12 What it reaches

`make -C adsb eval` (the bit-exact model, so the board's own answers; `adsb/model/results.md`),
against dump1090-fa (commit 465e063, default options, which include its own 1-bit fix) on exactly
the same samples. SNR here is the pulse power over the noise power of one I/Q sample.

| SNR | ours | dump1090-fa |
|---|---|---|
| 10 dB | 22.5 % | 2.8 % |
| 11 dB | 53.9 % | 12.8 % |
| 12 dB | 84.6 % | 33.6 % |
| 13 dB | 97.1 % | 59.9 % |
| 14 dB | 99.9 % | 81.9 % |
| 16 dB | 100 % | 95.6 % |

So about 2 dB more sensitive on these signals. Be careful with that: the signals come from our own
generator, whose front-end filter may not look like a real dongle's, and dump1090's heuristics
were tuned on real dongles. On the one real recording we could use (below) the gap is smaller.

**Overlaps.** Two messages 0..120 µs apart (a long message lasts 120 µs). With equal power neither
survives until they barely touch. With the second 6 dB stronger, skipping-with-override lets the
receiver pick it up: 35..98 % against dump1090's 6..68 %. With the second 6 dB weaker, the first
survives more often here (27..99 % against 8..81 %).

**Broken messages accepted.** 20 seconds of noise and 3000 fruit a second (710,000 candidates,
3.5 million tries): no message accepted, and none by dump1090. In a busy 30-second airspace (60
aircraft out to 200 NM, fruit, replies to interrogations) 67 decoded messages weren't ones that
were sent (dump1090: 45). 62 of them were DF11s from real aircraft whose only errors were in the
last 7 parity bits, the ones an interrogator's code may use, so the address was still right. The
other 5 were truly made up: address/parity replies (DF4, 5, 20, 21) built from noise and message
fragments whose residual happened to equal the address of one of the 60 aircraft in the table
(dump1090's 45 split the same way: 40 DF11s and 5 made-up address/parity replies). An
address/parity reply has no other check, so this is the price of taking them at all: at worst an
aircraft's altitude or squawk is wrong until its next reply. No made-up DF17 was accepted, so no
position, call sign or velocity was ever wrong.

**Airspace.** Over those 30 seconds: 63.7 % of all 12,982 messages decoded, against 50.8 %; the
table held all 60 aircraft, 58 with positions, median position error 2 m (the position's own
resolution), no CPR failure. At 9..12 dB, 27 % against 9 %.

**A real recording.** dump1090's own test file (`testfiles/modes1.bin` from
github.com/antirez/dump1090, BSD-3-Clause, fetched, never committed) was recorded at 2 Msps, so
it's resampled to 2.4 Msps first and both decoders get the resampled file. Ours: 373 messages, 181
different; dump1090: 321, 161 different. Every message dump1090 found was found here too, plus 20
more (16 with a clean CRC). The RTL matches the model bit for bit on it (`test_recording`).

**Speed.** The detector takes 6 clocks a sample; through a second of busy airspace the whole core
averaged 6.2 clocks a sample, and 14.9 with 20,000 fruit a second. Real time is 20.8 at 50 MHz.

On the chip: not built in Vivado yet (it runs on another PC). The open-source estimate
(`make -C adsb est`, guide 31: Yosys, no place and route) says 11.3k LUTs (Yosys counts about 20 %
high), 10.4k flip-flops, 69 DSPs, 9 RAMB36 + 7 RAMB18 (the trail bitmap alone is 215,040 bits), and
a worst path of about 14.9 ns inside the engine against the 20 ns clock. Estimates, not sign-off.

## 91.13 Try it

- `make -C adsb demo` streams made-up airspace through the model and prints every message and the
  table. With a board: `python3 adsb/host/ab_host.py demo --seconds 60`, or `send rec.bin` for a
  recording made with `rtl_sdr -f 1090000000 -s 2400000 rec.bin`.
- Build dump1090-fa for the comparison: `git clone https://github.com/flightaware/dump1090`,
  `make RTLSDR=no BLADERF=no HACKRF=no LIMESDR=no SOAPYSDR=no`, then `DUMP1090=path make -C adsb eval`.
- Set `fix_weak` to 0 (`ab_host.py config --fix_weak 0`) and run the noise test in `evaluate.py`:
  how many more made-up messages get through?
- Lower `ratio` to 12: more weak messages, but count the candidates. When does the engine stop
  keeping up with real time?
- Gillham-coded altitudes (Mode C's old code) aren't decoded. Add them to the model first, then
  the tracker.

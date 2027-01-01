# adsb: an aircraft tracker in hardware (ADS-B receiver)

Airliners broadcast who they are, where they are, how high and how fast, about twice a second,
on 1090 MHz: **ADS-B**, carried in Mode S "extended squitter" messages. This receiver does all of
the decoding in RTL on the Nexys A7 with no CPU. The board has no radio, so the PC sends it
baseband samples over Ethernet (8-bit I/Q at 2.4 Msps, the format `rtl_sdr` records, from a
recording or made up by `host/ab_host.py`). The board finds each message's preamble, slices its
bits with a confidence for each, checks the 24-bit CRC and repairs one or two bad bits, decodes
identity, altitude, velocity and position (CPR), keeps a table of 64 aircraft and draws a live
map with flight labels and a list on a VGA monitor. Every accepted message also goes back to the
PC. **Receive only**: nothing here transmits on 1090 MHz. Learning guide:
[docs/learn/91-adsb-receiver.md](../docs/learn/91-adsb-receiver.md).

| | |
|---|---|
| `model/ab_model.py` | the specification: a bit-exact model of everything the board computes (magnitude, preamble detector, slicer, CRC and corrections, the aircraft table, CPR in binary angles, CORDIC, the screen, the datagrams) |
| `model/ab_traffic.py` | the traffic generator, written apart from the receiver: its own CRC, float CPR encoder, pulse shapes, a 1.1 MHz front-end filter, carrier offsets, noise and an 8-bit converter; single messages, overlapping pairs, Mode A/C fruit, whole airspaces |
| `model/evaluate.py`, `ab_eval_lib.py` | decode rate against SNR and overlaps, false messages, airspace tracking, against dump1090-fa on the same samples: writes `model/results.md`, `results.png` |
| `model/gen.py` | writes `rtl/ab_tables.svh` (weights, syndromes, NL thresholds, reciprocals, arctangents, characters, glyphs, the panel's fixed text) |
| `rtl/` | `ab_mag` (magnitude), `ab_pre` (preamble detector and the sample ring), `ab_eng` (slicer, CRC, corrections), `ab_trk` (aircraft table, CPR, CORDIC, map positions), `ab_disp` (character map, trail bitmap, VGA), `ab_core`, `ab_udp` (network side) |
| `board/`, `constraints/`, `scripts/` | the Nexys A7 top (netstack for Ethernet), the Vivado build, the open-source estimate |
| `host/ab_host.py` | send a recording or made-up airspace, print the messages (or AVR raw `*8D...;` lines), the board's counters and table, set the map; `--model` runs the model instead of the board |
| `dv/` | model, core (to the VGA pins) and whole-board tests against the model |
| `../formal/ab_udp/` | the network side: flow control, FIFOs, reply lengths (k-induction) |

Run: `make -C adsb model | gen | test | board | formal | eval | demo | lint | est` (see the
Makefile header). Tests need Verilator 5 and `pip install numpy pytest matplotlib`; formal needs
`formal/setup.sh`; the comparison needs dump1090-fa built (the guide says how).

## The numbers

| | |
|---|---|
| samples | 2.4 Msps, 8-bit unsigned I/Q; m = isqrt(I'^2 + Q'^2), I' = 2I - 255 (0..360) |
| time | a tick is 1/12 us (a fifth of a sample, dump1090's 12 MHz clock); a preamble can start at any tick |
| preamble | H = the four 0.5 us pulses' sum, T = the whole 8 us window's; a candidate where H >= hmin (240) and 24 H >= ratio (14) x (T - H), and D = 4H - T peaks over +-8 ticks |
| bits | each bit's soft value = first half minus second half, weighted by how each sample overlaps them; 56 or 112 bits after the 5-bit format is read |
| tries | each candidate at 0, +1, -1, +2, -2 ticks; a clean CRC ends it |
| corrections | 1 bit by syndrome (DF17/18 and their one-bit neighbours, DF11); with fix_weak a bit outside the 5 least confident only for an aircraft already in the table; 2 bits: the first pair of the 5 least confident whose syndromes match (DF17/18, known aircraft); DF11 fixes and the address/parity formats (DF0/4/5/16/20/21) need a known aircraft |
| skipping | a candidate inside the last accepted message is skipped unless its H is at least twice that message's |
| table | 64 aircraft; gone after 60 s unheard; CPR: a global decode from an even/odd pair within 10 s, then local decodes from the last position (60 s); all in 32-bit binary angles |
| decoded | call sign and category, altitude (25 ft steps; Gillham-coded altitudes are not decoded), ground speed and track (CORDIC) or heading and airspeed, vertical rate, squawk (DF5/21), position |
| screen | 640x480: a 448x480 map (receiver at the centre, rings at 1/4..4/4 of the range, a trail of every position), each aircraft as a heading arrow with its call sign (or address) and flight level; a list of up to 55 aircraft with address, call sign, flight level and speed; counts and messages a second |
| speed | 6 clocks a sample in the detector; 6.2 clocks a sample through busy airspace, 14.9 with 20,000 fruit a second (real time is 20.8 at 50 MHz) |

## Protocol

The board is 192.168.7.10 (or 192.168.7.SW[7:0]).

Samples: UDP port 29100, 1032 bytes: `'A' 'B' 0 0`, a 32-bit sequence number (big-endian),
then 512 I/Q pairs (I first). A datagram is taken only when the sample FIFO has room for all of
it; otherwise it waits in the stack. A gap of 1..64 in the numbers puts that many x 512 silent
samples (m = 0) in its place (counted as lost); any other jump restarts the count (resync).
Another length or magic is dropped (bad).

Reports: every accepted message goes back from port 29100 to whoever sent the last samples:
`'A' 'B' 'R'` n, a 16-bit report sequence number, 0 0, then n records of 24 bytes: the tick of the
preamble's start (48 bits: 5 x sample + phase), its level H (16), corrected bits | long << 2, 0,
the message (14 bytes, a short one zero-padded). A datagram goes when 48 records wait or the
oldest has waited 2^16 clocks (1.3 ms). A full report FIFO (64) drops records and counts them:
the decoder never waits for the network.

Control: port 29101.

| datagram | answer |
|---|---|
| `'Q'` | `'A' 'B' 'S'` + 20 counters (32 bits each) |
| `'C'` + 19 bytes: ratio, hmin (16), skip_sh, flags (chase, chase_known << 1, fix_weak << 2), lat0 (32, binary angle), lon0 (32), kx (16), ky (16), range_nm (16) | the same as `'Q'`; the trail is cleared and every aircraft placed again |
| `'T'` k | slots 32k..32k+31: `'A' 'B' 'T'` 32 k 0 0 0, then 32 entries of 36 bytes (`ab_model.entry_bytes`; byte 0 = slot + 128 if live, the rest 0 if not) |

Counters: datagrams, bad, lost, resync, samples, candidates, skipped, tries, accepted clean, with
1 bit fixed, with 2 bits fixed, positions decoded, CPR failures, aircraft created, table full,
report datagrams, report records dropped, clocks the stack was held, messages in the last second,
the stack's dropped | bad frame counts. Each counter is read as its first byte goes out.

`ab_host.py` works out kx, ky from the map's centre and range (`ab_model.map_scale`): until a
`'C'` arrives the map scale is 0 and every aircraft sits on the centre.

## Switches and lights

SW8 what the 7-segment display shows (0 messages accepted | messages a second, 1 datagrams lost |
report records dropped), BTNC held: candidates found. LED0/1 an Ethernet frame received / sent,
LED2 a message accepted, LED3 each drawn frame, LED4 the decoder working, LED15..8 the address's
last octet.

## Results

See [model/results.md](model/results.md) (`make eval`) and the guide's "What it reaches".

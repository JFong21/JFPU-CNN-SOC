# 6. Verification

## The idea: a bit-exact model is the spec

`model/bfmodel.py` does every stage with the same integer arithmetic as the RTL: the same
widths, wrap-arounds, saturations, rounding shifts, and the same timing of which sample goes
into which output. That makes "is the hardware right?" a yes/no question: every number the
RTL produces must equal the model's.

Two separate questions, two kinds of check:

1. **Is the model a good beamformer?** Checked against physics and textbook math:
   `dv/test_model.py` (the CIC equals repeated moving sums, the FIR is symmetric with unity
   gain, the delay table is mirror-symmetric, a 2.5 kHz tone at 35 deg is found at 35 deg,
   the Ethernet frame has a valid CRC and IP checksum) and `model/evaluate.py` (the
   direction sweep, the filter plots).
2. **Does the RTL equal the model?** `dv/test_bf.py`, below.

## The testbench

`dv/tb/bf_tb.sv` holds the stimulus and the monitors, all in SystemVerilog:

- reads a PDM file (one hex byte per PDM frame, a bit per mic) made by `model/acoustics.py`,
  and drives each data line like a real mic pair: the high-phase mic's bit 20 ns after the
  rising edge, the low-phase mic's 20 ns after the falling edge;
- logs every CIC output, every DC-blocker output, every beam sample (37 per audio sample),
  every block's powers/direction/LEDs, every audio sample, every Ethernet frame (dibits
  reassembled into bytes), and the final 7-segment digits.

`dv/test_bf.py` writes the PDM file, runs the Verilator binary, and compares all of it with
the model. Keeping the per-clock work in SystemVerilog instead of Python is what makes it fast:
the eight tests simulate about 22 million clocks in ~30 s.

With `+define+BOARD`, the same bench instantiates the real board top on the Xilinx primitive
stand-ins in `dv/tb/xilinx_stubs.sv` (MMCM, BUFG, ODDR), so clocks, resets, the PHY reset
counter and the pin wiring are under the same bit-exact checks.

## The tests

| test | stimulus | proves |
|---|---|---|
| `test_tone_bitexact` | 2 kHz tone from +30 deg | all stages and frames bit-exact; DOA 30; LEDs and display |
| `test_direction_sweep` | 9 segments: noise and voice from -90..+90, one with two sources | direction within 5 deg each time, louder of two wins, bit-exact across source changes |
| `test_extremes_bitexact` | all 1s, all 0s, random bits, Nyquist toggling, slow square wave | every saturation and wrap path, bit-exact (and asserts saturation really happened) |
| `test_manual_steer_and_quiet` | SW15 + beam 5, threshold 2^31 | audio from beam 5 only, flags = quiet+manual, display shows `P-` and -65 deg |
| `test_quiet_room` | mic noise only, threshold 2^20 | quiet flag, LEDs off, display `----` |
| `test_full_block_size` | voice from -35 deg, the board's real 2048-sample block | bit-exact at the real configuration |
| `test_raw_mic_wiring_check` | a tone on mic 3 only, SW14 + mic 3 | packets carry mic 3's own filtered samples, flagged raw |
| `test_board_top` | noise from -60 deg, whole board top | bit-exact through the MMCM/reset wrapper; frames on the RMII pins |

The other tests use 256-sample blocks so they run 8x faster; the block size is a parameter, and
`test_full_block_size` covers the real one.

## Bugs it caught

- **FIR pipeline tags one stage late** (development): the accumulator started on the second
  product of each channel and ended on the first of the next, effectively shifting every
  coefficient by a tap. Outputs looked like plausible audio, off by a few counts. The first
  bit-exact comparison flagged it at sample 0.
- **FIR coefficients not symmetric**: `test_fir_coeffs` found the DC-gain correction was put
  on one middle tap, making a 48-tap (even-length) filter slightly non-linear-phase. Fixed by
  splitting it over the two middle taps.

## What the AI design review found

A separate review (another Claude session reading the code cold) found no datapath bugs but
these, all fixed before merge:

- **PHY straps**: the LAN8720A reads its mode from its RX pins when reset releases; this design
  doesn't use them, and Vivado pulls unused pins down by default, which could force 10 Mbit
  half duplex. The XDC now sets unused pins to no pull.
- **CIC path length**: integrators and combs in one clock were 8 adders deep; now 4.
- **No way to check mic pairs**: added the SW14 raw-mic mode and rewrote bring-up step 3.
- **A size cast** in the squarer that one reading of the standard would truncate to 16 bits.
- Wrong numbers in the docs (beam width, FIR stopband) and in lab 7.

## What isn't covered

- Real mics: their timing, gain mismatch between mics (lab 5), and room echoes. The simulation
  uses ideal plane waves and matched mics.
- The PHY itself. The tests check the bytes and the RMII timing of our side; the LAN8720 is
  the same part the detector SoC already uses on this board.
- Vivado's view of the design (timing, inferred RAMs): see the Vivado results in the
  README.

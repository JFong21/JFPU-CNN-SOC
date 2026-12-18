# 4. The RTL, block by block

```
 board/nexys_a7_bf_top.sv   MMCM (100 MHz, 50 MHz, 50 MHz @306 deg), resets, PHY reset, pins
 └─ rtl/bf_core.sv          switch sync, wiring
    ├─ pdm_rx       PDM clock out, 2 mics per data line in        -> 8 bits / 32 clocks
    ├─ cic_decim    8 x order-4 CIC, /16                          -> 8 x 18 bit / 512 clocks
    ├─ fir_dc       48-tap FIR /4 + DC blocker, one multiplier     -> 8 x 16 bit / 2048 clocks
    ├─ beamformer   37 beams, power, direction, audio tap          -> 37 beams / 2048 clocks
    ├─ bf_pkt       builds the UDP payload in a 2 x 1 KB RAM       -> one packet / 256 samples
    ├─ udp_tx       Ethernet/IP/UDP framing, CRC, RMII (eth_clk)   -> 722 bytes / 5.24 ms
    └─ bf_display   LEDs and 7-segment
```

Constants live in `rtl/bf_cfg.svh`, generated from `model/bfmodel.py` by `model/gen.py`, so
the model and the hardware can't disagree about a number.

## The budget: why time-multiplexing works

At 100 MHz there are 2048 clocks between two audio samples (100e6 / 48828). The work per
sample:

| block | work per audio sample | clocks used | hardware |
|---|---|---|---|
| CIC integrators | 64 PDM frames x 8 mics x 4 adds | runs in parallel at 1/32 rate | 8 x 8 adders, 18 bit |
| FIR | 8 mics x 48 taps | 384 + 3 of 2048 (19%) | 1 multiplier |
| DC blocker | 8 | 8 | shifts and adds |
| beamformer | 37 beams x 8 mics | 296 + 6 of 2048 (15%) | 1 interpolation multiplier, 1 squarer |

This is the same "fold the work onto fewer units" idea as the CNN accelerator: a dedicated
multiplier per tap would be 384 DSP slices; time-sharing one costs a counter and a RAM.

## pdm_rx

Makes `pdm_clk` = `!cnt[4]` straight from a flip-flop (a clean clock out, no glitches) and
captures each data line twice per period: the mic that drives during the high phase is sampled
at count 16, the low-phase mic at count 0, both from a 2-flop synchronizer (the data comes back
from outside, asynchronous to our clock). Sampling ~150 ns into each 160 ns half gives the mic
the most time to drive the line. The counter starts in the low phase, so the first rising edge
after reset is a clean one and frame 0 is the first full period.

## cic_decim

Eight copies, all updated on the same strobe. The four integrators are a combinational chain
(the new value of stage 1 feeds stage 2 in the same clock), which matches the model's
`cumsum` exactly. Every 16th strobe the combs run one clock later, from the last integrator's
register. Each stage gets its own clock (integrator s one clock after s-1, then the combs one
per clock), so every path is a single 18-bit adder; because each stage reads the value its
neighbour just computed, the result is still exactly the model's cumulative sums. The first
version did all 8 adders in one clock and missed 100 MHz.

## fir_dc

- **History RAM** 8 x 64 x 18 bits, address `{channel, slot}`. A sequencer writes the 8 CIC
  outputs one per clock.
- Every 4th CIC sample, the **filter pass** issues 384 reads (channel by channel, tap by tap)
  of history and coefficient ROM. Pipeline: read (1 clock) -> multiply (1) -> accumulate (1).
  Tags (`first`, `last`, `ch`) travel alongside so the accumulator knows when to restart and
  when a result is done. That pipeline alignment was the one bug the bit-exact test caught
  during development: the tags were one stage too late, which shifted every coefficient by a tap.
- **DC blocker**: one result every 48 clocks, so it's a single stage with 8-entry state arrays.

## beamformer

- **History**: two copies of an 8 x 32 x 16 RAM so both interpolation samples read in the same
  clock (one per copy).
- **Delay ROM**: 37 x 8 Q5.8 delays from `mem/delay_tab.hex`.
- **Pipeline**, one (beam, mic) term per clock:
  `c0` ROM read -> `c1` history reads at `n-k` and `n-k-1` -> `c2` `(x1-x0)*f` ->
  `c3` add `x0`, accumulate 8 terms, `>>3` -> `c4` square, audio tap, read this beam's sum ->
  `c5` add, mean -> `c6` argmax.
- **Power**: 37 accumulators of 43 bits; on the block's first sample they restart, on its last
  the mean (`>> 11`) is stored in `pres[]` and the running argmax is updated beam by beam, so
  the direction is ready the clock after beam 36, no separate search pass.
- **Audio tap**: the beam equal to `audio_sel` (the last direction, or the switches) is copied
  out as the audio sample.

## bf_pkt and udp_tx

See guide 5. `bf_pkt` writes audio bytes into one RAM half as they arrive; after the pass
that produced the 256th sample it copies the 16-byte header and 37 powers in (164 clocks), flips
halves, and toggles `start_tgl`. `udp_tx` runs on the 50 MHz Ethernet clock and reads the RAM's
other port. The RAM is the clock-domain crossing for the data; the toggle crosses through two
flip-flops.

## bf_display

Angle digits and the LED position for each of the 37 beams are lookup tables built at
elaboration (a loop over constant indices), not dividers: the first build's worst path was
`(beam*15+18)/36` and `/10`, `%10` in one clock from the switches to the LEDs, 1.8 ns too slow.
The inputs are registered first; they only change when a block ends.

## Clocks

The MMCM makes all three clocks from the board's 100 MHz oscillator, so they're related and
Vivado times every path between them. The forwarded PHY clock is shifted to 306 deg (3 ns
early) so that it arrives at the PHY at the right time relative to our TX data; that setup
and its constraints come from the detector SoC, which already closed timing with them.

# 8. Labs

From Python-only to new hardware. Each lab says what to change and how to check it.

1. **Move the source** (Python). In `model/evaluate.py`, plot the 37 beam powers for one
   source at 20 deg as a bar chart. Then two sources, at -40 and +30 deg, equal loudness: can
   you see two peaks? How close can they get before they merge? (Hint: guide 1's beam width.)

2. **Spacing vs aliasing** (Python). Set `MIC_D = 0.05` in `bfmodel.py` and rerun the
   sweep with a 5 kHz tone. Where does the fake direction show up? Compute it from
   `sin(theta_alias) = sin(theta) - lambda/d`.

3. **Sub-degree accuracy** (Python, then host). The peak beam is quantized to 5 deg. Fit a
   parabola through the peak power and its two neighbours; the vertex gives a finer angle.
   Do it in `host/bf_listen.py` from the packet's powers (no RTL change). How much does the
   rms error in `doa_sweep.txt` drop?

4. **Tapering** (Python, then ROM). Weight the mics (e.g. Hann window) before summing. Plot
   the beam pattern: sidelobes drop, the main lobe widens. To put it in hardware you need a
   weight per (beam, mic): widen the delay ROM, add a multiply in stage c3.

5. **Mismatched mics** (Python). Real mics differ in gain by +-1 dB and in phase. Add random
   gains in `acoustics.mic_signals` and rerun the sweep. How bad does it get? Then design a
   calibration: a source at 0 deg, measure each mic's power, store a correction per mic.

6. **Interpolation error** (Python). Compare linear interpolation with an exact (FFT) fractional
   delay for tones at 1, 3 and 5 kHz. At which frequency does the error reach -30 dB? Would a
   4-tap (cubic Lagrange) interpolator be worth one more multiplier?

7. **A 2D array** (design). Put 8 mics on a circle of radius 4 cm. Now delays depend on
   azimuth over a full 360 deg: no front/back confusion. Rewrite `delay_table()` for
   positions (x, y). The datapath stays the same, but beam numbers are 6 bits everywhere
   (`ib`, `doa`, `audio_sel`, `pow_idx`, the 512-entry delay ROM, the packet), so 72 beams at
   5 deg means widening those to 7 bits and the ROM to 1024 entries. The clock budget is fine
   (72 x 8 = 576 of 2048 clocks).

8. **Add the RV32I** (RTL). Put the JFPU core (from the repo root SoC) next to the beamformer,
   expose `pres[]`, `doa` and the switches as memory-mapped registers, and move the quiet
   threshold, the display and the packet header into firmware. A good exercise in what
   belongs in hardware (the 2048-clock sample loop) and what in software (decisions at 24 Hz).

9. **Frequency-domain beamforming** (big). Replace delay-and-sum with an FFT per mic and a
   phase rotation per beam per frequency bin; then try MVDR (Capon), which adapts the weights
   to null out interferers. Compare the beam patterns in Python first.

10. **Timing exercise** (Vivado). Shrink the clock period in `constraints/nexys_a7_bf.xdc` to
    6 ns and find the first path that fails. Which block is it, and would adding one pipeline
    stage fix it? (The CIC's combinational 4-adder chain is the usual suspect.)

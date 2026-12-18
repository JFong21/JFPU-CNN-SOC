# Learning guides: the microphone-array beamformer

Beginner guides to the DSP and the hardware in this folder. Each one explains the idea first,
then shows exactly how this design does it, with file names and real numbers you can check in
the code or by running `make eval` and `make test`.

| # | guide | covers |
|---|---|---|
| 1 | [Sound, arrays and beams](01-sound-and-arrays.md) | wavelength, time delays, delay-and-sum, beam patterns, spatial aliasing, why 1 inch spacing |
| 2 | [PDM and decimation](02-pdm-and-decimation.md) | 1-bit audio, noise shaping, CIC filters, FIR decimation, aliasing, the rate plan |
| 3 | [Fixed point](03-fixed-point.md) | bit widths, wrap-around vs saturation, rounding, the DC blocker, fractional delays |
| 4 | [The RTL, block by block](04-rtl-walkthrough.md) | every module, time-multiplexing budgets, pipelines, the clock domains |
| 5 | [Network and display](05-network-and-display.md) | the UDP packet, RMII, CRC-32, IP checksum, broadcast, the host tool |
| 6 | [Verification](06-verification.md) | the bit-exact model, the testbench, what each test proves, bugs it caught |
| 7 | [Parts, wiring and bring-up](07-parts-and-build.md) | parts list, wiring, building the array, Vivado, first power-on checklist |
| 8 | [Labs](08-labs.md) | exercises from Python-only to new hardware |

## The one-paragraph version

Sound from one direction reaches each microphone at a slightly different time. If you delay
each microphone's signal by exactly the amount that undoes those differences and add them up,
sound from that direction adds up 8x stronger while sound from elsewhere partly cancels: a
"beam". Do that for 37 directions at once, measure which beam is loudest, and you know where
the sound comes from. The rest is plumbing: the mics speak a 1-bit, 3 MHz format (PDM), so the
FPGA first filters and slows that down to ordinary 16-bit, 48.8 kHz audio.

## Plots

`make eval` regenerates these (in `img/`):

| file | shows |
|---|---|
| `pdm_spectrum.png` | a PDM mic's output: the tone, and the quantization noise pushed above the audio band |
| `decimation.png` | the CIC and FIR responses and the bands that would fold onto our audio |
| `beam_pattern.png` | how much a beam hears from each direction, at 1, 2 and 4 kHz |
| `doa_sweep.png`, `doa_sweep.txt` | direction found by the bit-exact model vs the truth |

## Glossary

- **PDM**: pulse-density modulation. A 1-bit stream at MHz rates whose density of 1s follows the audio.
- **Decimate**: keep one sample in N (after low-pass filtering so nothing folds down).
- **CIC**: cascaded integrator-comb, a multiplier-free decimation filter.
- **FIR**: finite impulse response filter, a weighted sum of the last N samples.
- **Beam**: the array's output when steered toward one direction.
- **DOA**: direction of arrival.
- **Broadside / end-fire**: perpendicular to the array (0 deg) / along it (+-90 deg).
- **ULA**: uniform linear array, mics evenly spaced on a line.
- **RMII**: the 2-bit, 50 MHz interface between the FPGA and the Ethernet PHY chip.

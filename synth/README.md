# Polyphonic music synthesizer

Play the Nexys A7 like an instrument. Plug a USB keyboard into the board's USB host port and
headphones or a powered speaker into its audio jack; two rows of the keyboard are a piano. Sixteen
voices, eight waveforms (sine, triangle, anti-aliased saw / square / pulse, three FM sounds), four
envelopes, a resonant filter, a sustain pedal, and a live spectrogram of what you play on a VGA
monitor. All of it is RTL; no CPU.

```
 PS2_CLK/DATA ─ sy_ps2 ─ sy_keys ─ events ─┐   (the board's PIC24 turns USB into PS/2)
 SW[15:0] ─────────────────────────────────┴ sy_engine: 16 voices, one multiplier, 48.8 kHz
     voice: oscillator (PolyBLEP / sine table / 2-op FM) ─ state-variable filter ─ x ADSR ─ mix
 sample ─ sy_out: linear interpolation x32 ─ 2nd-order delta-sigma 1.56 MHz ─ AUD_PWM (open drain)
 sample ─ sp_engine (../spectro/rtl): 512-point FFT ─ scrolling spectrogram ─ VGA
```

The full story, from PS/2 frames to aliasing and PolyBLEP, FM, envelopes, the filter and one-pin
audio, is in the learning guide [53. A music synthesizer in hardware](../docs/learn/53-music-synthesizer.md).

## Playing it

| keys | |
|---|---|
| `Z S X D C V G B H N J M , L . ; /` | C3 .. E4 (white keys on the bottom row, black keys on the row above) |
| `Q 2 W 3 E R 5 T 6 Y 7 U I 9 O 0 P [ = ]` | C4 .. G5 |
| left / right arrow | octave down / up (0..6; 3 at reset = the rows above) |
| space | sustain pedal |
| Esc | all notes off (release); also frees a note stuck by a lost keyboard byte |

| switches | |
|---|---|
| SW2..0 | waveform: 0 sine, 1 triangle, 2 saw, 3 square, 4 pulse 25%, 5 FM e-piano, 6 FM bell, 7 FM metal |
| SW4..3 | envelope: 0 organ, 1 pluck, 2 pad, 3 bell |
| SW8..5 | filter cutoff: 0 off, 1 = 7 kHz ... 15 = 80 Hz |
| SW10..9 | resonance: none, some, more, a lot |
| SW11 | the envelope opens the filter ("wah") |
| SW13..12 | volume: 0 normal, 1 loud, 2 soft, 3 softer |
| SW14 | spectrogram zoom (0..11.4 kHz) |
| SW15 | aliasing on: plain saw/square without PolyBLEP, to hear the difference |

LEDs: one per voice. Display: last note (letter, `.` = sharp, octave), `o` + the keyboard's octave,
`C` for 0.3 s after the mix clipped, the number of voices sounding.

## Status

| | |
|---|---|
| Python model | `model/symodel.py`, bit exact with the RTL; `model/gen.py` writes `rtl/sy_cfg.svh` and `mem/*.hex` |
| RTL | `rtl/sy_ps2.sv`, `sy_keys.sv`, `sy_engine.sv`, `sy_out.sv`, `sy_seg.sv`, `sy_core.sv`; board top `board/nexys_a7_synth_top.sv` |
| Simulation | 12 tests pass (`make test`, ~3 min): engine samples bit exact in 4 scenarios (all waveforms x envelopes x filter settings, voice stealing / pedal / panic, aliasing on/off + clipping, 16 voices worst case: 710 of 2048 clocks); PS/2 waveforms with glitches, bad parity and cut frames; audio-pin bits; the whole board top from the keyboard pins to the audio pin; quality floors; lint |
| Sound quality | **simulation only**: [docs/quality.md](docs/quality.md). Pitch error 0.0003 cents; PolyBLEP lowers aliasing ~20 dB; sine THD+N 92.6 dB in the samples; at the pin 63 dB below full scale in 20 Hz..20 kHz |
| Demo | `make render`: a 12.7 s tune played on the PS/2 pins of the board top in simulation, WAV from the audio pin's bits through a model of the board's filter |
| Size / timing | open-source estimate only (`make est`): board top 3.7k LUTs, 2.3k FFs, 18 DSPs (17 are the spectrogram's), 36 RAMB36 + 2 RAMB18; the synth alone 2.4k LUTs, 1 DSP. Worst path by depth.py 8.2 ns (`sy_out`), engine 7.6 ns; nextpnr (without the spectrogram, whose cascaded RAM it can't place) 82-86 MHz over 3 seeds |
| Vivado 100 MHz | **not run yet** |
| Hardware | **not tried yet**: the keyboard path, loudness and the board filter's cutoff (assumed 15 kHz) are unconfirmed |
| Coverage | not measured (line/toggle) |

## Try it on the board

1. `make bit` (Vivado 2023.2 on PATH), program `build/nexys_a7_synth.bit`.
2. Plug a USB keyboard into the USB host port (the one labelled USB HOST, not PROG/UART) and
   headphones into the audio jack (start with SW13..12 = 11, softer). A VGA monitor is optional.
3. Press Z, then Q: two Cs an octave apart. Move SW2..0 through the waveforms.

## Files

| | |
|---|---|
| `model/symodel.py` | the bit-exact model (keyboard decoder, voices, output stage, board filter model) |
| `model/gen.py` | ROM images and constants for the RTL |
| `model/quality.py` | `make quality`: pitch, aliasing, output chain, envelopes, filter -> `docs/quality.md` |
| `dv/test_synth.py` | `make test` |
| `dv/render.py` | `make render` |
| `scripts/est.sh`, `scripts/build.tcl` | open-source estimate, Vivado build |

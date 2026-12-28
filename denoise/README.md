# Noise-removing microphone

Talk into the Nexys A7's onboard microphone and hear yourself in headphones on its audio jack with
the background noise turned down, 12 ms later. A 512-point short-time Fourier transform, a small
recurrent neural network (dense, GRU, dense: 90,048 int8 weights) that sets a gain for each of
85 frequency bins 190 times a second, and the inverse transform. All of it is RTL; no CPU.

```
 M_DATA ─ pdm_rx / cic_decim / fir_dc (beamformer/rtl, 48.8 kHz) ─ x2^SW5..4
   ─ dn_engine (every 256 samples):  ring ─ sqrt-Hann ─ dn_fft ─ log power of bins 0..84
        ─ dn_nn: dense 85->64 tanh ─ GRU 128 ─ dense 128->85 sigmoid  (one multiply-add a clock)
        ─ gains x spectrum ─ dn_fft again (inverse as forward FFT of conj) ─ sqrt-Hann ─ overlap-add
   ─ output ring, read 576 samples behind ─ x2^SW1..0 ─ sy_out (synth/rtl): interpolate, delta-sigma ─ AUD_PWM
```

| | |
|---|---|
| Sample rate | 100 MHz / 2048 = 48,828 Hz (the mic front end's rate) |
| Frame | 512 samples (10.5 ms), a new one every 256 (5.24 ms), sqrt-Hann in and out |
| Band | 0 .. 8 kHz (bins 0..84); above that the output is silent (the training speech is 16 kHz) |
| Network | 85 log powers -> dense 64 (tanh) -> GRU 128 -> dense 85 (sigmoid) = one gain per bin; int8 weights, Q14 activations, 40-bit accumulators, table tanh/sigmoid |
| Work per frame | 106,220 clocks of the 131,072 allowed (network 95,208) |
| Delay | **11.94 ms** mic pin to audio pin (simulation); 11.80 ms of it in the engine |

The full story, from "what is a mask" to the one-multiplier GRU, is in the learning guide
[61. A noise-removing microphone](../docs/learn/61-noise-removing-microphone.md). Training data,
licenses and how to retrain: [ml/README.md](ml/README.md).

## Status

| | |
|---|---|
| Python model | done, bit exact with the RTL: `model/dnmodel.py` |
| RTL | done: `rtl/dn_fft.sv`, `dn_nn.sv`, `dn_engine.sv`, `dn_core.sv`, `dn_mem.sv`; board top `board/nexys_a7_dn_top.sv` |
| Simulation | `make test` (~1 min): network gains, engine samples (3 switch settings), the board top from the PDM pin to the audio pin's delta-sigma bits, all bit exact; the delay |
| Quality | **simulation only**, held-out speakers and noises: [docs/eval.md](docs/eval.md) |
| Size / timing | open-source estimate only (3.0k LUT, 2.5k FF, 21 DSP, 27+5 BRAM; worst path 8.55 ns est, nextpnr 79-80 MHz). nextpnr alone would say 100 MHz fails; it has read 30-45% slow here (the synth: 82-86 MHz in nextpnr, +0.92 ns slack in Vivado), so 100 MHz is likely but unproven |
| Vivado 100 MHz | **not run yet** |
| Hardware | **not tried yet**; the real mic's level and channel are guesses |
| Coverage | not measured |

Test set (held-out speakers and noises, 0-15 dB SNR): PESQ 1.61 unprocessed, 1.74 classical
Wiener, **2.03** network (int8 = float); SI-SDR 7.8 / 10.1 / **14.2** dB. On clean input the
network costs some SI-SDR (44.5 -> 33.5 dB). Full table: [docs/eval.md](docs/eval.md). Before/after
WAVs: `make wavs`.

## Try it on the board

1. `make bit` (Vivado 2023.2), program `build/nexys_a7_dn.bit`.
2. Plug **headphones** into the audio jack (a speaker near the mic will howl).
3. Talk. Flip SW14 to hear the same thing without noise removal.

| switch / LED | |
|---|---|
| SW1..0 | volume x1, x2, x4, x8 |
| SW5..4 | mic gain x1, x2, x4, x8 (both saturate) |
| SW13..12 | how far noise may be turned down: no limit, -20, -12, -6 dB |
| SW14 | bypass: gain 1 on 0-8 kHz (same delay and band, no noise removal) |
| SW15 | which half of the mic clock to sample (if you hear nothing, flip it) |
| LED7..0 / LED15..8 | input / output level (each LED 12 dB) |

## Files

| | |
|---|---|
| `model/dnmodel.py` | the bit-exact model (spec of truth); `model/gen.py` writes `rtl/dn_cfg.svh` and `mem/*.hex` |
| `ml/` | data prep, training, quantization, the classical baseline, scoring, WAVs ([ml/README.md](ml/README.md)) |
| `mem/dn_params.npz` | the integer network (from `ml/dn_quant.py`) |
| `dv/test_dn.py`, `dv/tb/` | the tests; `dv/render.py` runs a test sentence through the whole board top to a WAV |
| `scripts/build.tcl`, `scripts/est.sh` | Vivado build; open-source estimate |

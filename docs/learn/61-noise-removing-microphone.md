# 61. A noise-removing microphone

Talk into the Nexys A7's microphone next to a running tap, a fan or traffic, and hear your voice
in headphones with the noise turned down, 12 ms later. This guide builds that in RTL: a short-time
Fourier transform, a small recurrent neural network that decides, 190 times a second, how much of
each frequency to keep, and the inverse transform back to sound. It also covers where the speech
and noise to train it came from, how to test it fairly, and how a 90,000-weight network fits in
one multiplier.

Files: `denoise/` ([README](../../denoise/README.md)). The spec of truth is
`denoise/model/dnmodel.py`; the RTL matches it bit for bit. **Everything here is from
simulation.** Vivado has not been run and nothing has been tried on the board; size and timing are
open-source estimates (guide 31).

```
 M_DATA ─ pdm_rx ─ cic_decim ─ fir_dc (beamformer/rtl, 48.8 kHz) ─ x mic gain (SW5..4)
   ─ dn_engine, every 256 samples (5.24 ms):
       last 512 samples x sqrt-Hann ─ FFT ─ bins 0..84 (0-8 kHz) ─ log power ─ dn_nn ─ 85 gains
       gains x spectrum ─ inverse FFT ─ x sqrt-Hann ─ overlap-add ─ output ring
   ─ 576 samples after it came in ─ x volume (SW1..0) ─ sy_out (synth/rtl) ─ AUD_PWM ─ jack
```

## 61.1 Removing noise by turning bins down

A microphone hears speech plus noise, added together. In the frequency domain that is still
true: every short slice of sound has a spectrum, and each frequency bin holds some speech and
some noise. Speech is bursty and has structure (harmonics of the voice's pitch, formants that
move); a tap or a fan is steadier and spread out. So a bin that holds mostly noise can be
turned down and a bin that holds mostly speech left alone. That gain per bin, between 0 and 1,
is called a **mask**.

The classical way picks the mask from a running estimate of the noise: track the quietest
level each bin reaches over the last second or two (that is the noise floor), compare the bin
to it, and turn it down when it's close (a **Wiener filter**, section 61.7). That works
for steady noise and fails for noise that changes: a dog bark, dishes, a passing car all look
like speech to it.

A neural network can learn what speech looks like instead, from thousands of examples, and set
the mask from that. Ours is tiny: 90,048 weights.

## 61.2 The short-time Fourier transform, and why it costs 10.5 ms

Every 256 samples (5.24 ms at 48.8 kHz) take the last 512 samples, multiply by a window, and
FFT them: 257 bins, 95.4 Hz apart. Multiply each bin by its gain, inverse-FFT, multiply by the
window again, and add the result onto the previous frame's second half (**overlap-add**).

The window is **sqrt-Hann**, `sin(pi i / 512)`. Used twice (before the FFT and after the inverse)
it becomes a Hann window, and Hann windows shifted by half their length add up to exactly 1. So
with every gain at 1 the output is the input, exactly (`test_model_bypass_is_band_limited_copy`
checks the fixed-point version stays within 6 LSB of that).

The price is delay. An output sample is only final once both frames that overlap it are done, and
the later one ends 512 samples after the earliest sample it covers: **10.49 ms** is built into
the method. Shorter frames would cut it but blur frequency (190 Hz bins can't separate a
man's voice harmonics). 512 is the usual compromise for speech.

## 61.3 What the network sees and says

- **In:** the log power of bins 0..84 (0 to 8 kHz): `log2(re^2 + im^2)` with 3 fraction bits, the
  same log the spectrogram uses (guide 22's `log2q`), minus 192. Log, because speech and noise
  levels vary by 60 dB and a network wants inputs of similar size.
- **Network:** dense 85 -> 64 with tanh, a **GRU** with 128 units, dense 128 -> 85 with a sigmoid.
- **Out:** 85 gains, one per bin. Bins above 8 kHz get 0: the training speech has nothing there
  (it was recorded at 16 kHz), so the output is band limited to 8 kHz, like a wideband phone call.

Why a GRU (gated recurrent unit)? To tell noise from speech you need memory: the noise floor is
what a bin does over the last second, not this 10 ms. A GRU keeps a state vector `h` of 128
numbers from frame to frame and decides each frame how much of it to keep:

```
r = sigmoid(W_ir a + W_hr h + b_r)         reset gate: how much old state feeds the candidate
z = sigmoid(W_iz a + W_hz h + b_z)         update gate: keep the old state or take the new
n = tanh(W_in a + b_in + r * (W_hn h + b_hn))    candidate state
h' = (1 - z) n + z h
```

RNNoise (Valin 2018), the classic small denoiser, uses the same idea with 22 bands; we predict
all 85 bins because we can afford it, which lets the mask cut between the voice's harmonics.

## 61.4 Data you're allowed to use

| | what | license |
|---|---|---|
| speech | Google Speech Commands v0.02: 105,829 one-second words from 2,618 speakers | CC BY 4.0 |
| noise | ESC-50: 2,000 five-second clips of 50 kinds of environmental sound | CC BY-NC 3.0 |
| noise | Speech Commands' background recordings (tap, dishes, bike, white and pink noise) | CC BY 4.0 |

The better speech corpora (LibriSpeech, VCTK, the DNS Challenge) weren't reachable from the build
machine, so the speech is single words. `dn_prep.py` strings 3-6 words from one speaker together
with pauses into 4 s "sentences" (pauses matter: the network must learn to silence noise between
words). Clips with a noisy background of their own are dropped (loud part < 30 dB above the quiet
part): 82,541 kept. ESC-50 is non-commercial: fine for learning, not for a product.

**Fair testing means nothing in the test set was heard in training.** Speakers: Speech Commands
ships its own split by speaker, so the 213 test speakers are never in training. Noises: ESC-50
comes in 5 folds; folds 1-3 train, 4 validates, 5 tests (new recordings of the same 44 kinds of
sound, not new kinds); the running-tap recording is test only.
ESC-50's human sounds (coughing, laughing, crying baby, sneezing, breathing, snoring) are left out:
a voice is what we keep.

Training examples are mixed on the fly, so the network never sees the same mixture twice: a 2.5 s
piece of speech at -42..-14 dBFS, a noise at -5..20 dB SNR, sometimes a steady hum or hiss
underneath, always a little mic hiss; 8% with no noise (it must leave clean speech alone), 5%
with no speech (it must turn noise down, not up).

## 61.5 The loss: score the output, not the mask

A natural target is the "ideal" mask, `|S| / |X|` per bin. But a mask error in a loud bin
matters more than in a silent one. So the loss compares what comes out, `g X`, with the clean
speech `S`, on compressed magnitudes (`|.|^0.3`, roughly how loudness is heard), plus 0.3 x the
same comparison with phase (the network can't change phase, so this mostly says: don't keep
noise that is out of phase with the speech). 10,000 steps of batch 32, about 1.5 h on 4 CPU cores.

## 61.6 Making it integer

The RTL has no floats. `dn_quant.py` turns the trained network into integers after training
(no retraining):

- **Weights:** int8, one power-of-two scale per layer, `w = q * 2^-s` with `s` as large as fits 127.
  The GRU's input and hidden weights share one scale, because their products add in one
  accumulator.
- **Activations** (layer outputs, the GRU state): int16 in **Q14**, 16384 = 1.0; tanh and
  sigmoid outputs are in [-1, 1] anyway.
- **Accumulators:** 40 bits. Biases are stored at the accumulator's scale.
- **Pre-activations** (accumulator before tanh/sigmoid): rounded and shifted to Q10, clamped to 18
  bits (±128.0: far outside where the tables change).
- **tanh and sigmoid:** one 8192 x 16 ROM, 4096 entries each, index = Q10 value >> 2 (steps of
  1/256 over ±8).

The int8 network scores the same as the float one (61.9). `dnmodel.net_step` is the integer
spec, and the RTL is tested against it.

## 61.7 One multiplier, 95,208 clocks

A frame comes every 524,288 clocks; the network needs 90,048 multiply-adds. One multiplier at one
multiply-add per clock is plenty, which keeps `dn_nn.sv` small:

- Every output value is a **job**: `acc = bias + sum(weight x input)` over one or two segments,
  then a finish step (table lookup, write). Dense 1 is 64 jobs over the 85 features. A GRU unit is
  four jobs (r and z over `a` then `h`, n over `a`, hn over `h`) and an element step. Dense 2 is
  85 jobs over the new state.
- The weights are stored **in exactly the order the jobs use them** (`gen.py`), so the weight
  ROM's address only counts up, and the same for the biases. No address arithmetic at all.
- The multiply-accumulate is pipelined: addresses, RAM outputs, product register, accumulator. A
  job's finish waits 3 clocks for it to drain. The element step (`r`, `z`, `n`, `h'`) takes 5
  clocks with one more multiplier, time-shared.
- The GRU state is two banks of a RAM: a frame reads bank A and writes bank B, then they swap, so a
  unit's new state never overwrites an old one another unit still needs.

The whole frame (`dn_engine.sv`): load 516, FFT 4,680, bins 90, network 95,208, synthesis load 516,
FFT 4,680, overlap-add 516: **106,220 clocks**, 20% of a frame period.

**The inverse FFT is a forward FFT.** For a spectrum `Y` whose inverse is real (it is: a real
signal's spectrum times real gains), `FFT(conj(Y)) = N x IFFT(Y)`. So the engine loads `conj(Y)`
into bins 0..84 and `Y` into the mirror bins 512-k, zeros elsewhere, and runs the same FFT again.
`dn_fft.sv` is the spectrogram's FFT with a load port for complex values. Before the inverse, `g X`
is shifted right by 20 (14 for the Q14 gain, 6 to keep the 9 bits of FFT growth inside 28-bit
words; the model asserts no word overflows).

**Fixed delay.** Output samples go into a 1024-sample ring at the position of the input samples
they came from, and the ring is read 576 samples behind the input: 512 for the frame plus 64
sample periods (131,072 clocks) for the work. The frame finishes in 106,220, so the output is
never late, and the delay is the same every time: **11.80 ms** in the engine, **11.94 ms** from
the mic pin to the audio pin (measured in simulation: a click in, the peak out, `test_board_delay`).
That's under the ~20 ms where people start to hear their own voice as an echo in headphones.

The classical baseline (`ml/dn_classic.py`, not in hardware) runs on the same STFT and band limit,
so the comparison is about the masks only: noise power per bin by **minimum statistics** (the
lowest smoothed level over 1.5 s, times a bias of 3), a **decision-directed** a-priori SNR
(Ephraim-Malah, alpha 0.98), Wiener gain `xi / (1 + xi)`, floored at -15 dB to keep "musical
noise" down. The bias and floor were picked on the validation set.

## 61.8 Checking it

`make -C denoise test` (~1 min, Verilator):

- **network**: 24 frames (random features across the whole input range, then a voice-like
  signal's), every gain equal to the model's, under 100,000 clocks a frame.
- **engine**: a voice-like test signal (made from a pulse train through formant filters, so no
  dataset is needed) with noise, one sample every 2048 clocks, network on / bypass / -20 dB floor:
  every frame's 85 gains and every played sample equal to the model's; no frame late.
- **board top**: a PDM bit stream on the mic pin to the audio pin: the samples into the engine
  equal to the beamformer's front-end model, every played sample, and every delta-sigma bit on
  the pin equal to synth's output model; the LED meters.
- **delay**: 11.94 ms, as above.
- **model**: bypass is the input low-passed at 8 kHz (within 6 LSB of a float STFT); the delay;
  the integer network against the float one.

## 61.9 How well it works (simulation, held-out data)

Test set (`make eval`, [denoise/docs/eval.md](../../denoise/docs/eval.md)): 240 four-second
sentences from **test speakers** mixed with **test noises** (ESC-50 fold 5 and the held-out
running-tap recording) at 0, 5, 10 and 15 dB SNR, plus 40 sentences with no noise. Scores at
16 kHz over 0..8 kHz, where the training speech lives.

| | unprocessed | classical (Wiener) | network int8 |
|---|---|---|---|
| PESQ, all noisy (1..4.64) | 1.61 | 1.74 | **2.03** |
| PESQ at 0 / 5 / 10 / 15 dB | 1.28 / 1.46 / 1.71 / 1.97 | 1.35 / 1.58 / 1.85 / 2.19 | 1.60 / 1.87 / 2.17 / 2.46 |
| STOI, all noisy (0..1) | 0.87 | 0.86 | **0.88** |
| SI-SDR, all noisy | 7.8 dB | 10.1 dB | **14.2 dB** |
| PESQ, no noise | 3.62 | 4.24 | 4.30 |
| SI-SDR, no noise | 44.5 dB | 44.4 dB | 33.5 dB |

How to read it:

- The network beats the classical method at every SNR: +0.42 PESQ and +6.3 dB SI-SDR over the
  input on average, against +0.13 and +2.3 dB for the classical method.
  The int8 network scores the same as the float one (within 0.01 PESQ), so quantization cost
  nothing measurable.
- STOI (intelligibility) barely moves, for every method. That's normal for single-mic noise
  removal: it makes speech nicer to listen to, not much easier to understand.
- **Clean input gets slightly worse** by SI-SDR (44.5 -> 33.5 dB): the mask never sits at exactly
  1.0, so quiet parts of clean speech are turned down a little. 33 dB is still far below hearing
  (PESQ goes *up*, probably because the -70 dBFS hiss in the "no noise" set is removed), but it is a real
  cost and it's why SW14 (bypass) exists.
- Delay: **11.94 ms** pin to pin, fixed. The classical method would have the same delay in
  hardware (same STFT).

These are simulation numbers on the dataset, with the dataset's kind of noise. Room echo, the
board mic's own noise and real conversation are not in it.

Listen: `make wavs` writes, for six test sentences, the noisy input, the classical output, the
network output, the clean reference and an A/B file (noisy for 2 s, then cleaned), plus a
spectrogram figure (`docs/img/spectrograms.png`).

![Spectrograms: noisy, classical, network, clean](../../denoise/docs/img/spectrograms.png)

## 61.10 Size and timing (estimates, no Vivado)

`make -C denoise est` (the [open-source flow](31-open-source-timing.md): Yosys for size,
`depth.py` and nextpnr-xilinx for timing). Whole board top, flat:

| | count | of the XC7A100T |
|---|---|---|
| LUTs (Yosys, reads ~20% high) | 3.0k + 42 RAM64M | ~5% |
| flip-flops | 2.5k | 2% |
| DSP48E1 | 21 (network, FFT and mic front end) | 9% |
| block RAM | 27 RAMB36 + 5 RAMB18 (weights 90 KB, table 16 KB, rings, FFT) | 22% |

Timing: the first version estimated 11.6 ns (the network's accumulator straight into the
tanh/sigmoid table address). Registering the pre-activations, the synthesis load, the output ring
write and the LED meters (all bit exact, +405 clocks a frame) brought the worst `depth.py` path to
**8.55 ns est**, which is in the mic front end's `fir_dc` (shared beamformer code that Vivado
closed at 100 MHz in other builds); the worst denoise path is 7.9 ns est. nextpnr: 78.5 / 79.6 /
80.1 MHz over three seeds (it reads 30-45% pessimistic). So 100 MHz looks likely but is **not
confirmed**: Vivado has not been run.

## 61.11 What's left

- Vivado and the board. The real mic's level is unknown (SW5..4 gives up to x8 gain; the network
  was trained on speech from -42 to -14 dBFS); a speaker near the mic will howl, use headphones.
- Better speech data. Words strung together are not conversation; LibriSpeech or VCTK would
  likely help most on running speech.
- Quantization-aware training, if a smaller network (fewer bits or units) is wanted.
- Lower delay: a 256-sample frame halves it (to ~6 ms) at the cost of frequency detail.

## Try this

1. Flip SW14 (bypass) while someone talks next to a noisy fan: same delay, same 8 kHz band, only
   the noise removal changes.
2. Set SW13..12 to 3 (noise turned down at most 6 dB): many people prefer a little noise left in,
   it sounds more natural than silence.
3. Train with `--h 64` and compare `make eval`: half the GRU, a quarter of its weights.
4. Listen to `denoise/docs/wav/*_ab.wav` (made by `make wavs`), then to the classical Wiener
   output on a dog bark: it can't tell a bark from a word.

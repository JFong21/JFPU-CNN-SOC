# 29. Recognizing spoken words

Phones and smart speakers wake up when you say a word ("Hey ...") and never send anything before
that. The listening is done by a tiny network that runs all the time on very little power. This
is called **keyword spotting**. This guide builds a small version on the Nexys A7. The board's
own microphone listens. The RTL turns the sound into a picture of its frequencies. The MNIST
build's CNN accelerator (guides 3 and 4), unchanged, recognizes ten words: yes, no, up, down,
left, right, on, off, stop, go.

Almost every piece already existed in this repository. The microphone front end is the
beamformer's (guide 18). The FFT is the spectrogram's (`spectro/`). The accelerator is the
MNIST build's. The CPU's new hardware multiply and divide (guide 28) does the arithmetic. What is
new is the glue between them, a network trained for sound, and a way to decide *when* a word
was said.

```
 mic (PDM, 3.125 MHz) -> CIC + FIR + DC blocker (48.8 kHz)                      beamformer/rtl
   -> every 5.2 ms: the last 10.5 ms x Hann -> 512-point FFT -> |X|^2           spectro/rtl/sp_fft
   -> sum 4 FFT frames -> 24 triangular bands -> log2 -> 24 bytes every 21 ms   kws/rtl/kws_engine
   -> 64-row feature RAM, slot 8 of the bus                                     kws/rtl/kws_io
 CPU: newest 48 rows (1.0 s) - their mean -> int8 [48][24]                     fw/kws.c
   -> conv 3x3x8 -> pool -> conv 3x3x16 -> pool -> conv 3x3x24 -> pool -> fc 12   the accelerator
   -> 12 scores -> sum 3 windows -> a word leads by a margin? -> LED, UART
```

Results in short (details in [kws/EVAL.md](../../kws/EVAL.md); everything was measured on
recordings, *not yet on the board*):

| | |
|---|---|
| official Speech Commands 12-class test set | 86.5% (int8, exactly what the SoC computes) |
| a continuous stream of words, other words and pauses | 66% of words found; 14.5 false alarms and 11.5 wrong words an hour |
| one inference | 119k cycles, 1.2 ms at 100 MHz, every 42 ms |
| network | 5.8k weights, 347k multiply-accumulates |

---

## 29.1 From sound to a picture

A CNN wants an image. A sound is a long list of numbers (48,828 a second here), and two people
saying "yes" give completely different lists. What they share is the *shape* of the spectrum
over time: the vowel "e" has energy at certain frequencies (its **formants**), and the "s" is a
hiss at 4 kHz and above. So the first job is to turn sound into a **spectrogram**: frequency
against time, like the spectrogram project's VGA picture.

1. **Frames.** Every 256 samples (5.2 ms) take the last 512 samples (10.5 ms). Speech hardly
   changes in 10 ms, so each frame is a snapshot.
2. **Window.** Multiply the frame by a Hann window (a smooth hump), so its sudden ends don't
   smear energy across every frequency.
3. **FFT.** A 512-point FFT gives 256 useful bins, 95.4 Hz apart, from 0 to 24 kHz. The power
   of bin k is re² + im².

That is exactly what `spectro/` already did, so `kws_engine.sv` reuses its FFT block
(`sp_fft.sv`), its window table and its log. Two things change.

**Coarser in time.** 5.2 ms frames are finer than needed. The engine adds up the power of four
frames, so one feature row covers 21 ms (1024 samples), the usual step for speech. This also
smooths out the noise.

**Coarser in frequency, in the ear's way.** 256 bins are too many, and they are spaced evenly,
but we hear pitch on a roughly logarithmic scale: 100 to 200 Hz sounds as far apart as 1 to
2 kHz. Speech recognizers therefore group the bins into **mel bands**, narrow at the bottom and
wide at the top. Here there are 24 bands from 150 Hz to 7.6 kHz. Each band is a triangle: it
takes the bins near its centre at full weight and fades out to its neighbours' centres.

```
weight
 1 |    /\      /\         /\              /\
   |   /  \    /  \       /  \            /  \
 0 |__/____\__/____\_____/____\__________/____\____ bins
      band 0  band 1     band 2          band 3      (wider and wider)
```

The usual mel formula, f = 700 (10^(m/2595) - 1), packs the lowest triangles closer than one
FFT bin (95 Hz). A triangle narrower than a bin is just noise. So the corner is moved from
700 Hz to 1400 Hz, which makes the low end more even. `model/gen.py` checks that every
triangle is more than one bin wide.

**Log.** Loudness, like pitch, is heard on a log scale, and a log turns "twice as loud" into
"+1", the same step at every level. The engine uses the spectrogram's log2 with 3 fraction bits
(8 steps per doubling of power, 0.38 dB a step), subtracts 160, and clamps the result to 0..255.
One byte per band.

## 29.2 Bands with one multiplier and no RAM races

Each bin belongs to two neighbouring triangles: to band j with weight w and to band j+1 with
weight 256 - w (weights are 8-bit fractions of 256). Look at the bins in order and two things
are true. The band index only ever goes up, and it goes up by at most one from one bin to the
next (the triangles are more than a bin wide). So the engine never needs a RAM of 24
running sums, with all the read-modify-write hazards that brings. Two registers are enough:

```
LO = sum of band j so far      HI = sum of band j+1 so far

bin k (slot j, weight w, power s):
    same slot as before:  LO += s*w            HI += s*(256-w)
    slot stepped to j+1:  LO is finished -> log -> feature byte for band j
                          LO  = HI + s*w       HI = s*(256-w)
after the last bin:       LO and HI are finished too
```

The products need no DSP block. w has 9 bits, so s·w is at most 9 shift-and-adds, one per
clock. s·(256 - w) is (s << 8) - s·w, with no second multiply. A band pass takes about 1,100
clocks. A feature row is due every 2,097,152 clocks, so being slow costs nothing. The whole engine is
busy about 1% of the time.

How big do the numbers get? Parseval's theorem says the power summed over all bins of a frame
equals 512 times the energy of the samples. That caps one bin's 4-frame sum below 2^48 and
a band below 2^58, so 51-bit and 58-bit registers can't overflow (`kwsmodel.py` asserts it).

## 29.3 Bit exact, all the way to training

The rule in this repository is that every block has a Python model that agrees with it bit
for bit (guide 12). Here that rule pays off in a new way. **The training data went through
the same model.** `kws_prep.py` takes each recording (16 kHz), resamples it to the board's
48,828 Hz (×3125/1024, exactly), applies a filter like the board's DC blocker, and calls
`kwsmodel.features()`. So the network learned on exactly the bytes the RTL will hand it. If a
rounding in the RTL ever changed, `make -C kws test` would fail before the network could
quietly get worse.

That model needed to be fast: 115,000 training examples × 192 FFTs each. The spectrogram's
model does one butterfly at a time in pure Python. `kwsmodel.fft_frames()` runs each FFT stage
on all frames at once in numpy integers. It does the same roundings in the same order, so it
gives the same bits, and the first test checks it against the scalar original.

## 29.4 The firmware's one job before the network: forget the volume

The board's microphone, its distance from the speaker and the speaker's voice all change the
level, and nobody measured the real mic's sensitivity. A log spectrogram turns a level change
into an *offset*: twice the power adds 8 to every byte. So the firmware takes the newest 48
rows (1.0 s, 1,152 bytes), computes their mean (one hardware divide), and subtracts it:

```c
x = clamp(feature - mean, -128, 127)     // int8, into act buffer 0 as [48][24]
```

Now the network sees the shape of the sound, not its level. Training also varies the level
(-20 to +6 dB) so that the clamps at 0 and 255 are seen too.

## 29.5 A network that fits the MNIST accelerator

The MNIST build's accelerator has 8 KB per activation buffer, 1,024 weight words of 8 bytes,
64 biases, and only "valid" 3×3 convolutions (no padding, no stride). The network was designed
backwards from those limits (`ml/kws_netdef.py`):

| layer | in | out | bytes out | weights (words) |
|---|---|---|---|---|
| conv1 3×3, 8 | [1][48][24] | [8][46][22] | 8,096 (of 8,192!) | 9 |
| pool (CPU) | | [8][23][11] | | |
| conv2 3×3, 16 | | [16][21][9] | 3,024 | 144 |
| pool | | [16][10][4] | | |
| conv3 3×3, 24 | | [24][8][2] | 384 | 432 |
| pool | | [24][4][1] | | |
| fc 4×1, 12 | | 12 scores | | 192 |

That is 777 of 1,024 weight words and exactly 64 biases. The input is time (48 rows) by
frequency (24 bands), so a 3×3 kernel sees 63 ms by 3 bands. After three pools a position in
conv3 sees about half a second. The fully connected layer is a "convolution" covering the whole
remaining map, the same trick as MNIST's fc (guide 3).

Training (`kws_train.py`, 30 epochs, about 5 minutes on a laptop CPU) adds **batch norm** after
each convolution because it trains much better. The accelerator has no batch norm, so
`kws_quant.py` folds it into the convolution before quantizing: w' = w·γ/σ, b' = (b - μ)·γ/σ + β.
Quantization is guide 2's recipe, unchanged: per-tensor int8 weights, int32 biases, M/2^S
calibrated layer by layer on the integer pipeline. It cost 0.3 points (86.75% → 86.46%), so
quantization-aware training wasn't needed.

The data is **Google Speech Commands v0.02**: 105,000 one-second clips of 35 words from 2,618
speakers. The usual task, used here, has 12 classes: the ten words, "unknown" (any of the other
25 words) and "silence" (background noise). Other words make up 30% of the training examples,
more than the usual 10%: that costs 2 points on the clip test below but cuts by about 40% how often
another word sets the spotter off in a stream (EVAL.md). The official test set has its own 4,890 clips, and
the training script never sees them. Its speakers are kept apart from the training speakers, so
the network can't simply remember voices.

## 29.6 When was the word said?

A test clip has one word, centred in one second. A microphone has an endless stream. The
firmware runs a window every 2 new rows (42 ms), so a word is seen by about 20 overlapping
windows: early ones see half of it, some see all of it, later ones see its end and silence.
If it reported the top class of every window, one "yes" would print "yes" ten times, and every
breath that looks a bit like "no" would print "no".

`detect()` in `fw/kws.c` does three cheap things:

1. **Average.** Sum the last 3 windows' scores, so one odd window can't fire.
2. **Margin.** Report a word only if it leads the runner-up (which might be "unknown" or
   "silence") by DET_MARGIN. This is the sensitivity knob.
3. **Hold.** After a word, ignore new ones for 40 rows (0.84 s): one utterance, one report.

The knob trades missed words for errors: false alarms (a word reported when none of the ten was
said) and wrong words (one of the ten heard as another). `kws_stream.py` builds a 2-hour stream
from the validation speakers (words, other words and pauses over changing background noise). It
runs the *integer* model and *this exact detector* on it and sweeps the knob. The chosen
setting (3 windows, margin 11250) finds 68.8% of the words at 14.5 false alarms and 13 wrong
words an hour there. On a separate 2-hour test stream it finds 66% at 14.5 and 11.5 an hour.
Why 2 hours: a 20-minute stream has only about 7 false alarms, too few to tune on; the first
version of this design was tuned that way and showed 21 an hour that turned out to be 41.
66% is much worse than 86% on clips, and that is normal. In a stream
the detector has to decide *when* as well as *what*, and every other word is a chance to be
fooled. Commercial systems close this gap with a lot more data and a second, bigger stage. Here
it is an honest starting point (see EVAL.md for what would help).

## 29.7 What the bus sees

kws_io sits in slot 8 (0x1800_0000). The detector build uses that slot for the sound tracker,
and the MNIST build leaves it empty. `soc_bus` gets a `KWS` parameter that opens a 4 KB window
there:

| offset | | |
|---|---|---|
| 0x000 | ID | 0x4B57_5331, "KWS1" |
| 0x004 | CTRL | [0] RUN (0 holds the engine at its start), [1] CH0 (the other mic clock half) |
| 0x008 | FRAMES | rows finished since RUN; the newest is in slot (FRAMES-1) mod 64 |
| 0x00C | STATUS | [7:0] overruns, [12:8] mic level (bit length of the last 5 ms's peak) |
| 0x010 | SAMPLES | audio samples since RUN |
| 0x800 | feature RAM | row slot s at 0x800 + 32·s, 24 bytes used of 32 |

The firmware reads 48 rows, while the engine keeps writing the next row into slot FRAMES mod 64.
That slot can't be one of the 48 unless the CPU falls 16 rows (336 ms) behind, and it takes
1.2 ms. `fw/kws.c` checks anyway and counts an error if it ever happens.

## 29.8 How it was checked

| level | test | what is compared |
|---|---|---|
| model | `kws/dv/test_kws.py::test_model_matches_reference` | fast numpy model = scalar model built from spectro's functions |
| engine | `test_engine_bit_exact` (2 runs) | every feature byte of 2 s of speech-like audio (vowels, hiss, silence, a full-scale square to hit 255) |
| engine | `test_engine_enable`, `test_engine_overrun` | RUN dropped mid-stream; a sample every 8 clocks (the engine needs ~28) |
| kws_io | `test_io_from_mic_pin` (2 runs) | PDM bits in either clock half → the samples it took → model; RAM and registers over the bus |
| bus | `make -C dv bus_kws` | 30,000 random requests against the KWS address map |
| SoC | `kws/dv/test_kws_soc.py::test_rom` | 64 test windows from the image ROM through firmware + accelerator: all 768 scores = integer model |
| SoC | `test_mic` ("yes", "stop") | a real clip as PDM on the mic pin, 194M cycles: every window's top class and margin = model, detections = Python detector, word found |

The last test is the whole system in one go: the PDM modulator, front end, FFT, bands, the
bus, the firmware's normalization, four layers on the accelerator, the CPU's pooling and the
detector. Each piece is checked against its model at the point where the bits come out, so a
failure points to the stage that broke.

**Not checked:** Vivado (timing at 100 MHz, how many block RAMs and DSPs), and the real board,
microphone and room. The testplan marks that as gap KWS-10.

## 29.9 Things to try

* Print the scores (SW1 up, `host/kws_listen.py --scores`) and watch "unknown" win when you say
  a word that isn't one of the ten.
* Move DET_MARGIN in `fw/kws_params.h` and feel the trade-off of section 29.6 for yourself.
* Train with your own voice: record clips at 16 kHz into a folder per word, add them to the
  training list in `kws_prep.py`, `make -C kws train`, `make fw`.
* A bigger network on the detector build's accelerator (64 KB buffers, padding and stride),
  or two-stage detection: this small one wakes a bigger one.

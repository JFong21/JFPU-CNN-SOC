# Keyword spotter: how well it works (simulation and dataset only)

Everything here was measured on recordings from **Google Speech Commands v0.02** (CC BY 4.0,
2,618 speakers, 1 s clips at 16 kHz), passed through the bit-exact model of the board's feature
front end (`model/kwsmodel.py`). Nothing here was measured on the board or with its microphone:
real-room accuracy, the real mic's level and which half of the PDM clock it answers in are
**unconfirmed** until the bitstream is built and tried (testplan KWS-10).

## The network on single clips

The official 12-class test set (`speech_commands_test_set_v0.02`, 4,890 clips, about 408 per
class; `_silence_` clips are background noise, `_unknown_` are other words). None of its
speakers is in the training or validation lists (checked by speaker id in review).

| model | accuracy |
|---|---|
| float (PyTorch, batch norm) | 86.75% |
| int8 on the accelerator (`ml/kws_intmodel.py`, bit exact with the SoC) | **86.46%** |

Post-training quantization cost 0.3 points, so there was no need for quantization-aware
training. Per class (int8):

| class | right | most often taken for |
|---|---|---|
| silence | 99.0% | unknown (3) |
| unknown | 94.1% | no (6), go (4) |
| yes | 91.9% | unknown (26), left (3) |
| no | 83.0% | unknown (28), down (19) |
| up | 80.9% | unknown (56), off (13) |
| down | 83.7% | unknown (39), no (25) |
| left | 86.9% | unknown (45), yes (6) |
| right | 85.1% | unknown (54) |
| on | 84.1% | unknown (36), off (9) |
| off | 82.1% | unknown (25), up (20) |
| stop | 89.3% | unknown (38), up (3) |
| go | 77.1% | unknown (48), no (21) |

The word-to-word confusions are the expected ones: no/go/down share a vowel, on/off/up differ
by a short consonant. Most other mistakes are a keyword called "unknown": the network was
trained with other words at 30% of its examples (the usual recipe uses 10%), on purpose. With
10% the same network scores 88.4% here, but in a stream (below) the same detector setting
raises about 1.7 times as many false alarms (34 vs 20 an hour over 4.5 hours of test streams),
mostly on other words, and a missed word costs a user less than a false one. For scale, published
small-footprint models reach 90-95% on this test set with 20-500k parameters; this one has 5.8k
weights and 347k MACs a window, sized to fit the MNIST build's 8 KB activation buffers and 8 KB
of weights without changing the accelerator.

How it was trained (`ml/`, `make -C kws data train`): every training clip three times with fresh
augmentation (time shift +-100 ms, the dataset's own background-noise recordings at up to 10%,
gain -20..+6 dB, a white noise floor at -80..-60 dBFS), other words 30% and silence 10% of the
set; 30 epochs of AdamW with one-cycle learning rate, label smoothing 0.05 and SpecAugment
masks, the epoch kept by validation accuracy; batch norm folded into the convolutions; per-tensor
int8 weights and int32 biases, activation ranges calibrated on the integer pipeline itself (like
`ml/quantize.py`).

## Listening to a stream

On the board the words don't come as neat 1 s clips: the firmware runs a window every 2 feature
rows (42 ms) and has to decide when a word happened. `ml/kws_stream.py` builds a continuous
stream like that from the dataset's validation or test speakers (50% keywords, 30% other words,
20% pauses, 0.4-1.2 s apart, over background noise that changes every 10 s), runs the bit-exact
features over the whole stream, the integer network on every window, and `fw/kws.c`'s detector
exactly. A word counts as found if the same word is detected between its start and 0.7 s after
its end. Any other detection is an error: a **wrong word** if it lands on a different keyword,
otherwise a **false alarm** (most land on other words, a few on noise).

The detector sums the scores of the last N_AVG windows and fires when a word leads the
runner-up by DET_MARGIN, then holds for 40 rows (0.84 s). `kws_stream.py --tune` sweeps N_AVG
1..3 and the margin on a **2-hour** validation stream (2,285 keywords) and keeps the setting
that finds the most words at no more than 30 errors (false alarms plus wrong words) an hour:
**N_AVG 3, DET_MARGIN 11250** (in `ml/detector.json` and `fw/kws_params.h`). Part of the curve:

| N_AVG | DET_MARGIN | words found | false alarms / hour | wrong words / hour |
|---|---|---|---|---|
| 1 | 4000 | 72.0% | 24.5 | 18.5 |
| **3** | **11250** | **68.8%** | **14.5** | **13.0** |

On a separate 2-hour **test** stream (testing-list speakers, 2,326 keywords) it found **65.9%** of
the words, with **14.5 false alarms** and **11.5 wrong words an hour**.

What changed in review, on the same 2-hour test stream:

| | words found | false alarms / h | wrong words / h |
|---|---|---|---|
| first version: other words 10%, N_AVG 2, DET_MARGIN 7000 (tuned on 20 minutes, false alarms only) | 68.4% | 31.0 | 17.0 |
| other words 30%, tuned on 2 hours, false alarms only (N_AVG 1, DET_MARGIN 4000) | 69.5% | 26.5 | 20.5 |
| other words 30%, tuned on 2 hours counting wrong words too (this build) | 65.9% | 14.5 | 11.5 |

Two lessons: a 20-minute stream has only ~7 false alarms, so tuning on it is noise (the first
setting showed 21 an hour on 20 minutes of validation speech and 41 on another 2 hours); and a wrong
word lights a wrong LED just like a false alarm, so the tuning target counts both. Pooled over
three test streams (4.5 hours) the two models compare like this when each is tuned the same way
on validation: first model 63.7% found at 19.8 + 9.8 errors an hour, this one 65.2% at 13.3 +
11.1.

The gap between 86% on clips and 66% in a stream is the usual one: in a clip the word is
centred and the class is known to be one of twelve; in a stream the detector must also decide
*when*, and every other word and noise burst is a chance for an error. In 95% of the validation
stream's keywords at least one window during the word had the right top class; the margin that
keeps errors down is what loses the rest. Ways to close it, not done here: train on stream-like
windows (words off centre, half words, words next to other words), a second "wake" stage, or a
bigger network in the detector build's 64 KB buffers. One more caveat: the stream's background
noise comes from the same six recordings the training augmentation used, so a real room's
false-alarm rate is unmeasured until the board runs.

## Bit exactness (what the simulations prove)

| check | where | result |
|---|---|---|
| vectorized feature model = scalar model from spectro's own functions | `dv/test_kws.py` | equal |
| RTL engine = model, every feature byte, 2 s of speech-like audio x 2 | `dv/test_kws.py` | equal |
| kws_io from the mic pin = model of the samples it took; RAM, registers | `dv/test_kws.py` | equal |
| SoC (core + accelerator + firmware) = integer model, 64 ROM windows | `dv/test_kws_soc.py::test_rom` | 768 of 768 scores equal, 56/64 right |
| SoC hearing a real "yes" and "stop" through the mic pin | `dv/test_kws_soc.py::test_mic` | every window's top class and margin equal to the model; the word detected |

The clips in `golden/clips/` (a "yes" and a "stop" from the official test set) were picked as
clear examples the network gets right; they show the chain works end to end, not how often it
is right (the tables above do that).

## Cost

| | |
|---|---|
| CNN on the accelerator + firmware pooling | 119,332 cycles a window (1.2 ms at 100 MHz) |
| windows | one every 42 ms: the CPU is busy about 3% of the time |
| feature engine | ~6,000 clocks per FFT frame (plus ~1,100 for the bands every 4th) of the 524,288 between frames |
| latency | a word is reported up to 3 windows (~126 ms) after the window that sees it well (N_AVG 3) |
| Vivado resources and timing | **not built yet** (estimate: the MNIST build's 12.3k LUT / 48 BRAM / 43 DSP plus spectro's FFT RAM, window and twiddle ROMs, 2-channel front end and a 4 KB feature RAM: about +6 BRAM36 and +8 DSP48) |

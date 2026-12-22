# Keyword spotter: how well it works (simulation and dataset only)

Everything here was measured on recordings from **Google Speech Commands v0.02** (CC BY 4.0,
2,618 speakers, 1 s clips at 16 kHz), passed through the bit-exact model of the board's feature
front end (`model/kwsmodel.py`). Nothing here was measured on the board or with its microphone:
real-room accuracy, the real mic's level and which half of the PDM clock it answers in are
**unconfirmed** until the bitstream is built and tried (testplan KWS-10).

## The network on single clips

The official 12-class test set (`speech_commands_test_set_v0.02`, 4,890 clips, about 408 per
class; `_silence_` clips are background noise, `_unknown_` are other words):

| model | accuracy |
|---|---|
| float (PyTorch, batch norm) | 88.49% |
| int8 on the accelerator (`ml/kws_intmodel.py`, bit exact with the SoC) | **88.36%** |

Post-training quantization cost 0.13 points, so there was no need for quantization-aware
training. Per class (int8):

| class | right | most often taken for |
|---|---|---|
| silence | 99.0% | |
| unknown | 77.5% | on, right, left |
| yes | 94.7% | unknown |
| no | 84.9% | go (25), down (14) |
| up | 87.5% | off (14), unknown |
| down | 83.7% | no (31), go (14) |
| left | 92.2% | unknown, yes |
| right | 93.9% | unknown |
| on | 87.4% | off (17), unknown |
| off | 83.6% | on (23), up (21) |
| stop | 93.4% | unknown |
| go | 82.1% | no (35), down (12) |

The confusions are the expected ones: no/go/down share a vowel, on/off/up differ by a short
consonant. For scale, published small-footprint models reach 90-95% on this test set with
20-500k parameters; this one has 5.8k weights and 347k MACs a window, sized to fit the MNIST
build's 8 KB activation buffers and 8 KB of weights without changing the accelerator.

How it was trained (`ml/`, `make -C kws data train`): every training clip three times with fresh
augmentation (time shift +-100 ms, the dataset's own background-noise recordings at up to 10%,
gain -20..+6 dB, a white noise floor at -80..-60 dBFS), unknown words and silence each 10% of
the set; 30 epochs of AdamW with one-cycle learning rate, label smoothing 0.05 and SpecAugment
masks; batch norm folded into the convolutions; per-tensor int8 weights and int32 biases,
activation ranges calibrated on the integer pipeline itself (like `ml/quantize.py`).

## Listening to a stream

On the board the words don't come as neat 1 s clips: the firmware runs a window every 2 feature
rows (42 ms) and has to decide when a word happened. `ml/kws_stream.py` builds a continuous
stream like that from the dataset's validation or test speakers (50% keywords, 30% other words,
20% pauses, 0.4-1.2 s apart, over background noise that changes every 10 s), runs the bit-exact
features over the whole stream, the integer network on every window, and `fw/kws.c`'s detector
exactly. A word counts as found if the same word is detected between its start and 0.7 s after
its end; any other detection is a false alarm (a wrong word if it lands on a keyword).

The detector sums the scores of the last N_AVG windows and fires when a word leads the
runner-up by DET_MARGIN, then holds for 40 rows (0.84 s). On the 20-minute validation stream
(414 keywords):

| N_AVG | DET_MARGIN | words found | wrong word | false alarms / hour |
|---|---|---|---|---|
| 1 | 4000 | 71.7% | 5 | 15 |
| 2 | 6000 | 78.5% | 9 | 60 |
| **2** | **7000** | **72.5%** | **6** | **21** |
| 2 | 8000 | 66.4% | 3 | 12 |
| 2 | 10000 | 53.1% | 0 | 6 |
| 3 | 12000 | 64.0% | 2 | 12 |

The chosen setting (most words found at no more than 30 false alarms an hour) is in
`ml/detector.json` and `fw/kws_params.h`. On a separate 30-minute **test** stream (testing-list
speakers, 569 keywords) it found **66.6%** of the words, said a wrong word 5 times and raised
**44 false alarms an hour**, mostly other words that sound like keywords.

The gap between 88% on clips and 67% in a stream is the usual one: in a clip the word is
centred and the class is known to be one of twelve; in a stream the detector must also decide
*when*, and every other word and noise burst is a chance for a false alarm. In 97% of the validation
stream's keywords at least one window during the word had the right top class; the margin
threshold that keeps false alarms down is what loses the rest. Ways to close it, not done here:
train on stream-like windows (words off centre, half words, words next to other words), a
second "wake" stage, or a bigger network in the detector build's 64 KB buffers.

## Bit exactness (what the simulations prove)

| check | where | result |
|---|---|---|
| vectorized feature model = scalar model from spectro's own functions | `dv/test_kws.py` | equal |
| RTL engine = model, every feature byte, 2 s of speech-like audio x 2 | `dv/test_kws.py` | equal |
| kws_io from the mic pin = model of the samples it took; RAM, registers | `dv/test_kws.py` | equal |
| SoC (core + accelerator + firmware) = integer model, 64 ROM windows | `dv/test_kws_soc.py::test_rom` | 768 of 768 scores equal, 58/64 right |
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
| latency | a word is reported 2 windows (~84 ms) after the window that sees it well |
| Vivado resources and timing | **not built yet** (estimate: the MNIST build's 12.3k LUT / 48 BRAM / 43 DSP plus spectro's FFT RAM, window and twiddle ROMs, 2-channel front end and a 4 KB feature RAM: about +6 BRAM36 and +8 DSP48) |

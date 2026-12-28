# Training the denoiser

Everything here runs on a CPU (4 cores, no GPU): about 10 min to build the sets, 1.5 h to train,
5 min to score.

| step | command | output |
|---|---|---|
| 1. get the data | see below | two folders |
| 2. build the sets | `make prep DATA=~/dn-work SC=<speech_commands> ESC=<ESC-50-master>` | `~/dn-work/*.npy`, `meta.json` |
| 3. train | `make train DATA=~/dn-work` | `~/dn-work/dn_float.pt` (best validation loss) |
| 4. quantize | `make quant DATA=~/dn-work` | `mem/dn_params.npz`, then `rtl/dn_cfg.svh` and `mem/*.hex` |
| 5. score | `make eval DATA=~/dn-work` | `docs/eval.json`, `docs/eval.md` |
| 6. listen | `make wavs DATA=~/dn-work` | `docs/wav/` (not committed) |

Python: `pip install torch numpy scipy soundfile pesq pystoi` (plain `pip install torch` works
here; download.pytorch.org is blocked in the cloud container).

## Data and licenses

Only data whose license allows this use. Nothing from the datasets is committed except the trained
weights (`mem/dn_params.npz`, `mem/dn_w.hex`, `mem/dn_b.hex`).

| | what | license | where |
|---|---|---|---|
| speech | Google Speech Commands v0.02: 105,829 one-second words, 2,618 speakers, 16 kHz | CC BY 4.0 (Warden 2018) | `https://storage.googleapis.com/download.tensorflow.org/data/speech_commands_v0.02.tar.gz` |
| noise | ESC-50: 2,000 five-second environmental clips, 50 classes, 44.1 kHz | CC BY-NC 3.0 (Piczak 2015; per-clip attributions in its LICENSE file) | `https://github.com/karolpiczak/ESC-50` |
| noise | Speech Commands `_background_noise_`: white, pink, dishes, exercise bike, miaowing, running tap | CC BY 4.0 | in the Speech Commands archive |

ESC-50 is non-commercial: fine for this learning project; a product would need other noise
recordings (for example ESC-50's CC BY ESC-10 subset, or MUSAN / DEMAND, which the cloud
container couldn't download: openslr.org and zenodo.org are not on its allowed hosts).

Continuous-speech corpora (LibriSpeech, VCTK, DNS Challenge) would be better speech: Speech
Commands is single words, which `dn_prep.py` strings together with pauses into ~4 s "sentences".
They were not reachable from the container (same reason).

## Splits: nothing in the test set was heard in training

- Speakers: the official `validation_list.txt` / `testing_list.txt` (a hash of the speaker id),
  so validation and test speakers never appear in training: 1,734 / 219 / 213 speakers kept.
- Clean speech only: a clip is kept if its loud part is >= 30 dB above its quiet part and it
  isn't clipped (82,541 of 105,829). At most 8 sentences per speaker.
- Noises: ESC-50 folds 1-3 train, 4 validation, 5 test, without the human vocal classes
  (crying baby, sneezing, breathing, coughing, laughing, snoring: a denoiser should keep a
  voice). The running-tap recording is test only; the other background recordings train.

## Training (dn_train.py)

Each 2.5 s example is made on the fly: speech at -42..-14 dBFS, noise at -5..20 dB SNR, 40% of
the time a steady noise under it (white, pink, brown, or mains hum at 50/60 Hz with harmonics),
always -80..-60 dBFS of mic hiss; 8% of examples have no noise, 5% no speech. The loss is on the
output, not the mask: compressed magnitude |gX|^0.3 vs |S|^0.3 plus 0.3 x the same with phase
(the network can't change phase, so this term mostly says "don't keep noise that is out of phase
with the speech"). AdamW, one-cycle learning rate 2e-3, batch 32, 10,000 steps.

## Quantization (dn_quant.py)

Post-training, no retraining: weights to int8 with one power-of-two scale per layer (the GRU's
input and hidden weights share one so they add in one accumulator), biases to int32 at the
accumulator's scale. Activations are Q14, pre-activations Q10 clamped to 18 bits, tanh and
sigmoid are 4096-entry tables. `make eval` scores the float network and the integer chain side
by side.

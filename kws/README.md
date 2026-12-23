# Keyword spotter

Say "yes", "no", "up", "down", "left", "right", "on", "off", "stop" or "go" to the Nexys A7 and
its LED for that word lights. The board's own PDM microphone is the only input. The RTL turns
the sound into 24 log band energies every 21 ms. The RV32IM core feeds the newest second of
them to a small int8 CNN on the MNIST build's 8x8 accelerator, which is not changed at all.

![What the feature front end made of a "yes" and a "stop" in the SoC simulation, heard through
the mic pin](docs/img/features.png)

Those two pictures are the feature rows the simulated SoC computed from a real "yes" and a real
"stop" from the Speech Commands test set, played as PDM bits into the mic pin. Time runs left to
right, 150 Hz is at the bottom and 7.6 kHz at the top. The firmware detected both words.

```
 M_DATA ─ pdm_rx ─ cic ─ fir_dc ─ kws_engine ──────────────────────────── feature RAM ─ (bus)
 3.125 MHz        48.8 kHz        ring ─ Hann ─ FFT ─ |X|² ─ Σ4 ─ 24 bands ─ log     64 x 24 bytes
                  (beamformer/)          (spectro/ sp_fft)                           one row / 21 ms
                                                                                         │
 fw/kws.c: newest 48 rows (1 s) ─ minus their mean ─ conv1 ─ pool ─ conv2 ─ pool ─ conv3 ─ pool ─ fc
           (int8 [48][24])                         (accelerator; pooling on the CPU)       12 scores
           ─ sum the last 3 windows ─ the word leads by DET_MARGIN? ─ LED, 7-seg, UART "yes\n"
```

## Status

| | |
|---|---|
| Feature model (bit exact) | done: `model/kwsmodel.py` (window, FFT and log are `spectro/model/spmodel.py`'s) |
| RTL | done: `rtl/kws_engine.sv`, `rtl/kws_io.sv` (slot 8 of the KWS build), `board/nexys_a7_kws_top.sv` |
| Network | done: 4 layers, 5.8k int8 weights, trained on Google Speech Commands v0.02 through the bit-exact feature model |
| Accuracy (dataset, not the board) | **86.5%** int8 on the official 12-class test set (float 86.8%); in a continuous 2-hour test stream 66% of words found, with 14.5 false alarms and 11.5 wrong words an hour. See [EVAL.md](EVAL.md) |
| Simulation | front end 7 tests bit exact (`make test`, ~1 min); whole SoC: 64 ROM test windows score for score against the integer model, and a real "yes" and "stop" through the mic pin detected with every window bit exact (`make soc`, ~10 min) |
| Coverage, proof | `make cov`: 100% line, branch and toggle on the front end with waivers ([dv/coverage_waivers.txt](dv/coverage_waivers.txt), each justified); `formal/bus/fabric.sby` `prove_kws`: every bus request to the KWS build is acked next cycle (feature engine stubbed) |
| Vivado 100 MHz | **not run yet**: timing and resource use are unconfirmed |
| Hardware | **not tried yet**: the real microphone's level, which half of its clock it answers in (SW0 swaps it), and accuracy on real voices in a real room are unconfirmed |

## Quick start

```sh
pip install numpy scipy pillow pytest pyserial   # and Verilator 5.x, riscv64-unknown-elf-gcc
make -C kws test        # the feature front end against the model
make kws-sim            # (top level) the whole SoC: ROM windows, then two clips through the mic pin
make run PROG=kws       # just the ROM windows (~10 s)
```

Build and program (Vivado 2023.2, from the repository root):

```sh
vivado -mode batch -source scripts/build.tcl -tclargs -top nexys_a7_kws_top -prog kws -mem mem/kws
# program build/kws/nexys_a7_kws.bit, then
python host/kws_listen.py --port COM6
```

Leave every switch down and speak clearly, close to the board.

## Controls

| | |
|---|---|
| LED9..0 | the word just detected, held about a second: yes, no, up, down, left, right, on, off, stop, go |
| LED15..12 | mic level (bit length of the loudest sample in the last 5 ms, divided by 4): it should move when you talk. If it stays dark, try SW0 |
| 7-segment | digit 7: the last word's number (0 = yes .. 9 = go); digits 3..0: words detected so far |
| SW0 | listen in the other half of the mic clock (kws_io CTRL.CH0). Digilent's manual says the default half is right; this is the fix if it isn't |
| SW1 | also send every window's 12 scores over the UART (`kws_listen.py --scores` prints them) |
| UART | each detected word as a line of text, 1 Mbaud |

## Files

| | |
|---|---|
| `model/kwsmodel.py` | the feature front end, bit exact; the band table; the firmware's input step (`net_input`) |
| `model/gen.py` | writes `rtl/kws_cfg.svh` and `mem/kws_mel.hex` from the model |
| `rtl/kws_engine.sv` | samples in, feature bytes out: ring, window, FFT (`spectro/rtl/sp_fft.sv`), power, 4-frame sums, 24 bands, log |
| `rtl/kws_io.sv` | the Wishbone slave: mic front end (2 channels), engine, 64-row feature RAM, registers |
| `ml/kws_prep.py` | Speech Commands → board-rate audio → bit-exact features, with augmentation |
| `ml/kws_netdef.py` | the network's shapes and memory layout (fits the MNIST build's buffers) |
| `ml/kws_train.py`, `kws_quant.py` | training (batch norm, SpecAugment), folding and int8 quantization |
| `ml/kws_intmodel.py` | the integer network, what the SoC computes |
| `ml/kws_stream.py` | the detector on a continuous stream: tuning and the stream score |
| `ml/kws_export.py` | `mem/kws/`, `fw/kws_params.h`, `fw/kws_golden.h`, `golden/` |
| `dv/test_kws.py` | RTL tests of the front end (engine and kws_io from the mic pin) |
| `dv/test_kws_soc.py` | the whole SoC: ROM windows, and clips through the mic pin |
| `golden/` | the quantized network, the ROM windows' golden scores, two test clips |
| `../fw/kws.c` | the firmware |
| `../host/kws_listen.py` | prints the words the board hears |

kws_io's registers are listed at the top of `rtl/kws_io.sv`; how everything works is in
[docs/learn/29-keyword-spotting.md](../docs/learn/29-keyword-spotting.md).

## Retraining

```sh
# the two archives from storage.googleapis.com/download.tensorflow.org/data/:
#   speech_commands_v0.02.tar.gz (2.4 GB), speech_commands_test_set_v0.02.tar.gz
make -C kws data DATA=/path/speech_commands_v0.02 TEST=/path/speech_commands_test_set_v0.02
make -C kws train DATA=/path/speech_commands_v0.02
make fw && make kws-sim
```

`data` takes about 15 minutes on 4 cores, `train` about 20 (CPU only). Changing anything in
`model/kwsmodel.py` means `make -C kws gen` and retraining, since the network learned on its
exact numbers.

The Speech Commands dataset is by Pete Warden, Google, released under CC BY 4.0; the two clips in
`golden/clips/` come from its test set.

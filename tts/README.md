# tts: a talking keyboard (text to speech in RTL, no CPU)

Type on a USB keyboard plugged into the Nexys A7 (or send text over the USB-UART) and the board reads
it aloud on the audio jack, with the text, its phonemes and the pitch and formant tracks on VGA.
Guide: [docs/learn/94-talking-keyboard.md](../docs/learn/94-talking-keyboard.md). Measurements:
[results.md](results.md).

| folder | what |
|---|---|
| `model/` | the bit-exact Python model: `lts.py` (alignment + decision tree), `tables.py` (dictionary, ROM layouts), `phonemes.py` (segment table), `tts_model.py` (front end, frame engine, synthesizer, x3), `ui.py` (keyboard, editor, screen), `gen.py` (ROM images + `rtl/tt_cfg.svh`), `evaluate.py`, `asr.py`, `fetch_data.sh` |
| `rtl/` | `tt_front` (words -> phonemes), `tt_prosody` (frames), `tt_coef` + `tt_dsp` + `tt_up` in `tt_synth` (audio), `tt_kbd`, `tt_uart_rx`, `tt_edit`, `tt_con`, `tt_vga`, `tt_core` |
| `board/`, `constraints/`, `scripts/` | the Nexys A7 top and pins, Vivado `build.tcl` (not run yet), `est.sh` (open-source estimate) |
| `dv/` | Verilator tests against the model, down to the board's pins |
| `host/tt_say.py` | send text from a PC, or render it with the model to a WAV |
| `mem/` | generated ROM images |

Switches: SW0 word mode (each word spoken as it ends), SW1 spell mode, SW3..2 speed (normal,
slower, slowest, faster), SW5..4 pitch (125, 100, 160, 200 Hz). LEDs: 0 speaking, 1 key, 2 UART
byte, 3 a sample saturated, 4 a key lost, 15..8 the phrase ring's fill. Esc stops speaking.

```
make -C tts data        # CMUdict, the Gutenberg books, the Whisper model (into tts/data/, not in git)
make -C tts gen-check   # ROM images current
make -C tts test        # RTL vs model
make -C tts board       # the whole board from its pins
make -C formal tt_edit  # the line editor's proof
make -C tts eval        # results.md (needs espeak-ng, pip sherpa-onnx)
make -C tts demo        # demo.wav from the model
```

Data and licences: CMUdict (BSD-style, `LICENSE-cmudict`), the NLTK Gutenberg selection (public
domain texts), the 8x8 font from fm/ (public domain). The Whisper tiny.en model (MIT) and eSpeak NG
(GPLv3) are only used to measure, never shipped or linked.

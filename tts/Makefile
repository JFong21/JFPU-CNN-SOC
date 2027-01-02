# Text to speech in RTL, no CPU: the talking keyboard. Type on a USB keyboard (the Nexys A7's USB host
# port, PS/2 emulation) or send text over the USB-UART; the board speaks it on the audio jack and shows
# the text, its phonemes and the pitch and formant tracks on VGA. English: a 2048-word exceptions
# dictionary and a letter-to-sound tree learned from CMUdict, numbers, spelling; a formant synthesizer.
# Guide: docs/learn/94-talking-keyboard.md. Results: results.md.
#
#   make data         fetch CMUdict and the Gutenberg books (and --asr: the Whisper model) into data/
#   make gen          rewrite rtl/tt_cfg.svh and mem/*.hex from model/gen.py (gen-check: compare; the
#                     letter-to-sound tree is trained once and cached in data/cache, ~10 min)
#   make test         the RTL vs the model: synthesizer sample for sample, frame engine frame for frame,
#                     front end token for token (~10 min)
#   make board        the whole board top from its pins: UART + PS/2 keys in, the audio pin and a VGA
#                     frame out, against the models (~10 min)
#   make formal       the line editor (formal/tt_edit): k-induction + covers
#   make eval         pronunciation vs CMUdict (held out) and intelligibility (Whisper) vs eSpeak NG
#                     -> results.md (~6 min; needs espeak-ng and pip sherpa-onnx)
#   make demo         the model speaking a few sentences -> demo.wav (demo-textbook.wav: the first voice)
#   make tune         tune the voice by listening (model/tune.py -> model/voice_tuned.json, ~2.5 h a
#                     sweep; then make gen)
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
RTL = $(addprefix rtl/,$(shell cat rtl/tt.f))

.PHONY: data gen gen-check test board formal eval demo tune lint est
data:
	bash model/fetch_data.sh --asr

gen:
	cd model && $(PY) gen.py

gen-check:
	cd model && $(PY) gen.py --check

test:
	cd dv && $(PY) -m pytest -q test_synth.py test_prosody.py test_front.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal tt_edit

eval:
	cd model && $(PY) evaluate.py

DEMO = "Hello. I am a talking keyboard, made of logic gates, with no processor \
	at all. Type a sentence, and I will read it aloud. I know two thousand forty eight words by heart, and I \
	guess the rest from their spelling. Can you understand me?"
demo:
	$(PY) host/tt_say.py --model --wav demo.wav $(DEMO)
	$(PY) host/tt_say.py --model --textbook --wav demo-textbook.wav $(DEMO)

tune:
	cd model && $(PY) tune.py

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-WIDTHEXPAND \
	    -Wno-UNUSEDSIGNAL -Wno-SYMRSVDWORD -Irtl -I../synth/rtl ../synth/rtl/sy_pkg.sv $(RTL) \
	    ../synth/rtl/sy_ps2.sv ../synth/rtl/sy_out.sv board/nexys_a7_tts_top.sv --top-module nexys_a7_tts_top \
	    2>&1 | grep '%' || true

est:
	cd .. && bash tts/scripts/est.sh

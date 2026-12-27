# Polyphonic music synthesizer: a USB keyboard on the Nexys A7's USB host port in, the audio
# jack out, a spectrogram of the sound on VGA.
#
#   make gen        regenerate rtl/sy_cfg.svh and mem/*.hex from model/symodel.py
#   make test       model tests + RTL tests, bit exact against the model (Verilator, ~3 min)
#   make lint       Verilator lint of the board top
#   make quality    sound-quality numbers -> docs/quality.md, docs/img/*.png (~10 s)
#   make render     a demo tune through the whole board top -> dv/build/render/demo.wav (~15 min)
#   make est        open-source size/timing estimate (study/timing tools) -> ../build/timing/synth
#   make bit        Vivado bitstream (needs Vivado 2023.2 on PATH)
PY ?= python3
SRCS = $(shell cat rtl/sy.f)

.PHONY: gen test lint quality render est bit
gen:
	cd model && $(PY) gen.py

test:
	$(PY) -m pytest -q dv/test_synth.py

lint:
	verilator --lint-only -Wall -Wno-PINCONNECTEMPTY -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL \
	    -Irtl -I../spectro/rtl $(SRCS) board/nexys_a7_synth_top.sv \
	    --top-module nexys_a7_synth_top

quality:
	cd model && $(PY) quality.py

render:
	$(PY) dv/render.py

est:
	bash scripts/est.sh

bit:
	vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl

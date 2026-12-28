# Noise-removing microphone: the Nexys A7's PDM mic in, a small neural network takes the
# background noise out, the cleaned voice goes out of the audio jack 12 ms later.
#
#   make gen        regenerate rtl/dn_cfg.svh and mem/*.hex from model/dnmodel.py + mem/dn_params.npz
#   make test       model tests + RTL tests, bit exact against the model (Verilator, ~1 min)
#   make lint       Verilator lint of the board top
#   make est        open-source size/timing estimate (study/timing tools) -> ../build/timing/denoise
#   make bit        Vivado bitstream (needs Vivado 2023.2 on PATH)
# Training and scoring (need the datasets, see ml/README.md):
#   make prep DATA=dir SC=speech_commands ESC=ESC-50-master    build the speech/noise sets (~10 min)
#   make train DATA=dir                                        train the float network (~1.5 h, 4 CPUs)
#   make quant                                                 float -> mem/dn_params.npz, then gen
#   make eval DATA=dir                                         scores -> docs/eval.json, docs/eval.md
#   make wavs DATA=dir                                         before/after samples -> docs/wav/
PY ?= python3
DATA ?= $(HOME)/dn-work
CKPT ?= $(DATA)/dn_float.pt

.PHONY: gen test lint est bit prep train quant eval wavs
gen:
	cd model && $(PY) gen.py

test:
	$(PY) -m pytest -q -rs dv/test_dn.py

lint:
	verilator --lint-only -Wall -Wno-PINCONNECTEMPTY -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-SYNCASYNCNET \
	    +define+BF_NMIC_OVERRIDE=2 -Irtl -I../beamformer/rtl -I../synth/rtl $$(cat rtl/dn.f) \
	    board/nexys_a7_dn_top.sv --top-module nexys_a7_dn_top

est:
	bash scripts/est.sh

bit:
	vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl

prep:
	$(PY) ml/dn_prep.py --sc $(SC) --esc $(ESC) --out $(DATA)

train:
	$(PY) ml/dn_train.py --data $(DATA) --out $(CKPT) --steps 10000

quant:
	$(PY) ml/dn_quant.py --ckpt $(CKPT)
	cd model && $(PY) gen.py

eval:
	$(PY) ml/dn_eval.py --data $(DATA) --ckpt $(CKPT) --params mem/dn_params.npz --json docs/eval.json --md docs/eval.md

wavs:
	$(PY) ml/dn_wavs.py --data $(DATA) --out docs/wav --png docs/img/spectrograms.png

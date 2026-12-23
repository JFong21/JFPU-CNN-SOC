# Acoustic data modem: the Nexys A7's audio jack out, its PDM mic in.
#
#   make gen        regenerate rtl/am_cfg.svh and mem/*.hex from model/ammodel.py
#   make test       model tests + RTL tests, bit exact against the model (Verilator, ~10 min)
#   make lint       Verilator lint of the board top
#   make mer        message error rate in simulated rooms -> docs/mer.md, docs/img/mer.png
#   make est        open-source size/timing estimate (study/timing tools) -> ../build/timing/modem
#   make bit        Vivado bitstream (needs Vivado 2023.2 on PATH)
PY ?= python3

.PHONY: gen test lint mer est bit
gen:
	cd model && $(PY) gen.py

test:
	$(PY) -m pytest -q dv/test_modem.py

lint:
	verilator --lint-only -Wall -Wno-PINCONNECTEMPTY -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL \
	    +define+BF_NMIC_OVERRIDE=2 -Irtl -I../beamformer/rtl -I../spectro/rtl $$(cat rtl/am.f) \
	    board/nexys_a7_modem_top.sv --top-module nexys_a7_modem_top

mer:
	cd model && $(PY) mer.py

est:
	bash scripts/est.sh

bit:
	vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl

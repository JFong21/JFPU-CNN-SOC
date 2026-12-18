# Microphone-array beamformer.
#
#   make gen        regenerate rtl/bf_cfg.svh and mem/*.hex from model/bfmodel.py
#   make test       whole-chain RTL tests, bit-exact against the Python model (Verilator)
#   make lint       Verilator lint of the core and the board top
#   make eval       float vs fixed-point accuracy, direction error sweep, plots for the docs
#   make listen     receive the board's UDP packets (host/bf_listen.py)
#   make bit        Vivado bitstream (needs Vivado 2023.2 on PATH)
PY ?= python3

.PHONY: gen test lint eval listen bit
gen:
	cd model && $(PY) gen.py

test:
	$(PY) -m pytest -q dv/test_bf.py dv/test_model.py host/test_bf_listen.py

lint:
	verilator --lint-only -Wall -Wno-PINCONNECTEMPTY -Wno-UNUSEDPARAM -Irtl $$(cat rtl/bf.f) --top-module bf_core
	verilator --lint-only -Wno-fatal -Wno-lint -Wno-style -Irtl $$(cat rtl/bf.f) dv/tb/xilinx_stubs.sv \
	    board/nexys_a7_bf_top.sv --top-module nexys_a7_bf_top

eval:
	cd model && $(PY) evaluate.py

listen:
	$(PY) host/bf_listen.py

bit:
	vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl

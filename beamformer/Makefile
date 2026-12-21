# Microphone-array beamformer.
#
#   make gen        regenerate rtl/bf_cfg.svh and mem/*.hex from model/bfmodel.py
#   make test       whole-chain RTL tests, bit-exact against the Python model (Verilator)
#   make cov        the same with Verilator line/branch/toggle coverage, then both reports
#                   (code coverage against dv/coverage_waivers.txt, functional: dv/fcov.py)
#   make lint       Verilator lint of the core and the board top
#   make eval       float vs fixed-point accuracy, direction error sweep, plots for the docs
#   make listen     receive the board's UDP packets (host/bf_listen.py)
#   make bit        Vivado bitstream (needs Vivado 2023.2 on PATH)
PY ?= python3

.PHONY: gen test cov cov-report lint eval listen bit
gen:
	cd model && $(PY) gen.py

test:
	$(PY) -m pytest -q dv/test_bf.py dv/test_model.py host/test_bf_listen.py

cov:
	rm -rf dv/build/cov dv/build/fcov
	BF_VCOV=1 $(PY) -m pytest -q dv/test_bf.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py --waivers dv/coverage_waivers.txt \
		--json dv/build/cov/code_coverage.json --holes dv/build/cov/*.dat
	$(PY) ../dv/scripts/func_report.py --model dv/fcov.py --json dv/build/cov/func_coverage.json \
		--holes dv/build/fcov/*.json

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

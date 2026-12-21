# Voice detector for the search-and-rescue drone (the voice/ part of rtl/sar_io.sv).
#
#   make gen        regenerate rtl/vd_pkg.sv (delays, decimator taps) from model/vdmodel.py
#   make test       RTL tests, bit-exact against the Python model (Verilator, ~3 min)
#   make eval       detection range / direction / false alarms on simulated drone scenes
#                   (writes EVAL.md, ~10 min on 4 cores; eval-quick for a smaller run)
#   make lint       Verilator lint of vd_core (SYNCASYNCNET: rst_n also gates the sim-only overrun checks)
PY ?= python3

.PHONY: gen test eval eval-quick lint
gen:
	cd model && $(PY) gen.py

test:
	$(PY) -m pytest -q dv/test_vd.py

eval:
	$(PY) model/evaluate.py --out EVAL.md

eval-quick:
	$(PY) model/evaluate.py --quick

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-SYNCASYNCNET rtl/vd_pkg.sv rtl/vd_core.sv --top-module vd_core

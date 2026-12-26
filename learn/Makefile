# On-device learning: the odl engine, its integer reference and the CPU-only trainer (guide 50).
#
#   make test       engine block tests against learn/model/odl_ref.py, and fw/odl_sw.h compiled
#                   for the PC (sanitizers) against the same reference
#   make lint       Verilator -Wall lint of the engine
#   make eval       the accuracy study over QMNIST's writers (needs ml/get_data.sh first; --quick)
# The full-chip test is `make learn-test` in the repository root; the proof is `make -C formal odl`.
PY ?= python3

.PHONY: test lint eval
test:
	$(PY) -m pytest -q dv/test_odl.py dv/test_odl_c.py

lint:
	verilator --lint-only -Wall -Wno-UNUSEDSIGNAL rtl/odl.sv --top-module odl

eval:
	$(PY) ml/eval_writers.py --quick

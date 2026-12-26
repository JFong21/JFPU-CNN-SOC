# Tiny language model: the matrix-vector engine (mve) and its model/reference tools (guide 46).
#
#   make test       engine block tests against the Python model
#   make lint       Verilator -Wall lint of the engine
#   make gen N=200  the Python integer model writes N characters
#   make eval       float vs int8 weights vs the SoC's integer arithmetic, bits per character
# The full-chip test is `make llm-test` in the repository root; training is in llm/ml/ (guide 46).
PY ?= python3
N ?= 200

.PHONY: test lint gen eval
test:
	$(PY) -m pytest -q dv/test_mve.py

lint:
	verilator --lint-only -Wall -Wno-UNUSEDSIGNAL rtl/mve.sv --top-module mve

gen:
	$(PY) model/llmint.py gen $(N)

eval:
	$(PY) model/llmint.py eval

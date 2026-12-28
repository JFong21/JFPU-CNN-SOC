# On-chip logic analyzer (docs/learn/60-logic-analyzer.md).
#
#   make test    block tests (three clock pairings, random captures vs la_ref.py, UART sharing)
#                and the console board top with LA=1 (Verilator, ~7 min)
#   make lint    Verilator lint of la.sv
#   make est     open-source size/logic depth of la alone (W=64, 4096 entries; study/timing tools)
PY ?= python3
.PHONY: test lint est
test:
	$(PY) -m pytest -q dv/test_la.py

lint:
	verilator --lint-only -Wall $(addprefix rtl/,$(shell cat rtl/la.f)) --top-module la

est:
	bash scripts/est.sh

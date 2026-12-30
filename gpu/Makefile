# Programmable SIMT GPU: shader programs (gpc.py's language or assembly) run once per pixel on
# 16-lane warps with a hardware divergence stack, drawing 320 x 240 on VGA. Guide: docs/learn/74.
#
#   make model      the model, assembler and compiler on their own: every instruction vs Python,
#                   150 random programs warp model == per-thread model, compiler programs (~5 s)
#   make test       gp_core in Verilator == model (pictures, clocks, counts): every instruction,
#                   60 random divergent programs, odd sizes, stack overflow, stop mid-frame,
#                   constant writes, the demo's 7 effects at 320 wide (~1 min)
#   make board      the whole board top on its pins: demo at power-up, UART program load,
#                   status, live uniforms, halt/go, switches, buttons, 7-segment, LEDs, cut
#                   commands, 50 MHz build; VGA pictures off the pins == model (~2.5 min)
#   make formal     the divergence stack proofs (formal/gp_simt, needs formal/setup.sh; ~30 s)
#   make cov        core + board tests with Verilator line/toggle coverage, then the report
#   make lint       Verilator -Wall lint of the board top
#   make est        open-source size/timing estimate (needs study/timing/setup.sh tools)
#   make mem        recompile shaders/demo.gsl into mem/ (the board's power-up program)
#   make pictures   build/effect_<n>.png: the demo's effects from the model
PY ?= python3

.PHONY: model test board formal cov cov-report lint est mem pictures
model:
	cd dv && $(PY) -m pytest -q test_model.py

test:
	cd dv && $(PY) -m pytest -q test_core.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) -C ../formal gp_simt

cov:
	rm -rf build/cov
	cd dv && GP_VCOV=1 $(PY) -m pytest -q test_core.py test_board.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL \
	    -Irtl $$(sed 's#^#rtl/#' rtl/board.f) board/nexys_a7_gp_top.sv --top-module nexys_a7_gp_top 2>&1 | grep '%' || true

est:
	cd .. && bash gpu/scripts/est.sh

mem:
	cd model && $(PY) gpc.py ../shaders/demo.gsl -o ../mem/demo

pictures:
	cd model && $(PY) gp_pictures.py ../build

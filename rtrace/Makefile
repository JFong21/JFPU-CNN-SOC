# Real-time ray tracer: spheres, a checkered mirror floor, sun shadows and reflections traced in
# RTL (no CPU) at 320 x 240, 60 frames/s at 100 MHz, on VGA, flown with a USB keyboard.
#
#   make model        the reference model's own tests: exact square root, unit primary rays,
#                     fixed point vs a floating-point ray tracer, number ranges on 300 random
#                     scenes, camera rules (~10 s)
#   make units        the square root and divider blocks against Python on 40,000 inputs (~5 s)
#   make test         ray tracer core vs the model pixel for pixel: the board's scene at full
#                     size, 320 random scenes, edge cases, camera keys and animation (~1 min)
#   make board        the whole board top on its pins: keyboard flight, switches, buttons,
#                     7-segment display, VGA pictures off the pins == model, 75 MHz build (~6 min)
#   make picture      model_default.png / float_default.png in build/ and the frame rate
#   make cov          core + board tests with Verilator line/toggle coverage, then the report
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
#   make tables       regenerate rtl/rt_tables.svh from model/rt_model.py
PY ?= python3

.PHONY: model units test board picture cov cov-report lint est tables
model:
	cd dv && $(PY) -m pytest -q test_model.py

units:
	cd dv && $(PY) -m pytest -q test_units.py

test:
	cd dv && $(PY) -m pytest -q test_core.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

picture:
	cd model && $(PY) rt_model.py

cov:
	rm -rf build/cov
	cd dv && RT_VCOV=1 $(PY) -m pytest -q test_core.py test_board.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-UNUSEDSIGNAL -Irtl $$(sed 's#^#rtl/#' rtl/board.f) board/nexys_a7_rt_top.sv \
	    --top-module nexys_a7_rt_top 2>&1 | grep '%' || true

est:
	cd .. && bash rtrace/scripts/est.sh

tables:
	cd model && $(PY) rt_tables.py

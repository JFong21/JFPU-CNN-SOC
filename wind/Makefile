# Hardware wind tunnel: a lattice Boltzmann (D2Q9) fluid solver in RTL (no CPU) on a 256 x 64 grid,
# ~6,100 time steps a second at 100 MHz; draw obstacles with a USB keyboard, watch speed and
# vorticity live on VGA.
#
#   make model        the reference model's own checks: exact conservation, equilibrium, number
#                     ranges, integer vs floating point, Poiseuille channel flow, the board's
#                     cylinder shedding, every preset stable at its own wind/tau, tables (~2.5 min;
#                     make model-slow adds the Schafer-Turek benchmark and 10,000-step preset runs,
#                     ~8 min more)
#   make units        the delay lines (random clock enable) and the square root (all inputs) (~5 s)
#   make test         the solver vs the model bit for bit: random states and masks on 5 grids,
#                     edges and corners, settings changes, mask edits and restarts between steps,
#                     600 steps of the board's grid (~25 s)
#   make board        the whole board top on its pins: keyboard drawing and settings, presets,
#                     pause and single steps, switches, buttons, 7-segment, LEDs, VGA picture ==
#                     model; 75 and 50 MHz builds (~40 s)
#   make formal       the stage counters' lock and the painter/solver hold protocol (k-induction)
#   make picture      build/screen_<preset>.png from the model (make picture N=4000 P=2)
#   make cov          solver + board tests with Verilator line/toggle coverage, then the report
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
#   make tables       regenerate rtl/wt_tables.svh from model/wt_tables.py
PY ?= python3
N ?= 4000
P ?= 1

.PHONY: model model-slow units test board formal picture cov cov-report lint est tables
model:
	cd dv && $(PY) -m pytest -q test_model.py --deselect test_model.py::test_cylinder_shedding_schafer_turek --deselect test_model.py::test_presets_stable_long

model-slow:
	cd dv && $(PY) -m pytest -q test_model.py

units:
	cd dv && $(PY) -m pytest -q test_units.py

test:
	cd dv && $(PY) -m pytest -q test_core.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) -C ../formal wind

picture:
	cd model && $(PY) wt_screen.py $(N) $(P)

cov:
	rm -rf build/cov
	cd dv && WT_VCOV=1 $(PY) -m pytest -q test_core.py test_board.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-UNUSEDSIGNAL -Irtl $$(sed 's#^#rtl/#' rtl/board.f) board/nexys_a7_wt_top.sv \
	    --top-module nexys_a7_wt_top 2>&1 | grep '%' || true

est:
	cd .. && bash wind/scripts/est.sh

tables:
	cd model && $(PY) wt_tables.py

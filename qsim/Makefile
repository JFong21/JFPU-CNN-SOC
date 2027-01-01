# Hardware quantum computer simulator: a 16-qubit state-vector simulator in RTL with no CPU. The PC
# sends a circuit (OpenQASM 2.0 through host/qs_host.py) over Ethernet (netstack); 8 pair units apply
# each gate to all 65,536 amplitudes, 16 a clock (41 us a gate at 100 MHz); the board measures and
# takes shots; the VGA port shows the state, gate by gate (Nexys A7). Guide: docs/learn/88-quantum-simulator.md.
#
#   make model        the model vs float64 physics, measurement statistics, the bank layout,
#                     the OpenQASM reader (~30 s)
#   make gen          rewrite rtl/qs_tables.svh from model/qs_tables.py (make gen-check: compare only)
#   make engine       the state engine alone vs the model bit for bit (all qubit counts and targets,
#                     samples at every group edge, the display bytes) (~20 s)
#   make test         the controller + engine through the command port vs the model: programs with
#                     measurements, resets, conditions, shots, the sums (~30 s)
#   make board        the whole board top with a PC on its Ethernet pins and the VGA picture off its
#                     pins: Grover from OpenQASM, teleportation, busy answers, abort (~2 min)
#   make formal       the bank layout proof (formal/qs_agen)
#   make pictures     the model's VGA screens of the examples (build/*.png)
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model gen gen-check engine test board formal pictures lint est
model:
	cd dv && $(PY) -m pytest -q test_model.py

gen:
	cd model && $(PY) qs_tables.py

gen-check:
	cd model && $(PY) qs_tables.py --check

engine:
	cd dv && $(PY) -m pytest -q test_engine.py

test:
	cd dv && $(PY) -m pytest -q test_core.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal qs_agen

pictures:
	mkdir -p build
	$(PY) host/qs_pictures.py build

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED $(NET) -Irtl $$(sed 's#^#rtl/#' rtl/qs.f) rtl/qs_udp.sv \
	    ../gx/rtl/gx_seg.sv board/nexys_a7_qs_top.sv ../netstack/dv/xilinx_stubs.sv \
	    --top-module nexys_a7_qs_top 2>&1 | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash qsim/scripts/est.sh

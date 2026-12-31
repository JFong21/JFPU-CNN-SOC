# Hardware galaxy simulator: a gravitational N-body simulation in RTL with no CPU. The PC sends the
# starting stars over Ethernet (netstack); 32 force pipelines add up every star's pull on every other
# (all pairs, up to 8,192 stars, 3.2 billion pairs a second at 100 MHz); leapfrog steps move them;
# the VGA port shows them, turned, zoomed and panned with a USB keyboard (Nexys A7).
# Guide: docs/learn/87-galaxy-simulator.md.
#
#   make model        the model: forces vs double precision, table, ranges, the integrator's
#                     energy and momentum, the projection, the scenes (~1 min)
#   make gen          rewrite rtl/gx_tables.svh from model/gx_tables.py (make gen-check: compare only)
#   make test         the engine vs the model bit for bit: star counts around the pass sizes, 8,192 stars,
#                     saturation, settings, loads between steps, the render stream (~2 min)
#   make board        the whole board top with a PC on its Ethernet pins, keys on the keyboard pins
#                     and the VGA picture off its pins (~1 min; GX_P=32 for the board's 32 pipelines)
#   make formal       the network side's command and reply protocol (formal/gx_udp)
#   make demo         the model's movie of two colliding galaxies (build/collision.gif)
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model gen gen-check test board formal demo lint est
model:
	cd dv && $(PY) -m pytest -q test_model.py

gen:
	cd model && $(PY) gx_tables.py

gen-check:
	cd model && $(PY) gx_tables.py --check

test:
	cd dv && $(PY) -m pytest -q test_core.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal gx_udp

demo:
	mkdir -p build
	$(PY) host/gx_host.py model collision --n 2048 --steps 2400 --out build/collision.gif

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED $(NET) -Irtl $$(sed 's#^#rtl/#' rtl/gx.f) rtl/gx_udp.sv \
	    ../synth/rtl/sy_ps2.sv board/nexys_a7_gx_top.sv ../netstack/dv/xilinx_stubs.sv \
	    --top-module nexys_a7_gx_top 2>&1 | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash gx/scripts/est.sh

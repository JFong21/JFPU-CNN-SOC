# Hardware video stabilizer: the PC sends shaky video over Ethernet, the board finds the camera's
# motion from corner points (RANSAC against moving objects), smooths the camera path and shows
# the steadied frames on VGA, all in RTL with no CPU (Nexys A7).
#
#   make model        the model's pieces on known answers, and the whole model vs a floating-point
#                     OpenCV pipeline on shaky clips with a known camera path (~15 s)
#   make eval         print the stabilization table for every clip (jitter, motion error, ITF)
#   make test         the core RTL vs the model, bit for bit: whole clips, layouts and settings,
#                     dropped/shuffled/missing input, hard pictures, VGA pins; the camera
#                     input vs the model (~2.5 min)
#   make board        the whole board top with a PC on its Ethernet pins (~1 min)
#   make formal       k-induction proof of the frame buffer controller (formal/vs_bufctl/vs_bufctl.sby)
#   make cov          core + board tests with Verilator line/toggle coverage, then the report
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model eval test board formal cov cov-report lint est
model:
	cd dv && $(PY) -m pytest -q test_model.py

eval:
	cd model && $(PY) evaluate.py

test:
	cd dv && $(PY) -m pytest -q test_core.py test_cam.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal vs_bufctl

cov:
	cd dv && VS_VCOV=1 $(PY) -m pytest -q test_core.py test_cam.py test_board.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py dv/build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED $(NET) -Irtl $$(sed 's#^#rtl/#' rtl/stab.f) rtl/vs_udp.sv rtl/vs_cam.sv \
	    ../jpeg/rtl/jpeg_cam.sv ../jpeg/rtl/ov7670_init.sv board/nexys_a7_vs_top.sv ../netstack/dv/xilinx_stubs.sv --top-module nexys_a7_vs_top 2>&1 \
	    | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash stab/scripts/est.sh

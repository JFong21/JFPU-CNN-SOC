# Hardware stereo depth camera: the PC sends rectified left/right grey pairs over Ethernet, the
# board finds every pixel's disparity (census + semi-global matching, 64 disparities, left-right
# check, quarter pixel, median) and shows the depth map on VGA, all in RTL with no CPU (Nexys A7).
#
#   make model        the model's pieces against slow re-statements, widths, the screen (~5 s)
#   make eval         the accuracy table: Middlebury + KITTI 2015 vs OpenCV (needs data/fetch.sh)
#   make tune         the settings grids on the tuning sets (ours and OpenCV's)
#   make test         the core RTL vs the model, bit for bit: scenes, settings, every view on the
#                     VGA pins, lost/late rows, frames given up, newest wins, Middlebury crops (~6 min)
#   make board        the whole board top with a PC on its Ethernet pins (~10 min)
#   make formal       k-induction proof of the disparity buffer controller (formal/sd_bufctl)
#   make cov          core + board tests with Verilator line/toggle coverage, then the report
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model eval tune test board formal cov cov-report lint est
model:
	cd dv && $(PY) -m pytest -q test_model.py

eval:
	cd model && $(PY) evaluate.py

tune:
	cd model && $(PY) evaluate.py --tune

test:
	cd dv && $(PY) -m pytest -q test_core.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal sd_bufctl

cov:
	cd dv && SD_VCOV=1 $(PY) -m pytest -q test_core.py test_board.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py dv/build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED $(NET) -Irtl $$(sed 's#^#rtl/#' rtl/stereo.f) ../stab/rtl/vs_pkg.sv \
	    ../stab/rtl/vs_udp.sv board/nexys_a7_sd_top.sv ../netstack/dv/xilinx_stubs.sv --top-module nexys_a7_sd_top 2>&1 \
	    | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash stereo/scripts/est.sh

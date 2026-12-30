# Hardware MPEG-1 video player: the PC sends an MPEG-1 video stream over Ethernet, the board
# decodes it in RTL (no CPU) and plays it on VGA (Nexys A7).
#
#   make model        the model against ffmpeg (bit-exact), mjpegtools, libmpeg2 and a float
#                     IDCT (drift), IEEE 1180, random-syntax and damaged streams (~1 min)
#   make units        the IDCT's IEEE 1180 test and the display arithmetic (~10 s)
#   make test         the decoder core RTL vs ffmpeg's frames and the model: encoder settings,
#                     random syntax, damaged streams, stalls, slow display, VGA pins (~2.5 min)
#   make board        the whole board top with a PC on its Ethernet pins (~1.5 min)
#   make cov          core + board tests with Verilator line/toggle coverage, then the report
#                     (coverage data goes to dv/build/cov; clear it first for a fresh report)
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
#   make tables       regenerate rtl/mp_vlc.svh from model/mp_tables.py
PY ?= python3
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model units test board cov cov-report lint est tables
model:
	cd dv && $(PY) -m pytest -q test_model.py

units:
	cd dv && $(PY) -m pytest -q test_model.py -k "ieee1180 or display"

test:
	cd dv && $(PY) -m pytest -q test_core.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

cov:
	cd dv && MP_VCOV=1 $(PY) -m pytest -q test_core.py test_board.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py dv/build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED $(NET) -Irtl $$(sed 's#^#rtl/#' rtl/mpeg.f) board/nexys_a7_mpeg_top.sv \
	    ../netstack/dv/xilinx_stubs.sv --top-module nexys_a7_mpeg_top 2>&1 | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash mpeg/scripts/est.sh

tables:
	cd model && $(PY) gen.py

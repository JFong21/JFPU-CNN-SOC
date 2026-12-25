# JPEG video streamer: camera / test picture -> baseline JPEG in RTL -> RTP/JPEG over Ethernet.
#
#   make model      the Python model's self-test (libjpeg and ffmpeg decode its output, ~1 s)
#   make tables     regenerate rtl/jpeg_tables_pkg.sv from the model
#   make test       encoder block tests, byte exact against the model (~40 s)
#   make board      the whole board in simulation: PC on the RMII pins, camera, ffmpeg's RTP
#                   receiver playing the stream (~2 min)
#   make cov        both with Verilator line/branch/toggle coverage, then the report (~8 min):
#                   100% with the waivers in dv/coverage_waivers.txt
#   make picture    make board, then keep a frame of the camera and the test picture in docs/img
#   make lint       Verilator -Wall lint of the board top
#   make est        open-source synthesis estimate (study/timing/jpeg/run_jpeg.sh, guide 31 tools)
PY ?= python3
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model tables test board cov cov-report lint est picture
model:
	cd model && $(PY) jpeg_model.py

tables:
	cd model && $(PY) gen_tables.py

test:
	$(PY) -m pytest -q dv/test_jpeg.py

board:
	$(PY) -m pytest -q dv/test_board.py

cov:
	rm -rf dv/build/cov
	JPEG_VCOV=1 $(PY) -m pytest -q dv/test_jpeg.py dv/test_board.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py --waivers dv/coverage_waivers.txt dv/build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME $(NET) \
	    $$(sed 's#^#rtl/#' rtl/jpeg.f) board/nexys_a7_jpeg_top.sv ../netstack/dv/xilinx_stubs.sv \
	    --top-module nexys_a7_jpeg_top 2>&1 | grep -v xilinx_stubs | grep '%' || true

picture: board
	$(PY) dv/pictures.py

est:
	bash ../study/timing/jpeg/run_jpeg.sh

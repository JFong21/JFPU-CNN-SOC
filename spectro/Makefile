# Live sound spectrogram: the Nexys A7's PDM mic -> FFT -> scrolling spectrogram on VGA.
#
#   make gen        regenerate rtl/sp_cfg.svh and mem/*.hex from model/spmodel.py
#   make test       RTL tests, bit-exact against the model (Verilator, ~3 min)
#   make cov        the same with Verilator line/branch/toggle coverage, then the report
#                   (against dv/coverage_waivers.txt)
#   make lint       Verilator lint of the core and the board top
#   make picture    the VGA frames the tests grabbed off the pins -> docs/img/*.png
#   make bit        Vivado bitstream (needs Vivado 2023.2 on PATH)
PY ?= python3

.PHONY: gen test cov cov-report lint picture bit
gen:
	cd model && $(PY) gen.py

test:
	$(PY) -m pytest -q dv/test_model.py dv/test_spec.py

cov:
	rm -rf dv/build/cov
	SP_VCOV=1 $(PY) -m pytest -q dv/test_spec.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py --waivers dv/coverage_waivers.txt \
		--json dv/build/cov/code_coverage.json --holes dv/build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-PINCONNECTEMPTY -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL \
	    +define+BF_NMIC_OVERRIDE=2 -Irtl -I../beamformer/rtl $$(cat rtl/sp.f) \
	    board/nexys_a7_spec_top.sv --top-module nexys_a7_spec_top

picture:
	$(PY) dv/frame_png.py

bit:
	vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl

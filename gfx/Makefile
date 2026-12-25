# 3D graphics unit: triangle setup + tile rasterizer + DDR2 framebuffer + VGA scanout.
#
#   make gen        regenerate ../fw/gfx_mesh.h (the torus) from model/gen.py
#   make test       block tests + the board top off the VGA pins, pixel-exact against the model (~1 min)
#   make cov        block tests with Verilator line/branch/toggle coverage, then the report
#                   (against dv/coverage_waivers.txt, ~8 min)
#   make lint       Verilator -Wall lint of the unit
#   make picture    run the full-chip test (fw/gfx.c on the SoC) and keep a frame as docs/img/torus.png
# The full-chip test itself is `make gfx-test` in the repository root.
PY ?= python3

.PHONY: gen test cov cov-report lint picture
gen:
	cd model && $(PY) gen.py

test:
	$(PY) -m pytest -q dv/test_gfx.py

cov:
	rm -rf dv/build/cov
	GFX_VCOV=1 $(PY) -m pytest -q dv/test_gfx.py -k "not board"
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py --waivers dv/coverage_waivers.txt \
		--json dv/build/cov/code_coverage.json --holes dv/build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-PINCONNECTEMPTY -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL \
	    $$(cat rtl/gfx.f) --top-module gfx_unit

picture:
	$(MAKE) -C .. gfx-test
	mkdir -p docs/img
	cp dv/build/soc/frame002.png docs/img/torus.png
